import type { MainModule } from '@mujoco/mujoco';
import type { Actor } from 'xstate';
import { DEFAULT_CONFIG, type SimulationConfig } from '../model/config';
import type { simMachine } from '../machine/simMachine';
import { FixedStepAccumulator } from '../sim/fixedStep';
import { createSimActor, Simulation, STABILIZATION_MODE, type LocomotionMode, type SimulationStatus } from '../sim/simulation';
import type { TechniqueMode } from '../sim/technique';
import { MatchSimulation, type MatchStatus } from '../sim/matchSimulation';
import { NET_HEIGHT_CM, NET_TENSION, SIDE_PLAYERS, normalizeSetting } from '../sim/court';
import type { MotionIntent } from '../locomotion/planarMotion';
import { percentiles } from '../telemetry/telemetry';
import { DEFAULT_GRAPHICS, GRAPHICS_KEYS, normalizeGraphics, type GraphicsSettings } from '../view/graphicsSettings';
import { FrameLimiter, QualityGovernor, TARGET_FPS } from '../view/renderPolicy';
import { SceneView, WebGLUnavailableError, type RenderStats, type SceneReferences } from '../view/sceneView';

export type AppMode = 'match' | 'training';

export interface MatchSettings {
  sideA: number;
  sideB: number;
  netHeightCm: number;
  netTension: number;
}

export const DEFAULT_MATCH: MatchSettings = {
  sideA: SIDE_PLAYERS.default,
  sideB: SIDE_PLAYERS.default,
  netHeightCm: NET_HEIGHT_CM.default,
  netTension: NET_TENSION.default,
};

export interface RuntimeStatus extends Partial<SimulationStatus> {
  mode: AppMode;
  match?: MatchStatus;
  state: SimulationStatus['state'];
  loadingMessage: string | null;
  error: string | null;
  fps: number;
  tickP50Ms: number;
  tickP95Ms: number;
  speed: number;
  skeleton: boolean;
  followCamera: boolean;
  stabilization: string;
  droppedTime: number;
  /** Qualità grafica ridotta automaticamente (0 = piena). */
  quality: number;
  /** Impostazioni grafiche in uso (stesso oggetto finché non cambiano). */
  graphics: GraphicsSettings;
  render: RenderStats | null;
}

export interface FrameScheduler {
  request(cb: (t: number) => void): number;
  cancel(handle: number): void;
}

/** Periodo minimo di ricalcolo dei percentili della durata del tick mostrati nell'HUD [ms]. */
const TICK_STATS_PERIOD_MS = 500;
/** Periodo di aggiornamento dell'HUD mentre la simulazione corre [ms]; comandi e cambi di stato sono immediati. */
const HUD_PERIOD_MS = 100;
/** Tempo di calcolo della fisica sempre concesso a un frame [ms]: a 60 Hz lascia spazio al disegno. */
const PHYSICS_BUDGET_MS = 12;

const browserScheduler: FrameScheduler = {
  request: (cb) => requestAnimationFrame(cb),
  cancel: (h) => cancelAnimationFrame(h),
};

/**
 * Collega simulazione, accumulatore a passo fisso e vista. Esiste un solo ciclo di frame,
 * creato all'inizializzazione: Avvia/Pausa/Reset cambiano solo lo stato della macchina.
 */
export class AppRuntime {
  sim: Simulation | null = null;
  view: SceneView | null = null;
  actor!: Actor<typeof simMachine>;
  private matchSettings: MatchSettings = DEFAULT_MATCH;
  private solver: { mj: MainModule; xml: string } | null = null;
  private readonly acc: FixedStepAccumulator;
  private frameHandle: number | null = null;
  private lastFrame: number | null = null;
  private fpsFrames = 0;
  private fpsT0 = 0;
  private fps = 0;
  private lastPublish = 0;
  /** Tempo di calcolo della fisica nell'ultimo frame [ms]. */
  private physicsMs = 0;
  private settings: GraphicsSettings = DEFAULT_GRAPHICS;
  /** Riduce risoluzione e ombre se la GPU non regge; disattivabile dalle impostazioni grafiche. */
  private governor = new QualityGovernor();
  /** Cadenza del ciclo di frame e, se il limite scelto è sotto 60, cadenza del solo disegno. */
  private loopLimiter: FrameLimiter | null = new FrameLimiter();
  private drawLimiter: FrameLimiter | null = null;
  /** Tempo trascorso e fisica dall'ultimo fotogramma disegnato [ms]. */
  private sinceDraw = { ms: 0, physicsMs: 0 };
  private host: HTMLElement | null = null;
  /** Orologio del tempo di calcolo [ms] (sostituibile nei test). */
  now = () => performance.now();
  private lastState: string | null = null;
  /**
   * L'HUD va pubblicato al prossimo frame: comando o cambio di stato. L'attore XState emette uno
   * snapshot a ogni tick (1000 al secondo) e ogni pubblicazione ridisegna l'intero pannello: i valori
   * numerici si aggiornano solo ogni `HUD_PERIOD_MS`. Telemetria e transizioni restano registrate a
   * ogni tick dalla simulazione.
   */
  private hudDirty = true;
  /** Percentili della durata del tick, ricalcolati al più ogni `TICK_STATS_PERIOD_MS`. */
  private tickStats = { p50: NaN, p95: NaN };
  private tickStatsAt = -Infinity;
  /** Numero di cicli di frame attivi (deve restare ≤ 1). */
  activeLoops = 0;
  private loadingMessage: string | null = 'Caricamento del modulo MuJoCo WASM…';
  private fatalError: string | null = null;
  private readonly onVisibility = () => {
    if (document.hidden) this.pause();
  };

  constructor(
    private readonly onStatus: (s: RuntimeStatus) => void,
    readonly config: SimulationConfig = DEFAULT_CONFIG,
    private readonly scheduler: FrameScheduler = browserScheduler,
    private mode: AppMode = 'training',
  ) {
    this.acc = new FixedStepAccumulator(config.dt, config.maxSubstepsPerFrame, config.maxFrameDelta);
    this.bindActor();
  }

  private bindActor(): void {
    this.actor = createSimActor(this.config);
    this.actor.subscribe((snap) => {
      const state = typeof snap.value === 'string' ? snap.value : Object.keys(snap.value)[0];
      if (state === this.lastState && this.frameHandle !== null) {
        this.view?.invalidate(); // solo un tick: la scena si ridisegna, l'HUD segue la sua cadenza
        return;
      }
      this.lastState = state;
      this.requestPublish();
    });
  }

  /**
   * Comando o cambio di stato. Con il ciclo di frame attivo segna solo l'HUD come da aggiornare (lo pubblica
   * `onFrame`, una volta per frame); prima che il ciclo parta (caricamento, errori di avvio) pubblica subito.
   */
  private requestPublish(): void {
    this.view?.invalidate(); // anche la scena va ridisegnata
    if (this.frameHandle === null) this.publish(true);
    else this.hudDirty = true;
  }

  async init(host: HTMLElement, loadSolver: () => Promise<MainModule>, xml: string): Promise<void> {
    this.publish(true);
    let mj: MainModule;
    try {
      mj = await loadSolver();
      this.loadingMessage = 'Compilazione del modello MJCF…';
      this.publish(true);
      this.solver = { mj, xml };
      this.sim = this.createSimulation();
    } catch (e) {
      this.loadingMessage = null;
      this.actor.send({ type: 'LOAD_FAILED', message: `Impossibile caricare MuJoCo WASM o il modello: ${errMsg(e)}` });
      return;
    }
    try {
      this.host = host;
      this.view = this.createView(host, this.sim);
    } catch (e) {
      this.fatalError = rendererError(e);
    }
    this.loadingMessage = null;
    document.addEventListener('visibilitychange', this.onVisibility);
    this.startFrameLoop();
    this.publish(true);
  }

  private createSimulation(): Simulation {
    const { mj, xml } = this.solver!;
    // Mani (e, in partita, lanci e scelte) estratte a ogni creazione: nei test il seme resta fisso.
    const handSeed = Math.floor(Math.random() * 2 ** 32);
    if (this.mode === 'training') return new Simulation(mj, xml, this.config, this.actor, { handSeed });
    const seed = Math.floor(Math.random() * 2 ** 32);
    return new MatchSimulation(mj, xml, this.config, this.actor, { ...this.matchSettings, handSeed, seed });
  }

  /** Passa fra partita e allenamento (nuova simulazione, da avviare). */
  setMode(mode: AppMode): void {
    if (mode === this.mode) return;
    this.mode = mode;
    this.rebuild();
  }

  /**
   * Impostazioni della partita (valori qualsiasi dall'interfaccia, normalizzati): altezza e tensione
   * della rete si applicano subito, il numero di uomini per lato avvia una nuova partita.
   */
  setMatch(patch: Partial<Record<keyof MatchSettings, unknown>>): MatchSettings {
    const old = this.matchSettings;
    const next: MatchSettings = {
      sideA: normalizeSetting(patch.sideA, SIDE_PLAYERS, old.sideA),
      sideB: normalizeSetting(patch.sideB, SIDE_PLAYERS, old.sideB),
      netHeightCm: normalizeSetting(patch.netHeightCm, NET_HEIGHT_CM, old.netHeightCm),
      netTension: normalizeSetting(patch.netTension, NET_TENSION, old.netTension),
    };
    this.matchSettings = next;
    if (this.sim instanceof MatchSimulation) {
      if (next.sideA !== old.sideA || next.sideB !== old.sideB) this.rebuild();
      else this.sim.setNet({ heightCm: next.netHeightCm, tension: next.netTension });
    }
    this.requestPublish();
    return next;
  }

  private rebuild(): void {
    if (!this.solver || !this.sim) return;
    this.sim.dispose();
    this.sim = null;
    this.acc.reset();
    this.tickStatsAt = -Infinity;
    this.lastState = null;
    this.bindActor();
    this.sim = this.createSimulation();
    if (this.view) {
      this.view.setEngine(this.sim.engine);
      this.showCourt(this.view, this.sim);
      if (this.mode === 'training') {
        this.view.followAthlete = true;
        this.view.frameFormation(this.sim.status().formationRadius);
        this.view.resetFollow();
      }
    }
    this.requestPublish();
  }

  private showCourt(view: SceneView, sim: Simulation): void {
    if (!(sim instanceof MatchSimulation)) return view.setCourt(null);
    const [a] = sim.sidePlayers;
    view.setCourt(sim.net, (id) => ({ color: id <= a ? '#7fb2ff' : '#ff8a8a', number: id <= a ? id : id - a }));
  }

  private createView(host: HTMLElement, sim: Simulation): SceneView {
    const refs: SceneReferences = {
      nominalTargetZ: sim.nominalTargetZ,
      targetMaxDeviation: this.config.palleggio.params.target.maxDeviation,
      headReferenceZ: sim.headReferenceZ,
      axis: sim.axis,
    };
    const view = new SceneView(host, sim.engine, refs, this.settings);
    if (sim instanceof MatchSimulation) this.showCourt(view, sim);
    return view;
  }

  /** Impostazioni grafiche in uso. */
  get graphics(): GraphicsSettings {
    return this.settings;
  }

  /**
   * Cambia le impostazioni grafiche (anche solo alcune) mentre la scena è in funzione; i valori non validi sono
   * ignorati. Simulazione e fisica non cambiano. Restituisce le impostazioni risultanti.
   */
  setGraphics(patch: Partial<GraphicsSettings>): GraphicsSettings {
    const next = normalizeGraphics(patch, this.settings);
    if (GRAPHICS_KEYS.every((k) => next[k] === this.settings[k])) return this.settings;
    this.settings = next;
    // Le scelte dell'utente si applicano per intero; l'eventuale riduzione automatica si rivaluta da capo.
    const { fpsLimit } = next;
    this.governor = new QualityGovernor(fpsLimit);
    this.loopLimiter = fpsLimit === 0 ? null : new FrameLimiter(Math.max(TARGET_FPS, fpsLimit));
    this.drawLimiter = fpsLimit > 0 && fpsLimit < TARGET_FPS ? new FrameLimiter(fpsLimit) : null;
    try {
      if (this.view && this.view.multisampled !== SceneView.wantsMultisampling(next)) this.recreateView();
      else this.view?.applyGraphics(next);
      this.view?.setQuality(0);
    } catch (e) {
      this.fatalError = rendererError(e);
    }
    this.requestPublish();
    return next;
  }

  /** Nuovo contesto WebGL con la stessa inquadratura (serve solo per l'antialiasing 4×). */
  private recreateView(): void {
    const old = this.view!;
    const { followAthlete, isSkeletonVisible } = old;
    const camera = old.cameraView();
    const anchor = old.followAnchor;
    old.dispose();
    this.view = null;
    const view = this.createView(this.host!, this.sim!);
    view.setCameraView(camera.position, camera.target);
    view.followAnchor = anchor;
    view.followAthlete = followAthlete;
    view.setSkeletonVisible(isSkeletonVisible);
    this.view = view;
  }

  get adaptiveQuality(): boolean {
    return this.settings.adaptiveQuality;
  }

  set adaptiveQuality(on: boolean) {
    this.setGraphics({ adaptiveQuality: on });
  }

  private startFrameLoop(): void {
    if (this.frameHandle !== null) return;
    this.activeLoops++;
    // Sugli schermi oltre 60 Hz si salta l'intero frame: la fisica recupera al successivo (passo fisso).
    const frame = (t: number) => {
      this.frameHandle = this.scheduler.request(frame);
      if (!this.loopLimiter || this.loopLimiter.accept(t)) this.onFrame(t);
    };
    this.frameHandle = this.scheduler.request(frame);
  }

  /** Un frame: avanza la fisica a passo fisso (se in esecuzione) e disegna. */
  onFrame(t: number): void {
    const sim = this.sim;
    if (!sim) return;
    const delta = this.lastFrame === null ? 0 : (t - this.lastFrame) / 1000;
    this.lastFrame = t;
    const lastPhysics = this.physicsMs;
    this.physicsMs = 0;
    if (sim.state === 'running') {
      // La fisica può usare quanto il resto del frame precedente, e mai meno di PHYSICS_BUDGET_MS. Senza
      // tetto, quando un tick costa quasi il tempo che simula, ogni ritardo ne genera un altro e il frame
      // rate crolla; così invece rallenta solo la simulazione. Se però il solo disegno dura già più di
      // `maxFrameDelta` il frame rate non è recuperabile qui: nessun tetto, per non rallentare anche il moto.
      const rest = delta * 1000 - lastPhysics;
      const budget = rest >= this.config.maxFrameDelta * 1000 ? Infinity : Math.max(PHYSICS_BUDGET_MS, rest);
      const t0 = this.now();
      this.acc.advance(delta, () => sim.tick(), () => this.now() - t0 < budget);
      this.physicsMs = this.now() - t0;
    }
    // Cambio del numero di uomini: la scena ricostruisce le mesh dal nuovo modello compilato.
    if (this.view && this.view.drawnEngine !== sim.engine) this.view.setEngine(sim.engine);
    this.view?.setTarget(sim.targetZ);
    if (this.view) {
      // Guide e marcatori dell'inseguimento: del ricevitore della palla (squadra) o dell'uomo selezionato.
      const focus = sim.focusPlayer;
      const ic = focus.interceptPlan;
      this.view.setMotion({
        idealPoint: sim.idealPointOf(focus),
        body: sim.root.measuredPose(),
        catchPoint: ic?.catchPoint ?? null,
        bodyTarget: ic?.bodyTarget ?? null,
        unreachable: ic?.status === 'unreachable',
      });
      this.view.setTeam(sim.playerCount > 1 ? sim.teamOverlay() : []);
    }
    // Conta solo i fotogrammi disegnati: a scena ferma non se ne disegnano.
    this.sinceDraw.ms += delta * 1000;
    this.sinceDraw.physicsMs += lastPhysics;
    if ((!this.drawLimiter || this.drawLimiter.accept(t)) && this.view?.renderIfNeeded()) {
      this.fpsFrames++;
      const { ms, physicsMs } = this.sinceDraw;
      this.sinceDraw = { ms: 0, physicsMs: 0 };
      if (this.adaptiveQuality && sim.state === 'running') this.view.setQuality(this.governor.sample(ms, physicsMs));
    }
    if (t - this.fpsT0 >= 1000) {
      this.fps = (this.fpsFrames * 1000) / (t - this.fpsT0);
      this.fpsFrames = 0;
      this.fpsT0 = t;
    }
    if (this.hudDirty || t - this.lastPublish >= HUD_PERIOD_MS) {
      this.lastPublish = t;
      this.hudDirty = false;
      this.publish(false);
    }
  }

  start(): void {
    this.acc.reset();
    this.sim?.start();
  }

  pause(): void {
    this.sim?.pause();
  }

  reset(): void {
    this.acc.reset();
    this.tickStatsAt = -Infinity; // la telemetria riparte: percentili ricalcolati subito
    this.sim?.reset();
    this.view?.resetFollow();
  }

  /**
   * Numero di uomini (valore qualsiasi dall'interfaccia: normalizzato dalla simulazione). Ricompila il
   * modello, ricostruisce la scena e reinquadra la formazione. Restituisce il numero effettivo.
   */
  setPlayerCount(value: unknown): number {
    const sim = this.sim;
    if (!sim) return 1;
    const before = sim.playerCount;
    const n = sim.setPlayerCount(value);
    if (n !== before && this.view) {
      this.view.setEngine(sim.engine);
      this.view.frameFormation(sim.status().formationRadius);
    }
    this.requestPublish();
    return n;
  }

  /** Uomo selezionato (HUD, telecamera, comandi manuali). */
  selectPlayer(id: number): void {
    this.sim?.selectPlayer(id);
    this.requestPublish();
  }

  /** Modalità di locomozione: inseguimento automatico (predefinito) o comandi manuali. */
  setLocomotionMode(mode: LocomotionMode): void {
    this.sim?.setLocomotionMode(mode);
    this.requestPublish();
  }

  /** Intenzione di moto manuale (direzione continua, riferimento locale/mondo, orientamento). */
  setManualIntent(intent: MotionIntent): void {
    this.sim?.setManualIntent(intent);
    this.requestPublish();
  }

  /** Scelta del fondamentale: automatica (predefinita), solo palleggio o solo bagher, dalla ricezione successiva. */
  setTechniqueMode(mode: TechniqueMode): void {
    this.sim?.setTechniqueMode(mode);
    this.requestPublish();
  }

  /** Scenario verificabile: il prossimo rilancio riceve una deriva che rende la palla irraggiungibile. */
  forceUnreachable(): void {
    this.sim?.forceUnreachable(1);
    this.requestPublish();
  }

  setFollowCamera(on: boolean): void {
    if (this.view) this.view.followAthlete = on;
    this.requestPublish();
  }

  setSpeed(speed: number): void {
    this.acc.speed = speed;
    this.requestPublish();
  }

  setSkeleton(on: boolean): void {
    this.view?.setSkeletonVisible(on);
    this.requestPublish();
  }

  exportTelemetry(): string {
    const s = this.sim;
    if (!s) return '{}';
    return s.telemetry.export({
      config: s.config,
      targetZ: s.targetZ,
      nominalTargetZ: s.nominalTargetZ,
      idealPoint: s.axis,
      idealOffsetBodyFrame: s.idealOffset,
      headReferenceZ: s.headReferenceZ,
      locomotionMode: s.locomotionMode,
      lossCounts: s.lossCounts,
      playerCount: s.playerCount,
      passes: { total: s.passes, toOthers: s.passesToOthers, receivedByDestination: s.receivedByDestination },
      receptions: s.receptions,
      techniqueMode: s.techniqueMode,
      techniqueCounts: s.techniqueCounts,
      stabilization: STABILIZATION_MODE,
      status: s.status(),
      fps: this.fps,
      graphics: this.settings,
      render: this.view?.stats() ?? null,
      userAgent: typeof navigator !== 'undefined' ? navigator.userAgent : 'n/d',
    });
  }

  private publish(_force: boolean): void {
    const st = this.sim?.status();
    const snap = this.actor.getSnapshot();
    // Copiare e ordinare 4096 durate costa: i percentili si aggiornano al più ogni 0,5 s.
    const now = typeof performance !== 'undefined' ? performance.now() : Date.now();
    const firstSamples = Number.isNaN(this.tickStats.p50) && (this.sim?.telemetry.tickDurationsMs.size ?? 0) > 0;
    if (this.sim && (firstSamples || now - this.tickStatsAt >= TICK_STATS_PERIOD_MS)) {
      this.tickStatsAt = now;
      const { p50, p95 } = percentiles(this.sim.telemetry.tickDurationsMs.toArray());
      this.tickStats = { p50, p95 };
    }
    this.onStatus({
      ...(st ?? {}),
      mode: this.mode,
      state: st?.state ?? (typeof snap.value === 'string' ? (snap.value as SimulationStatus['state']) : 'loading'),
      loadingMessage: this.loadingMessage,
      error: this.fatalError ?? snap.context.errorMessage,
      fps: this.fps,
      tickP50Ms: this.tickStats.p50,
      tickP95Ms: this.tickStats.p95,
      speed: this.acc.speed,
      skeleton: this.view?.isSkeletonVisible ?? false,
      followCamera: this.view?.followAthlete ?? false,
      stabilization: STABILIZATION_MODE,
      droppedTime: this.acc.droppedTime,
      quality: this.view?.quality ?? 0,
      graphics: this.settings,
      render: this.view?.stats() ?? null,
    });
  }

  dispose(): void {
    if (this.frameHandle !== null) {
      this.scheduler.cancel(this.frameHandle);
      this.frameHandle = null;
      this.activeLoops--;
    }
    if (typeof document !== 'undefined') document.removeEventListener('visibilitychange', this.onVisibility);
    this.view?.dispose();
    this.view = null;
    if (this.sim) this.sim.dispose();
    else this.actor.stop();
    this.sim = null;
  }
}

function rendererError(e: unknown): string {
  return e instanceof WebGLUnavailableError
    ? `WebGL non disponibile: impossibile disegnare la scena (${e.message}).`
    : `Errore del renderer: ${errMsg(e)}`;
}

function errMsg(e: unknown): string {
  return e instanceof Error ? e.message : String(e);
}
