import { releaseSpeed, type SimulationConfig } from '../model/config';
import { blendDuration, type LegsIntent } from '../fundamentals/contract';
import { palleggioJump, palleggioPiediATerra, type PalleggioDefinition, type PalleggioJump, type PalleggioPhase } from '../fundamentals/palleggio';
import { isBagherPhase, type BagherDefinition, type BagherPhase } from '../fundamentals/bagher';
import {
  contactGeometry,
  pitchPlatform,
  platformArms,
  platformFrame,
  shoulderTilt,
  solveRebound,
  stanceLegs,
  strikePose,
  strikeSpeeds,
  type BagherPlan,
  type StrikePose,
} from './platform';
import { absorbProfile, jumpAt, jumpDuration, legTargets, type JumpStage } from './jump';
import { isSpikePhase, SPIKE, type SpikeArm, type SpikeDefinition, type SpikePhase } from '../fundamentals/spike';
import { spikeContactDelay, spikeFrame, spikeJumpShape, swingDuration, type Handedness, type SpikeFrame, type SpikePlan } from './spike';
import { abandonCycle, createGestureState, type ArmPose, type ContactPlan, type GestureState } from './gestureState';
import type { ActuationCommand, ContactObservation, Vec3 } from '../physics/engine';
import { bodyPointToWorld, type PlanarPose, type PlanarVector } from '../locomotion/planarMotion';
import { ANKLE_HEIGHT, HIP_HEIGHT0, legUnderHip, legVerticalExtent, type GaitTargets, type LegTargets } from './gait';
import type { LocomotionPosture } from './locomotionState';
import { standingGait } from './stepping';
import { descendingRootTime } from './intercept';
import { armIKSwivel, clamp, feasibleSwivel, FOREARM, HAND_PALM, HAND_PALM_INWARD, toBodyFrame, UPPER_ARM, wristForVerticalHand } from './kinematics';
import { DriftSampler, TargetSampler } from './targets';

/** Ultimo passo della schiacciata: durata [s] e sollevamento di anca e ginocchio del piede di stacco [rad]. */
const LEAD_STEP = 0.4;
const LEAD_STEP_HIP = 0.55;
const LEAD_STEP_KNEE = 0.9;

/** Fase che guida il controllore: fase dello storyboard del palleggio o del bagher. */
export type JugglePhase = PalleggioPhase | BagherPhase | SpikePhase;
export type { ArmPose, ContactPlan };

const ARM_KEYS = ['abd', 'flex', 'rot', 'elbow', 'wristFlex', 'wristDev'] as const;
const mapPose = (f: (k: (typeof ARM_KEYS)[number]) => number): ArmPose =>
  Object.fromEntries(ARM_KEYS.map((k) => [k, f(k)])) as unknown as ArmPose;


const IDENTITY = [1, 0, 0, 0, 1, 0, 0, 0, 1];

const smoothstep = (x: number) => {
  const u = Math.min(1, Math.max(0, x));
  return u * u * (3 - 2 * u);
};
/** Minimo smussato tra `q` e `cap` (raccordo di ampiezza `w`), con la sua derivata rispetto a `q`. */
const softCap = (q: number, cap: number, w: number): { q: number; slope: number } => {
  const e = Math.exp((q - cap) / w);
  return { q: q - w * Math.log1p(e), slope: 1 / (1 + e) };
};
const smoothstepRate = (x: number) => (x <= 0 || x >= 1 ? 0 : 6 * x * (1 - x));

export interface ControllerInput {
  tick: number;
  time: number;
  phase: JugglePhase;
  ballPosition: Vec3;
  ballVelocity: Vec3;
  contacts: ContactObservation;
  shoulderLeft: Vec3;
  shoulderRight: Vec3;
  headTop: Vec3;
  /** Centro della testa (origine dello sguardo), misurato dal solver. */
  headCenter?: Vec3;
  /**
   * Orientamento misurato del tronco (matrice 3×3 per righe, corpo→mondo). Le spalle sono figlie del
   * tronco: i bersagli dell'IK vanno espressi in questo riferimento quando la schiena è inclinata.
   */
  torsoRotation?: ArrayLike<number>;
  /**
   * Forza orizzontale sul pallone nel passo precedente esclusa l'assistenza (vincolo di presa e
   * contatti), misurata dal solver [N]. Compensata dall'assistenza, entro il suo limite.
   */
  graspDisturbance?: Vec3;
  /** Tempo simulato d'ingresso nella fase corrente delle braccia (dalla macchina a stati) [s]. */
  armPhaseStart: number;
  /** Angoli/velocità misurati di spalla e gomito (per tenere la mano verticale). */
  armLeft: ArmMeasure;
  armRight: ArmMeasure;
  /**
   * Posa misurata del corpo nel piano (bacino: posizione e yaw). Il punto ideale di ricezione e
   * l'orientamento delle mani derivano da qui: nessuna assunzione su posizione o yaw iniziali.
   */
  bodyPose?: PlanarPose;
  /**
   * Riferimenti di gambe e bacino dell'andatura di questo atleta (stato locomotorio), ora e dopo `h`
   * per il feedforward di velocità. Assente: appoggio bipodale fermo nella postura reattiva.
   */
  gait?: { now: GaitTargets; ahead: GaitTargets; h: number };
  /**
   * Postura dell'andatura (busto in avanti, braccia davanti e leggermente flesse). Composta con
   * l'autorità del fondamentale: vale solo dove lo storyboard non comanda tronco o braccia
   * (`trunk: 'upright'`, mani a riposo). Assente: busto eretto, braccia lungo i fianchi.
   */
  posture?: LocomotionPosture;
}

export interface ArmMeasure {
  /** Angoli misurati [rad]: abduzione, flessione e rotazione di spalla, gomito. */
  abd: number;
  flex: number;
  rot: number;
  elbow: number;
  /** Velocità misurate [rad/s]. */
  abdRate: number;
  flexRate: number;
  rotRate: number;
  elbowRate: number;
}

export interface ControllerOutput {
  command: ActuationCommand;
  /**
   * Richiesta di presa temporanea (vincolo `connect` mani-pallone nel solver).
   * Vera solo nelle fasi contact/push; il simulatore la attiva solo dopo un contatto reale.
   */
  grip: boolean;
  /** Velocità verticale necessaria per raggiungere il target dalla quota attuale. */
  requiredSpeed: number;
  /** La velocità del pallone raggiunge quella necessaria entro il passo: rilasciare. */
  releaseReady: boolean;
  /** Accelerazione verticale pianificata per il pallone in presa [m/s²]. */
  planAcceleration: number;
  /** Elevazione comandata del bacino rispetto all'appoggio (salto; 0 nella corsa) [m]. */
  bodyLift: number;
  /** Stadio del salto in corso (null = corsa). */
  jumpStage: JumpStage | null;
  /**
   * Assistenza orizzontale (forza sul pallone, mondo) richiesta per la presa in corso.
   * Il simulatore la applica solo se la presa è attiva in contact/push; z è sempre 0.
   */
  horizontalAssist: Vec3;
}

/**
 * Risolutore delle braccia per «volontà» sui palmi: il controllore dice dove devono stare i palmi
 * (e con che velocità verticale), il risolutore restituisce i riferimenti articolari di entrambe
 * le braccia. Nel simulatore è la cinematica inversa generica del corpo (`BodyIK`).
 */
export interface ArmIntentSolver {
  solve(
    tick: number,
    palms: [Vec3, Vec3],
    palmVz: number,
    palmAz: number,
    /** Velocità orizzontale dei palmi nel mondo [m/s] (feedforward; default ferma). */
    palmVxy?: PlanarVector,
  ): [ArmReference, ArmReference];
}

/** Sguardo verso un punto: riferimento del collo calcolato dalla cinematica inversa generica. */
export interface GazeSolver {
  gaze(tick: number, eye: Vec3, target: Vec3, targetVelocity?: Vec3): GazeReference;
}

export interface GazeReference {
  q: number;
  qd: number;
  /** Il punto è inquadrabile entro i limiti del collo. */
  feasible: boolean;
}

/** Riferimenti di un braccio: posizione, velocità e (facoltativo) scostamento di feedforward τ/kp. */
export interface ArmReference {
  q: ArmPose;
  qd: ArmPose;
  bias?: ArmPose;
}

/** Rapporto kv/kp di ogni attuatore, per tradurre il feedforward di velocità in un riferimento. */
export type FeedforwardRatios = Record<string, number>;

/** Bagher in modalità singola: raggio senza richiamo verso il centro e richiamo massimo per rilancio [m]. */
const HOME_RADIUS = 1;
const HOME_PULL_MAX = 0.4;

/** Parametri di squadra (configurazioni parziali dei test possono non averli). */
const cfg_team = (c: SimulationConfig) => c.team ?? { maxPassSpeed: Infinity, maxPassApex: 0 };

/** Accelerazione costante di frenata: da v0<0 a v=0 sulla corsa `depth`. */
export function brakingAcceleration(v0: number, depth: number): number {
  return v0 < 0 ? (v0 * v0) / (2 * depth) : 0;
}

/** Accelerazione costante di spinta: da v=0 a vRel sulla corsa `stroke`. */
export function pushAcceleration(vRel: number, stroke: number): number {
  return (vRel * vRel) / (2 * stroke);
}

/**
 * Controllore: genera solo riferimenti articolari (corsa + braccia) e la richiesta di presa.
 * Non scrive mai posizioni/velocità del pallone né applica forze esterne, e non tocca le mesh:
 * il pallone è mosso dal solver attraverso contatti e vincolo di presa.
 */
/** Estrazioni di un rilancio (una volta per colpo): quota nominale e deriva orizzontale. */
interface ThrowDraw {
  target: number;
  drift: PlanarVector;
  forced: boolean;
}

/** Riferimenti delle gambe comandati da una fase in appoggio (piegata del bagher). */
interface StanceGoal {
  now: { left: LegTargets; right: LegTargets; rootZ: number };
  ahead: { left: LegTargets; right: LegTargets; rootZ: number };
  lift: [number, number];
  blend: number;
}

export class JuggleController {
  /** Stato dell'esecuzione del gesto di questo atleta (sostituito al reset). */
  private s: GestureState = createGestureState();
  /** Quota target del rilancio corrente (estratta al primo contatto di ogni ciclo). */
  zTarget: number;
  readonly nominalTarget: number;
  readonly sampler: TargetSampler;
  /**
   * Asse di palleggio: verticale del punto ideale di ricezione (davanti alla fronte), nel mondo.
   * Ricalcolato a ogni tick dalla posa corrente del corpo e dall'offset ideale nel suo riferimento.
   */
  readonly axis: { x: number; y: number };
  /** Asse laterale del corpo (sinistra) nel mondo: le mani si dispongono lungo questo asse. */
  private lateral: PlanarVector = { x: 0, y: 1 };
  /** Generatore della deriva orizzontale per rilancio (seme riproducibile). */
  readonly drift: DriftSampler;
  /** Rilanci ancora da eseguire con deriva imposta (scenario «palla irraggiungibile»). */
  private forcedDrifts = 0;
  /** Esito dell'ultima volontà di sguardo (null se non richiesta in questo tick). */
  gazeFeasible: boolean | null = null;
  /** Grandezze derivate del salto della definizione (elevazione, velocità di stacco, anticipo). */
  private jump: PalleggioJump;
  /** Stadio del salto all'ultimo calcolo (null = gambe in corsa). */
  jumpStage: JumpStage | null = null;
  /**
   * Squadra: punto di ricezione (mondo) del destinatario del prossimo rilancio, fissato dal
   * coordinatore al primo contatto del ciclo. Il riferimento orizzontale del rilancio converge lì
   * invece che sul punto ideale proprio. null = modalità singola (rilancio verso il punto ideale proprio).
   */
  throwTarget: PlanarVector | null = null;
  /**
   * Alzata per una schiacciata: apice richiesto e quota a cui la palla sarà colpita; il rilancio punta a
   * `throwTarget` a quella quota invece che alla quota del palleggio. null = rilancio normale.
   */
  throwSetUp: { apex: number; height: number; exact?: boolean } | null = null;
  /** Schiacciata in preparazione o in corso (dal coordinatore). */
  spikePlan: SpikePlan | null = null;
  /** Mano con cui l'uomo schiaccia: fissata alla creazione (dal coordinatore). */
  hand: Handedness = 'right';
  /** Bagher in preparazione o in corso: rilancio estratto e piano corrente (null = nessuna ricezione in bagher). */
  private bagherDraw: ThrowDraw | null = null;
  bagherPlan: BagherPlan | null = null;
  /** Deriva dell'ultimo colpo in bagher (telemetria del ciclo). */
  private bagherThrow: { vxr: number; vyr: number; drift: PlanarVector; forced: boolean } | null = null;

  constructor(
    private readonly cfg: SimulationConfig,
    private readonly ff: FeedforwardRatios,
    headReference: Vec3,
    /** Offset ideale di ricezione nel riferimento del corpo (bacino → verticale del pallone) [m]. */
    readonly idealOffset: PlanarVector,
    /** Se presente sostituisce l'IK analitica del braccio (`kinematics.ts`). */
    private readonly arms?: ArmIntentSolver,
    /** Se presente, in ricezione e rilancio lo sguardo segue il pallone (altrimenti estensione fissa). */
    private readonly gazeSolver?: GazeSolver,
    /**
     * Fondamentale eseguito: storyboard e parametri del gesto (immutabili, condivisibili). Default: quello
     * della configurazione; una variante (`derivePalleggio`) cambia l'esecuzione senza toccare il controllore.
     */
    private readonly jumpGesture: PalleggioDefinition = cfg.palleggio,
    readonly bagher: BagherDefinition = cfg.bagher,
    /** Sostituita dal coordinatore con la variante di ogni schiacciata. */
    public spike: SpikeDefinition = SPIKE,
  ) {
    const t = jumpGesture.params.target;
    const d = jumpGesture.params.drift;
    this.nominalTarget = headReference.z + t.headMultiple * cfg.athlete.nominalHeight;
    this.sampler = new TargetSampler(this.nominalTarget, t.sigma, t.maxDeviation, t.seed);
    this.zTarget = this.nominalTarget;
    this.drift = new DriftSampler(d.sigma, d.max, d.seed);
    this.axis = { ...idealOffset };
    this.gesture = jumpGesture;
    this.jump = palleggioJump(jumpGesture, cfg.gravity);
    // Uno storyboard senza salto non ha la variante a piedi a terra.
    this.groundedGesture = this.jump.enabled ? palleggioPiediATerra(jumpGesture) : jumpGesture;
    const st = standingGait(cfg);
    this.standing = { now: st, ahead: st, h: 0.004 };
  }

  /** Storyboard del palleggio in corso: in salto oppure a piedi a terra. */
  gesture: PalleggioDefinition;
  private readonly groundedGesture: PalleggioDefinition;
  private grounded = false;

  /** Variante scelta per la prossima ricezione in palleggio; vale quando le braccia la preparano. */
  set groundedSet(on: boolean) {
    this.grounded = on;
  }

  get groundedSet(): boolean {
    return this.grounded;
  }

  /** Storyboard della prossima ricezione (quota di contatto per previsione e inseguimento). */
  get nextGesture(): PalleggioDefinition {
    return this.grounded ? this.groundedGesture : this.jumpGesture;
  }

  private applySetStyle(phase: PalleggioPhase): void {
    const next = this.nextGesture;
    if (next === this.gesture) return;
    const entering = phase === 'load' && this.s.prevPhase !== 'load';
    const preparing = phase === 'lowering' || phase === 'rest' || phase === 'raising';
    if (!entering && !(preparing && !this.jumping)) return;
    this.gesture = next;
    this.jump = palleggioJump(next, this.cfg.gravity);
  }

  /** Appoggio bipodale fermo, usato se l'ingresso non porta i riferimenti dell'andatura. */
  private readonly standing: { now: GaitTargets; ahead: GaitTargets; h: number };

  /** Le gambe sono comandate dal fondamentale (salto, appoggio bipodale o transizione) e non dall'andatura. */
  get legsHeld(): boolean {
    return this.s.legsMode !== 'gait' || this.s.legsFrom !== null;
  }

  /** Il corpo è in volo (stacco avvenuto, atterraggio non ancora iniziato): nessuna traslazione. */
  get airborne(): boolean {
    return this.jumpStage === 'air';
  }

  /** Gambe in transizione tra corsa e salto/appoggio bipodale (miscela dei riferimenti). */
  get legsInTransition(): boolean {
    return this.s.legsFrom !== null;
  }

  /** Salto in corso (caricamento, volo o ammortizzazione). */
  get jumping(): boolean {
    return this.jumpStage !== null && this.jumpStage !== 'stand';
  }

  /**
   * Gambe e bacino: corsa saltellata oppure salto a piedi pari (storyboard `body.legs`). I cambi di
   * modo sono interpolati dagli ultimi riferimenti (nessun salto di riferimento); il volo non si
   * interrompe mai: con `legs: 'run'` si completa l'atterraggio e poi si torna alla corsa.
   */
  private legsAndBody(
    targets: Record<string, number>,
    inp: ControllerInput,
    legs: LegsIntent,
    phaseChanged: boolean,
    gait0: GaitTargets,
    gait1: GaitTargets,
    h: number,
    stance?: StanceGoal,
  ): { lift: number; liftVel: number } {
    const s = this.s;
    const tm = this.gesture.params.timing;
    const ath = this.cfg.athlete;
    const g = this.cfg.gravity;
    const t = inp.time;
    const starts = phaseChanged && (legs === 'load' || legs === 'absorb');
    if (starts) {
      s.jumpShape = null;
      s.absorb = legs === 'absorb';
    }
    const shape = s.jumpShape ?? this.gesture;
    const total = jumpDuration(shape);
    let restart = false;
    let skip = 0;
    if (starts) {
      // Sincronizzazione con l'impatto previsto alla quota di contatto in volo: se il caricamento parte
      // in ritardo (es. pallone tornato raggiungibile tardi) si accorcia la discesa, al più per intero,
      // così il contatto resta nella fase ascendente del volo invece che nell'accosciata.
      const tc = descendingRootTime(inp.ballPosition.z, inp.ballVelocity.z, this.gesture.params.reception.catchHeight + this.jump.contactLift, g);
      const L1 = tm.loadDuration * this.gesture.params.jump.descentFraction;
      skip = Number.isFinite(tc) ? clamp(this.jump.lead - tc, 0, L1) : 0;
      s.jumpStart = t - skip;
      restart = true;
    }
    const jt = s.jumpStart === null ? null : t - s.jumpStart;
    const flying = jt !== null && jt < total;
    let mode: GestureState['legsMode'];
    if (flying) mode = 'jump';
    else if (stance) {
      mode = 'stance';
      s.jumpStart = null;
    }
    else if (legs === 'run') {
      mode = 'gait';
      s.jumpStart = null;
    } else mode = jt !== null || legs === 'air' || legs === 'load' || legs === 'absorb' ? 'jump' : 'gait';
    // Nessun salto avviato e fase `air`: appoggio bipodale fermo (stadio finale del profilo).
    const tj = jt ?? total;
    if ((mode !== s.legsMode || restart) && s.lastLegs) {
      const L1 = tm.loadDuration * this.gesture.params.jump.descentFraction;
      s.legsFrom = { q: { ...s.lastLegs }, start: t, duration: restart ? Math.max(L1 - skip, 0.05) : mode === 'stance' && stance ? stance.blend : tm.legBlend };
    }
    s.legsMode = mode;
    const goal0: Record<string, number> = {};
    const goal1: Record<string, number> = {};
    const fill = (out: Record<string, number>, gt: { left: LegTargets; right: LegTargets; rootZ: number }, lift: number) => {
      for (const [side, l] of [
        ['sx', gt.left],
        ['dx', gt.right],
      ] as const) {
        out[`a_anca_flex_${side}`] = l.hip;
        out[`a_ginocchio_${side}`] = l.knee;
        out[`a_caviglia_flex_${side}`] = l.ankle;
        out[`a_anca_abd_${side}`] = l.abd;
        out[`a_anca_rot_${side}`] = l.rot;
        out[`a_caviglia_inv_${side}`] = l.inv;
      }
      out['a_root_z'] = gt.rootZ;
      out['lift'] = lift;
    };
    if (mode === 'jump') {
      const at = (x: number) => (s.absorb ? legTargets(absorbProfile(x, this.gesture, this.jump.lead), ath) : jumpAt(x, shape, ath, g));
      const j0 = at(tj);
      const j1 = at(tj + h);
      fill(goal0, j0, j0.profile.lift);
      fill(goal1, j1, j1.profile.lift);
      this.jumpStage = j0.profile.stage;
    } else if (mode === 'stance' && stance) {
      fill(goal0, stance.now, stance.lift[0]);
      fill(goal1, stance.ahead, stance.lift[1]);
      this.jumpStage = null;
    } else {
      fill(goal0, gait0, 0);
      fill(goal1, gait1, 0);
      this.jumpStage = null;
    }
    const from = s.legsFrom;
    let w = 1;
    let wRate = 0;
    if (from) {
      const x = (t - from.start) / from.duration;
      if (x >= 1) s.legsFrom = null;
      else {
        w = smoothstep(x);
        wRate = smoothstepRate(x) / from.duration;
      }
    }
    const q: Record<string, number> = {};
    let liftVel = 0;
    for (const k of Object.keys(goal0)) {
      const rate = (goal1[k] - goal0[k]) / h;
      const f = s.legsFrom ? s.legsFrom.q[k] : goal0[k];
      q[k] = f + (goal0[k] - f) * w;
      const qd = rate * w + (goal0[k] - f) * wRate;
      if (k === 'lift') liftVel = qd;
      else this.ref(targets, k, q[k], qd);
    }
    if (s.legsFrom) {
      // Transizione tra corsa e salto: la miscela lineare degli angoli non è una soluzione IK e può
      // allungare la gamba oltre la quota dell'anca (il suolo iperestenderebbe il ginocchio). Vincolo:
      // la gamba non scende sotto il suolo; se serve si accorcia con la caviglia sotto l'anca.
      const hipH = q['a_root_z'] + HIP_HEIGHT0;
      for (const side of ['sx', 'dx'] as const) {
        const leg = { hip: q[`a_anca_flex_${side}`], knee: q[`a_ginocchio_${side}`] } as LegTargets;
        if (legVerticalExtent(leg) > hipH + 0.004) {
          const l = legUnderHip(hipH - ANKLE_HEIGHT + 0.004);
          q[`a_anca_flex_${side}`] = l.hip;
          q[`a_ginocchio_${side}`] = l.knee;
          q[`a_caviglia_flex_${side}`] = l.knee - l.hip;
          targets[`a_anca_flex_${side}`] = l.hip;
          targets[`a_ginocchio_${side}`] = l.knee;
          targets[`a_caviglia_flex_${side}`] = l.knee - l.hip;
        }
      }
    }
    s.lastLegs = q;
    return { lift: q['lift'], liftVel };
  }

  /** Aggiorna punto ideale e asse laterale dalla posa del corpo. */
  private updateBodyFrame(pose: PlanarPose | undefined): void {
    if (!pose || ![pose.x, pose.y, pose.yaw].every(Number.isFinite)) return;
    const a = bodyPointToWorld(pose, this.idealOffset);
    this.axis.x = a.x;
    this.axis.y = a.y;
    this.lateral = { x: -Math.sin(pose.yaw), y: Math.cos(pose.yaw) };
  }

  /** I prossimi `n` rilanci avranno una deriva orizzontale imposta che rende la palla irraggiungibile. */
  forceUnreachable(n = 1): void {
    this.forcedDrifts += n;
  }

  get pendingForcedThrows(): number {
    return this.forcedDrifts;
  }

  /**
   * Palla persa: abbandona piano di presa, sincronizzazione e riferimenti del ciclo in corso.
   * Non tocca il generatore dei target né quello della deriva (lo storico prosegue).
   */
  abandonBall(): void {
    abandonCycle(this.s);
    this.spikePlan = null;
    this.throwSetUp = null;
    this.cancelBagher();
  }

  /**
   * Prepara la ricezione in bagher: estrae una volta la quota e la deriva del rilancio. La destinazione
   * (`throwTarget`) deve essere già fissata: il piano degli avambracci si orienta prima dell'impatto.
   */
  prepareBagher(): void {
    this.bagherDraw = this.drawThrow();
    this.bagherPlan = null;
  }

  cancelBagher(): void {
    this.bagherDraw = null;
    this.bagherPlan = null;
  }

  /**
   * Aggiorna il piano della ricezione in bagher dalla balistica del pallone e dall'orientamento `yaw` da tenere: punto e
   * istante d'impatto, normale e velocità del piano per l'uscita verso il bersaglio. Durante il colpo il
   * piano è bloccato. Restituisce null se il pallone non raggiunge la quota d'impatto.
   */
  planBagher(time: number, p: Vec3, v: Vec3, yaw: number): BagherPlan | null {
    const phase = this.s.prevPhase;
    if (!this.bagherDraw || phase === 'strike' || phase === 'impact' || phase === 'follow') return this.bagherPlan;
    this.bagherPlan = this.solveBagher(time, p, v, yaw, this.bagherDraw, this.throwTarget);
    return this.bagherPlan;
  }

  /** Difesa di una schiacciata: uscita verso il bersaglio dal punto reale di contatto `p` (stessa estrazione del piano). */
  digVelocity(p: Vec3): Vec3 {
    const draw = this.bagherDraw ?? { target: this.nominalTarget, drift: { x: 0, y: 0 }, forced: false };
    const aim = this.throwTarget ?? { x: p.x, y: p.y };
    const out = this.aimThrow(draw, p.x, p.y, p.z, aim, this.throwTarget !== null);
    this.zTarget = out.target;
    return { x: out.vx, y: out.vy, z: releaseSpeed(this.cfg.gravity, out.target, p.z) };
  }

  /** Piano di prova per la scelta del fondamentale: nessuna estrazione, uscita verticale. */
  probeBagher(time: number, p: Vec3, v: Vec3, yaw: number): BagherPlan | null {
    const setUp = this.throwSetUp;
    this.throwSetUp = null;
    const plan = this.solveBagher(time, p, v, yaw, { target: this.nominalTarget, drift: { x: 0, y: 0 }, forced: false }, null);
    this.throwSetUp = setUp;
    return plan;
  }

  private solveBagher(time: number, p: Vec3, v: Vec3, yaw: number, draw: ThrowDraw, target: PlanarVector | null): BagherPlan | null {
    const g = this.cfg.gravity;
    const def = this.bagher;
    const knee = this.cfg.athlete.touchdownKnee;
    let geo = contactGeometry([0, 0, 1], yaw, def, this.cfg.ball.radius, knee);
    let plan: BagherPlan | null = null;
    // Quota, normale e punto d'impatto dipendono l'uno dall'altro: poche iterazioni bastano.
    for (let k = 0; k < 4; k++) {
      const t = descendingRootTime(p.z, v.z, geo.height, g);
      if (!Number.isFinite(t)) return null;
      const incoming = { x: v.x, y: v.y, z: v.z - g * t };
      const x0 = p.x + v.x * t;
      const y0 = p.y + v.y * t;
      // Modalità singola: rilancio sulla verticale del punto d'impatto, così il corpo non arretra a ogni bagher.
      // Lontano dal centro del campo il rilancio riporta gradualmente verso il centro (il campo è finito).
      const r = Math.hypot(x0, y0);
      const home = r > HOME_RADIUS ? Math.min(HOME_PULL_MAX, (r - HOME_RADIUS) / 2) / r : 0;
      const aim = target ?? { x: x0 * (1 - home), y: y0 * (1 - home) };
      const out = this.aimThrow(draw, x0, y0, geo.height, aim, target !== null);
      const outgoing = { x: out.vx, y: out.vy, z: releaseSpeed(g, out.target, geo.height) };
      const rebound = solveRebound(incoming, outgoing, yaw, def.params.platform);
      plan = { time: time + t, height: geo.height, offset: geo.offset, incoming, outgoing, rebound, target: out.target };
      geo = contactGeometry(rebound.n, yaw, def, this.cfg.ball.radius, knee);
    }
    return plan;
  }

  /** Punto ideale di ricezione nel mondo per la fase corrente: piano del bagher o asse di palleggio. */
  receptionPoint(phase: JugglePhase, pose: PlanarPose): PlanarVector {
    return isBagherPhase(phase) && this.bagherPlan ? bodyPointToWorld(pose, this.bagherPlan.offset) : { ...this.axis };
  }

  /** Reset deterministico: nuovo stato del gesto, generatori ri-inizializzati, nessuna memoria del ciclo. */
  reset(): void {
    this.s = createGestureState();
    this.gazeFeasible = null;
    this.sampler.reset();
    this.drift.reset();
    this.forcedDrifts = 0;
    this.zTarget = this.nominalTarget;
    this.axis.x = this.idealOffset.x;
    this.axis.y = this.idealOffset.y;
    this.lateral = { x: 0, y: 1 };
    this.throwTarget = null;
    this.throwSetUp = null;
    this.spikePlan = null;
    this.jumpStage = null;
    this.grounded = false;
    this.gesture = this.jumpGesture;
    this.jump = palleggioJump(this.jumpGesture, this.cfg.gravity);
    this.cancelBagher();
    this.bagherThrow = null;
  }

  /** Copia dello stato del gesto (diagnostica e test di isolamento/reset). */
  get gestureState(): Readonly<GestureState> {
    return structuredClone(this.s);
  }

  get currentPlan(): ContactPlan | null {
    return this.s.plan;
  }

  /** Rilancio corrente per la telemetria: ricentraggio più deriva (palleggio o bagher). */
  get currentThrow(): { vxr: number; vyr: number; drift: PlanarVector; forced: boolean } | null {
    return this.s.plan ?? this.bagherThrow;
  }

  /** Estrae quota target e deriva di un rilancio (una volta per colpo). */
  private drawThrow(): ThrowDraw {
    const target = this.sampler.next();
    const { x: axisX, y: axisY } = this.throwTarget ?? this.axis;
    let drift = this.drift.next();
    // Nello scenario forzato la deriva è diretta verso l'origine del mondo (o +X vicino all'origine) con
    // modulo tale da non poter essere raggiunta.
    const forced = this.forcedDrifts > 0;
    if (forced) {
      this.forcedDrifts--;
      const d = Math.hypot(axisX, axisY);
      const ux = d > 0.5 ? -axisX / d : 1;
      const uy = d > 0.5 ? -axisY / d : 0;
      const speed = this.gesture.params.drift.forcedSpeed;
      drift = { x: speed * ux, y: speed * uy };
    }
    return { target, drift, forced };
  }

  /** Velocità orizzontale e quota del rilancio da (x0, y0, zRel) verso `aim`, entro i limiti di passaggio. */
  private aimThrow(draw: ThrowDraw, x0: number, y0: number, zRel: number, aim: PlanarVector, pass: boolean): { target: number; vx: number; vy: number } {
    const g = this.cfg.gravity;
    const { reception } = this.gesture.params;
    // Tempo fino al prossimo contatto: volo balistico dal rilascio al target e ritorno alla quota di presa.
    const setUp = this.throwSetUp;
    const catchZ = setUp?.height ?? reception.catchHeight + this.jump.contactLift;
    const flight = (z: number) => releaseSpeed(g, z, zRel) / g + Math.sqrt((2 * Math.max(z - catchZ, 0.1)) / g);
    let target = setUp?.apex ?? draw.target;
    let tNext = flight(target);
    // Passaggio a un altro uomo (squadra): se il volo alla quota estratta richiede una velocità orizzontale
    // oltre `maxPassSpeed` il rilancio viene alzato (al più fino a `maxPassApex`) per allungare il volo;
    // se nemmeno così basta, la velocità è limitata e il pallone ricade prima del destinatario.
    let scale = 1;
    // `exact`: l'apice è voluto (alzata di partita) e non va alzato per allungare il volo.
    if (pass && !setUp?.exact) {
      const t = cfg_team(this.cfg);
      const d = Math.hypot(aim.x - x0, aim.y - y0);
      if (d / tNext > t.maxPassSpeed && t.maxPassApex > target) {
        let lo = target;
        let hi = t.maxPassApex;
        if (d / flight(hi) > t.maxPassSpeed) lo = hi;
        else for (let k = 0; k < 40; k++) (d / flight((lo + hi) / 2) > t.maxPassSpeed ? (lo = (lo + hi) / 2) : (hi = (lo + hi) / 2));
        target = d / flight(lo) > t.maxPassSpeed ? hi : lo;
        tNext = flight(target);
      }
      if (d / tNext > t.maxPassSpeed) scale = (t.maxPassSpeed * tNext) / d;
    }
    return { target, vx: ((aim.x - x0) / tNext) * scale + draw.drift.x, vy: ((aim.y - y0) / tNext) * scale + draw.drift.y };
  }

  private makePlan(z0: number, v0: number, x0: number, y0: number, axisX: number, axisY: number, vIn: PlanarVector): ContactPlan {
    const { stroke } = this.gesture.params;
    const zLow = z0 - stroke.cushionDepth;
    const zRel = zLow + stroke.pushStroke;
    // Il riferimento parte dalla velocità delle mani (in discesa sincronizzata), non da quella del
    // pallone: la differenza è assorbita dall'urto e dalla presa, senza strappi del riferimento.
    const vStart = Math.max(Math.min(v0, 0), Math.min(this.s.antV, 0));
    // Nuovo ciclo: quota target (gaussiana troncata) e deriva estratte una volta, poi mira al bersaglio.
    const draw = this.drawThrow();
    const out = this.aimThrow(draw, x0, y0, zRel, { x: axisX, y: axisY }, this.throwTarget !== null);
    this.zTarget = out.target;
    return {
      zLow,
      zRel,
      vRel: releaseSpeed(this.cfg.gravity, this.zTarget, zRel),
      pushStarted: false,
      zr: z0,
      vr: vStart,
      ar: 0,
      aBrake: Math.min(brakingAcceleration(vStart, stroke.cushionDepth), stroke.maxPlanAcceleration),
      aPush: 0,
      xr: x0,
      yr: y0,
      vxr: out.vx,
      vyr: out.vy,
      vxc: Number.isFinite(vIn.x) ? vIn.x : 0,
      vyc: Number.isFinite(vIn.y) ? vIn.y : 0,
      drift: draw.drift,
      forced: draw.forced,
    };
  }

  /** Riferimento del giunto con feedforward: ctrl = q* + (kv/kp)·q̇*. */
  private ref(out: Record<string, number>, name: string, q: number, qd: number): void {
    out[name] = q + (this.ff[name] ?? 0) * qd;
  }

  /** Posa di riposo delle braccia lungo i fianchi, con piccola oscillazione sincronizzata con la corsa. */
  private restPose(stridePhase: number, side: 1 | -1): { q: ArmPose; qd: ArmPose } {
    const a = this.cfg.athlete;
    const r = a.restArm;
    // Braccio opposto alla gamba: il sinistro va avanti mentre la gamba destra oscilla in avanti.
    const u = 2 * Math.PI * (stridePhase - 0.16 - (side === 1 ? 0 : 0.5));
    const uRate = Math.PI * a.stepFrequency; // 2π · (passi/s)/2
    const q: ArmPose = { ...r, flex: r.flex + a.restArmSwing * Math.cos(u) };
    const qd = mapPose(() => 0);
    qd.flex = -a.restArmSwing * Math.sin(u) * uRate;
    return { q, qd };
  }

  /** Riferimenti di entrambe le braccia per due bersagli dei palmi (IK generica se disponibile). */
  private armsTowards(
    tick: number,
    palmL: Vec3,
    palmR: Vec3,
    palmVz: number,
    palmAz: number,
    inp: ControllerInput,
    sv: [Vec3, Vec3],
    R: ArrayLike<number>,
    palmVxy: PlanarVector = { x: 0, y: 0 },
  ): [ArmReference, ArmReference] {
    if (this.arms) return this.arms.solve(tick, [palmL, palmR], palmVz, palmAz, palmVxy);
    const pv = { x: palmVxy.x, y: palmVxy.y, z: palmVz };
    return [
      this.armTowards(1, palmL, pv, inp.shoulderLeft, sv[0], inp.armLeft, R),
      this.armTowards(-1, palmR, pv, inp.shoulderRight, sv[1], inp.armRight, R),
    ];
  }

  /** IK del braccio per un bersaglio del palmo: riferimenti e velocità (feedforward). */
  private armTowards(
    sgn: 1 | -1,
    palm: Vec3,
    /** Velocità del palmo nel mondo [m/s] (feedforward). */
    palmV: Vec3,
    shoulder: Vec3,
    sv: Vec3,
    arm: ArmMeasure,
    R: ArrayLike<number>,
  ): { q: ArmPose; qd: ArmPose } {
    // Polso desiderato rispetto alla spalla: il palmo sta sopra il polso (verticale nel mondo) e verso
    // la linea mediana (asse laterale del corpo, che segue lo yaw). Vettori portati nel riferimento del
    // tronco (yaw e inclinazione attorno a Y, flessione laterale nulla: lo stesso riferimento vale per
    // entrambe le braccia speculari).
    const lat = this.lateral;
    const inward = sgn * HAND_PALM_INWARD;
    const w = toBodyFrame(R, [
      palm.x + inward * lat.x - shoulder.x,
      palm.y + inward * lat.y - shoulder.y,
      palm.z - HAND_PALM - shoulder.z,
    ]);
    const wv = toBodyFrame(R, [palmV.x - sv.x, palmV.y - sv.y, palmV.z - sv.z]);
    const hh = 0.005;
    // Gomiti aperti verso l'esterno (swivel attorno alla retta spalla-polso); il polso resta sul bersaglio.
    const sw = feasibleSwivel(w[0], w[1], w[2], sgn, this.gesture.params.posture.elbowSwivel);
    const a0 = armIKSwivel(w[0], w[1], w[2], sgn, sw);
    const a1 = armIKSwivel(w[0] + wv[0] * hh, w[1] + wv[1] * hh, w[2] + wv[2] * hh, sgn, sw);
    // Mano verticale (nel mondo) rispetto alla posa MISURATA del braccio (compensa il ritardo di spalla e gomito).
    const want = toBodyFrame(R, [-HAND_PALM_INWARD * lat.x, -HAND_PALM_INWARD * lat.y, HAND_PALM]);
    const w0 = wristForVerticalHand(arm, want);
    const w1 = wristForVerticalHand(
      {
        abd: arm.abd + arm.abdRate * hh,
        flex: arm.flex + arm.flexRate * hh,
        rot: arm.rot + arm.rotRate * hh,
        elbow: arm.elbow + arm.elbowRate * hh,
      },
      want,
    );
    return {
      q: { abd: a0.abd, flex: a0.flex, rot: a0.rot, elbow: a0.elbow, wristFlex: w0.flex, wristDev: w0.dev },
      qd: {
        abd: (a1.abd - a0.abd) / hh,
        flex: (a1.flex - a0.flex) / hh,
        rot: (a1.rot - a0.rot) / hh,
        elbow: (a1.elbow - a0.elbow) / hh,
        wristFlex: (w1.flex - w0.flex) / hh,
        wristDev: (w1.dev - w0.dev) / hh,
      },
    };
  }

  /** Collo: postura a riposo, sguardo verso il pallone in ricezione (peso `lean`), testa orizzontale col busto in avanti. */
  private neck(targets: Record<string, number>, inp: ControllerInput, lean: number, leanRate: number, trunk: number): void {
    // Corsa: la testa torna neutra (sguardo avanti) invece dell'estensione di riposo del fondamentale.
    const ps = this.gesture.params.posture;
    const neckRest = ps.neckRest * (1 - (inp.posture?.headLevel ?? 0));
    const neckSpan = ps.neckExtension - neckRest;
    // Busto in avanti (trunk < 0): il collo si estende di altrettanto, lo sguardo resta orizzontale.
    const neckComp = Math.min(0, trunk) * (1 - lean);
    let neckQ = -(neckRest + neckSpan * lean) + neckComp;
    let neckQd = -neckSpan * leanRate;
    this.gazeFeasible = null;
    if (this.gazeSolver && inp.headCenter && lean > 0) {
      // Volontà «guarda il pallone» (IK generica sul solo collo), pesata come l'inclinazione:
      // a riposo il collo resta alla postura eretta, in ricezione segue il pallone.
      const g = this.gazeSolver.gaze(inp.tick, inp.headCenter, inp.ballPosition, inp.ballVelocity);
      this.gazeFeasible = g.feasible;
      // Bagher: il pallone arriva sotto il mento, ma la testa si ferma circa all'orizzonte (minimo smussato
      // tra sguardo e limite; il busto in avanti, trunk < 0, è già parte dell'inclinazione della testa).
      const limit = this.s.headLimit;
      const gaze = limit ? softCap(g.q, limit.drop + trunk, limit.blend) : { q: g.q, slope: 1 };
      neckQ = -neckRest * (1 - lean) + gaze.q * lean + neckComp;
      neckQd = (gaze.q + neckRest) * leanRate + g.qd * gaze.slope * lean;
    }
    this.ref(targets, 'a_collo_flex', neckQ, neckQd);
  }

  /** Tavola dello storyboard (palleggio, bagher o schiacciata) di una fase. */
  stepOf(phase: JugglePhase) {
    if (isSpikePhase(phase)) return this.spike.phases[phase];
    return isBagherPhase(phase) ? this.bagher.phases[phase] : this.gesture.phases[phase];
  }

  /**
   * Bagher: mani giunte e braccia tese, piano degli avambracci orientato dal piano di ricezione, piegata ed
   * estensione delle gambe. Nessuna presa e nessuna forza sul pallone: l'uscita nasce dal contatto con il
   * piano (normale e velocità) calcolato dal solver.
   */
  private computeBagher(inp: ControllerInput, phase: BagherPhase, recompute: boolean): ControllerOutput {
    const s = this.s;
    const def = this.bagher;
    const { posture, timing } = def.params;
    const targets: Record<string, number> = {};
    const h = 0.002;
    this.updateBodyFrame(inp.bodyPose);
    const yaw = Math.atan2(-this.lateral.x, this.lateral.y);
    if (!recompute) {
      s.palmVxyPrev = s.palmVxy;
      s.lastAcc = 0;
      s.prevVz = inp.ballVelocity.z;
      s.prevTick = inp.tick;
      s.prevShoulder = null;
      s.shoulderVel = [
        { x: 0, y: 0, z: 0 },
        { x: 0, y: 0, z: 0 },
      ];
    }
    s.palmVxy = { x: 0, y: 0 };
    s.palmL = null;
    s.palmR = null;
    s.plan = null;
    s.follow = null;
    const phaseChanged = phase !== s.prevPhase;
    if (phaseChanged) {
      const measured = (m: ArmMeasure): ArmPose => ({ abd: m.abd, flex: m.flex, rot: m.rot, elbow: m.elbow, wristFlex: 0, wristDev: 0 });
      s.fromPose = s.lastPose ? [{ ...s.lastPose[0] }, { ...s.lastPose[1] }] : [measured(inp.armLeft), measured(inp.armRight)];
      s.fromLean = s.lastLean;
      s.fromTrunk = s.lastTrunk;
      s.fromTilt = s.lastTilt;
      s.fromAdd = [...s.lastAdd];
      const plan = this.bagherPlan;
      if (phase === 'impact' && plan && this.bagherDraw) {
        this.zTarget = plan.target;
        this.bagherThrow = { vxr: plan.outgoing.x, vyr: plan.outgoing.y, drift: this.bagherDraw.drift, forced: this.bagherDraw.forced };
      }
    }
    s.prevPhase = phase;
    const step = def.phases[phase];
    // Unione delle mani e piegata interpolano dalla posa d'ingresso; il colpo insegue direttamente il piano.
    const elapsed = Math.max(0, inp.time - inp.armPhaseStart);
    const dur = step.blend ? timing[step.blend] : 0;
    const w = dur > 0 ? smoothstep(elapsed / dur) : 1;
    const wRate = dur > 0 ? smoothstepRate(elapsed / dur) / dur : 0;
    const mix = (from: number, goal: number, rate: number): [number, number] => [from + (goal - from) * w, rate * w + (goal - from) * wRate];

    // Profilo del colpo rispetto all'impatto previsto; prima del colpo si resta nella posa pronta.
    const plan = this.bagherPlan;
    const n = plan?.rebound.n ?? [0, 0, 1];
    const speeds = plan ? strikeSpeeds(plan.rebound, def) : { lift: 0, swing: 0 };
    const ready = !plan || phase === 'platform' || phase === 'crouch';
    const tau = ready ? -Infinity : inp.time - plan.time;
    const pose0: StrikePose = strikePose(tau, speeds, def);
    const pose1: StrikePose = strikePose(tau + h, speeds, def);

    // Gambe: andatura finché ci si sposta, poi piegata ed estensione.
    const gait = inp.gait ?? this.standing;
    const knee = this.cfg.athlete.touchdownKnee;
    const stance: StanceGoal | undefined =
      step.body.legs === 'stance'
        ? { now: stanceLegs(pose0.lift, def, knee), ahead: stanceLegs(pose1.lift, def, knee), lift: [pose0.lift, pose1.lift], blend: timing.crouchDuration }
        : undefined;
    const body = this.legsAndBody(targets, inp, step.body.legs, phaseChanged, gait.now, gait.ahead, stance ? h : gait.h, stance);

    // Tronco in avanti, spalle inclinate con il piano, sguardo verso il pallone.
    const [trunk, trunkRate] = mix(s.fromTrunk, -posture.trunkLean, 0);
    const [lean, leanRate] = mix(s.fromLean, 1, 0);
    const [tilt, tiltRate] = mix(s.fromTilt, shoulderTilt(n, yaw, def), 0);
    s.lastTrunk = trunk;
    s.lastLean = lean;
    s.lastTilt = tilt;
    this.ref(targets, 'a_lombare_flex', -trunk, -trunkRate);
    this.ref(targets, 'a_lombare_lat', tilt, tiltRate);
    s.headLimit = { drop: posture.maxHeadDrop, blend: posture.headDropBlend };
    this.neck(targets, inp, lean, leanRate, trunk);

    // Braccia: piano d'impatto ruotato dal profilo del colpo attorno alle spalle misurate.
    const R = inp.torsoRotation ?? IDENTITY;
    const shoulders: [Vec3, Vec3] = [inp.shoulderLeft, inp.shoulderRight];
    const frame = platformFrame(n, yaw);
    const arms0 = platformArms(pitchPlatform(frame, pose0.pitch), shoulders, R, def);
    const arms1 = platformArms(pitchPlatform(frame, pose1.pitch), shoulders, R, def);
    const poses: ArmPose[] = [];
    for (const [i, side] of [
      [0, 'sx'],
      [1, 'dx'],
    ] as const) {
      const from = s.fromPose![i];
      const q = {} as ArmPose;
      const put = (name: string, a: number, goal: number, next: number): number => {
        const [v, vd] = mix(a, goal, (next - goal) / h);
        this.ref(targets, `a_${name}_${side}`, v, vd);
        return v;
      };
      const a0 = arms0[i];
      const a1 = arms1[i];
      q.abd = put('spalla_abd', from.abd, a0.q.abd, a1.q.abd);
      q.flex = put('spalla_flex', from.flex, a0.q.flex, a1.q.flex);
      q.rot = put('spalla_rot', from.rot, a0.q.rot, a1.q.rot);
      q.elbow = put('gomito', from.elbow, a0.q.elbow, a1.q.elbow);
      q.wristFlex = put('polso_flex', from.wristFlex, a0.q.wristFlex, a1.q.wristFlex);
      q.wristDev = put('polso_dev', from.wristDev, a0.q.wristDev, a1.q.wristDev);
      s.lastAdd[i] = put('spalla_add', s.fromAdd[i], a0.add, a1.add);
      poses.push(q);
    }
    s.lastPose = [poses[0], poses[1]];

    return {
      command: { tick: inp.tick, jointTargets: targets },
      horizontalAssist: { x: 0, y: 0, z: 0 },
      grip: false,
      requiredSpeed: releaseSpeed(this.cfg.gravity, this.zTarget, inp.ballPosition.z),
      releaseReady: false,
      planAcceleration: 0,
      bodyLift: body.lift,
      jumpStage: this.jumpStage,
    };
  }

  /**
   * Schiacciata: braccia, tronco e gambe seguono una traiettoria continua riferita all'istante d'impatto
   * (`spikeFrame`); le fasi della statechart ne sono le tappe. Nessuna presa: l'uscita è decisa dalla legge
   * d'impatto al contatto reale.
   */
  private computeSpike(inp: ControllerInput, phase: SpikePhase, recompute: boolean): ControllerOutput {
    const s = this.s;
    const def = this.spike;
    const { timing } = def.params;
    const plan = this.spikePlan;
    const targets: Record<string, number> = {};
    this.updateBodyFrame(inp.bodyPose);
    if (!recompute) {
      s.palmVxyPrev = s.palmVxy;
      s.lastAcc = 0;
      s.prevVz = inp.ballVelocity.z;
      s.prevTick = inp.tick;
      s.prevShoulder = null;
    }
    s.palmVxy = { x: 0, y: 0 };
    s.palmL = null;
    s.palmR = null;
    s.plan = null;
    s.follow = null;
    const phaseChanged = phase !== s.prevPhase;
    if (phaseChanged) {
      if (!isSpikePhase(s.prevPhase)) {
        const measured = (m: ArmMeasure): ArmPose => ({ abd: m.abd, flex: m.flex, rot: m.rot, elbow: m.elbow, wristFlex: 0, wristDev: 0 });
        s.fromPose = s.lastPose ? [{ ...s.lastPose[0] }, { ...s.lastPose[1] }] : [measured(inp.armLeft), measured(inp.armRight)];
        s.fromLean = s.lastLean;
        s.fromTrunk = s.lastTrunk;
        s.fromTilt = s.lastTilt;
        s.fromAdd = [...s.lastAdd];
        s.spike = { start: inp.time, contact: plan?.time ?? inp.time + spikeContactDelay(def), speed: def.params.shot.speedFlat, plant: null };
      }
      // Il salto parte in modo che il contatto cada nell'istante previsto.
      if (phase === 'takeoff') {
        s.jumpShape = spikeJumpShape(def);
        s.absorb = false;
        s.jumpStart = plan ? Math.min(inp.time, plan.time - spikeContactDelay(def)) : inp.time;
        // In ritardo si accorcia al più la discesa: spinta e volo restano interi.
        s.jumpStart = Math.max(s.jumpStart, inp.time - timing.loadDuration * def.params.jump.descentFraction * 0.5);
      }
    }
    s.prevPhase = phase;
    const track = s.spike!;
    // Il piano può sparire al colpo: restano l'istante e la velocità con cui il braccio è partito.
    if (plan && phase !== 'swing' && phase !== 'finish' && phase !== 'hit') {
      track.contact = plan.time;
      track.speed = plan.shot.speed;
      track.plant = plan.standing ? null : { ...plan.takeoff };
    }
    const step = def.phases[phase];
    const swing = swingDuration(track.speed, def);
    // Dopo lo stacco il gesto è agganciato al salto, partito in tempo per l'impatto.
    const tau = s.jumpStart !== null && phase !== 'approach' ? inp.time - s.jumpStart - spikeContactDelay(def) : inp.time - track.contact;
    const H = 0.002;
    const now = spikeFrame(def, tau, swing, track.speed);
    const next = spikeFrame(def, tau + H, swing, track.speed);
    // Raccordo dalla posa lasciata dal gesto precedente.
    const x = Math.min(1, Math.max(0, (inp.time - track.start) / timing.backswingDuration));
    const w = smoothstep(x);
    const wRate = x >= 1 ? 0 : smoothstepRate(x) / timing.backswingDuration;
    const mix = (from: number, a: number, b: number): [number, number] => [from + (a - from) * w, ((b - a) / H) * w + (a - from) * wRate];

    const gait = inp.gait ?? this.standing;
    const body = this.legsAndBody(targets, inp, step.body.legs, phaseChanged, gait.now, gait.ahead, gait.h);
    this.spikeLegs(targets, inp, track.plant, now, next, H);

    const [trunk, trunkRate] = mix(s.fromTrunk, now.trunk, next.trunk);
    const leanW = smoothstep(Math.min(1, (inp.time - track.start) / 0.2));
    const lean = s.fromLean + (1 - s.fromLean) * leanW;
    s.lastTrunk = trunk;
    s.lastLean = lean;
    s.lastTilt = s.fromTilt * (1 - leanW) + now.trunkSide * w;
    this.ref(targets, 'a_lombare_flex', -trunk, -trunkRate);
    this.ref(targets, 'a_lombare_lat', s.lastTilt, ((next.trunkSide - now.trunkSide) / H) * w);
    this.neck(targets, inp, lean, 0, trunk);
    // In volo la testa resta alta: seguire il pallone fino alla mano la farebbe scattare in avanti.
    const held = now.head.weight * w;
    const free = targets.a_collo_flex;
    const neck = clamp(free * (1 - held) + (trunk - now.head.back) * held + now.neck * w, -0.9, 0.4);
    this.ref(targets, 'a_collo_flex', neck, (this.ff.a_collo_flex ?? 0) * (1 - held));

    const right = this.hand === 'right';
    const out: ArmPose[] = [];
    for (const [i, side, role] of [
      [0, 'sx', right ? 'guide' : 'hit'],
      [1, 'dx', right ? 'hit' : 'guide'],
    ] as const) {
      const from = s.fromPose![i];
      const q = {} as ArmPose;
      const put = (name: string, f: number, j: keyof SpikeArm): number => {
        const [v, rate] = mix(f, now[role][j], next[role][j]);
        this.ref(targets, `a_${name}_${side}`, v, rate);
        return v;
      };
      q.abd = put('spalla_abd', from.abd, 'abd');
      q.flex = put('spalla_flex', from.flex, 'flex');
      q.rot = put('spalla_rot', from.rot, 'rot');
      q.elbow = put('gomito', from.elbow, 'elbow');
      q.wristFlex = put('polso_flex', from.wristFlex, 'wristFlex');
      q.wristDev = from.wristDev * (1 - w);
      this.ref(targets, `a_polso_dev_${side}`, q.wristDev, -from.wristDev * wRate);
      s.lastAdd[i] = put('spalla_add', s.fromAdd[i], 'add');
      out.push(q);
    }
    s.lastPose = [out[0], out[1]];
    return {
      command: { tick: inp.tick, jointTargets: targets },
      horizontalAssist: { x: 0, y: 0, z: 0 },
      grip: false,
      requiredSpeed: 0,
      releaseReady: false,
      planAcceleration: 0,
      bodyLift: body.lift,
      jumpStage: this.jumpStage,
    };
  }

  /**
   * Gambe della schiacciata sopra quelle del salto: in appoggio i piedi si piantano davanti al bacino che
   * arriva dalla rincorsa, con quello opposto al braccio che colpisce più avanti, e il corpo li scavalca; in
   * volo si aggiungono lo slancio dello storyboard e lo sfalsamento residuo.
   */
  private spikeLegs(
    targets: Record<string, number>,
    inp: ControllerInput,
    plant: PlanarVector | null,
    now: SpikeFrame,
    next: SpikeFrame,
    h: number,
  ): void {
    const stage = this.jumpStage;
    const lead = this.hand === 'right' ? 'sx' : 'dx';
    const split = Math.atan2(this.spike.params.jump.stagger / 2, 0.8);
    if (stage === 'air') {
      for (const side of ['sx', 'dx'] as const) {
        const sign = side === lead ? 1 : -1;
        const add = (name: string, a: number, b: number) => {
          const key = `a_${name}_${side}`;
          targets[key] += a + ((b - a) / h) * (this.ff[key] ?? 0);
        };
        add('anca_flex', now.legs.hip + sign * split * now.stagger, next.legs.hip + sign * split * next.stagger);
        add('ginocchio', now.legs.knee, next.legs.knee);
        add('caviglia_flex', -0.3 * now.legs.knee, -0.3 * next.legs.knee);
      }
      this.spikeLegStyle(targets, now);
      return;
    }
    if (stage === 'land') this.spikeLegStyle(targets, now);
    const pose = inp.bodyPose;
    if (!pose || this.s.jumpStart === null || (stage !== 'descent' && stage !== 'push')) return;
    const ahead = plant ? (plant.x - pose.x) * Math.cos(pose.yaw) + (plant.y - pose.y) * Math.sin(pose.yaw) : 0;
    const w = smoothstep(clamp((inp.time - this.s.jumpStart) / 0.25, 0, 1));
    for (const side of ['sx', 'dx'] as const) {
      // Lo sfalsamento si somma dopo il limite, che altrimenti lo annullerebbe.
      const lean = clamp(Math.atan2(ahead, 0.8), -0.25, 0.45) + (side === lead ? split : -split) * w;
      const hip = targets[`a_anca_flex_${side}`];
      const knee = targets[`a_ginocchio_${side}`];
      // Inclinata, la gamba si allunga quanto basta a tenere il piede al suolo.
      const l = legUnderHip(legVerticalExtent({ hip, knee } as LegTargets) / Math.cos(lean) - ANKLE_HEIGHT);
      targets[`a_anca_flex_${side}`] = l.hip + lean;
      targets[`a_ginocchio_${side}`] = l.knee;
      targets[`a_caviglia_flex_${side}`] = clamp(l.knee - l.hip - lean, -0.55, 0.75);
    }
    // Ultimo passo: l'attrito tiene i piedi dove li ha lasciati la corsa, quindi quello di stacco si solleva
    // e si posa più avanti.
    const u = clamp((inp.time - this.s.jumpStart) / LEAD_STEP, 0, 1);
    const step = Math.sin(Math.PI * u);
    targets[`a_anca_flex_${lead}`] += LEAD_STEP_HIP * step;
    targets[`a_ginocchio_${lead}`] += LEAD_STEP_KNEE * step;
  }

  /** Differenze fra le due gambe di questa esecuzione: appoggi dei piedi diversi a ogni ricaduta. */
  private spikeLegStyle(targets: Record<string, number>, now: SpikeFrame): void {
    for (const side of ['sx', 'dx'] as const) {
      const { hip, knee, abd } = now.sides[side];
      targets[`a_anca_flex_${side}`] += hip;
      targets[`a_ginocchio_${side}`] = Math.max(0, targets[`a_ginocchio_${side}`] + knee);
      targets[`a_caviglia_flex_${side}`] = clamp(targets[`a_caviglia_flex_${side}`] - hip, -0.55, 0.75);
      targets[`a_anca_abd_${side}`] = (targets[`a_anca_abd_${side}`] ?? 0) + abd;
    }
  }

  /** `recompute` = stesso tick ricalcolato dopo un cambio di fase (non aggiorna la stima d'accelerazione). */
  compute(inp: ControllerInput, recompute = false): ControllerOutput {
    if (isBagherPhase(inp.phase)) return this.computeBagher(inp, inp.phase, recompute);
    if (isSpikePhase(inp.phase)) return this.computeSpike(inp, inp.phase, recompute);
    const { cfg } = this;
    const { reception: rc, posture: ps, timing: tm, stroke: st, interaction: ia } = this.gesture.params;
    const dt = cfg.dt;
    const targets: Record<string, number> = {};
    const phase: PalleggioPhase = inp.phase;
    this.applySetStyle(phase);
    const R = inp.torsoRotation ?? IDENTITY;
    this.updateBodyFrame(inp.bodyPose);
    const lat = this.lateral;
    if (!recompute) this.s.palmVxyPrev = this.s.palmVxy;
    // Tavola dello storyboard: intenzioni di mani e tronco e interazione ammessa nella fase.
    const step = this.gesture.phases[phase];
    const prevStep = this.s.prevPhase === null ? null : this.stepOf(this.s.prevPhase);
    if (step.hands === 'carry') this.bagherThrow = null;
    // Il limite della testa del bagher resta finché le braccia scendono (lo sguardo sfuma con esse).
    if (step.hands !== 'toRest') this.s.headLimit = null;
    // Verso il riposo (dopo un rilascio o a palla persa: stesso profilo continuo) o verso la ricezione.
    const lowering = step.hands === 'toRest';
    const raising = step.hands === 'toReady';

    const phaseChanged = phase !== this.s.prevPhase;
    // Ingresso in QUALUNQUE fase: la transizione del tronco (se la fase ha un blend) parte dall'ultima
    // inclinazione comandata, indipendentemente dall'intenzione delle mani (es. blend in rest/contact).
    if (phaseChanged) {
      this.s.fromLean = this.s.lastLean;
      this.s.fromTrunk = this.s.lastTrunk;
      this.s.fromTilt = this.s.lastTilt;
      this.s.fromAdd = [...this.s.lastAdd];
    }
    // Ingresso in una fase di transizione delle braccia: la posa di partenza è l'ultimo riferimento.
    if (phaseChanged && (lowering || raising)) {
      const measured = (m: ArmMeasure): ArmPose => ({ ...m, wristFlex: 0, wristDev: 0 });
      this.s.fromPose = this.s.lastPose
        ? [{ ...this.s.lastPose[0] }, { ...this.s.lastPose[1] }]
        : [measured(inp.armLeft), measured(inp.armRight)];
      // Braccia già basse (palla persa a riposo o in discesa, es. pallone irraggiungibile): nessuna
      // ritrazione alla quota di presa, che le farebbe risalire verso il pallone; si prosegue verso il
      // riposo (oscillazione della corsa) dalla posa corrente.
      const armsDown = prevStep !== null && (prevStep.hands === 'rest' || prevStep.hands === 'toRest' || prevStep.hands === 'platform' || prevStep.hands === 'spike');
      const follow = prevStep?.hands === 'follow' ? this.s.follow : null;
      if (lowering && armsDown) {
        this.s.retractPose = [{ ...this.s.fromPose[0] }, { ...this.s.fromPose[1] }];
      } else if (lowering && follow) {
        // Discesa durante l'accompagnamento (es. passaggio a un altro uomo, pallone da inseguire): il
        // pallone è già separato, nessuna ritrazione sotto la quota di presa; le braccia completano
        // l'estensione sopra la testa (scarto che decade in `retractDecay`) e poi scendono a riposo.
        const zero = { x: 0, y: 0, z: 0 };
        const z = follow.goalRel + (this.s.lastLegs?.['lift'] ?? 0);
        const sp = rc.palmHalfSpacing;
        const [l, r] = this.armsTowards(
          inp.tick,
          { x: this.axis.x + sp * lat.x, y: this.axis.y + sp * lat.y, z },
          { x: this.axis.x - sp * lat.x, y: this.axis.y - sp * lat.y, z },
          0,
          0,
          inp,
          [zero, zero],
          R,
        );
        this.s.retractPose = [l.q, r.q];
      } else if (lowering) {
        // Ritrazione subito dopo il rilascio: le mani scendono sotto la quota di presa (come un
        // bersaglio filtrato a 50 ms) per separarsi dal pallone, poi proseguono verso il riposo.
        const zero = { x: 0, y: 0, z: 0 };
        const z = rc.catchHeight - rc.palmBelowBall - ps.retractDrop;
        const sp = rc.palmHalfSpacing;
        const [l, r] = this.armsTowards(
          inp.tick,
          { x: this.axis.x + sp * lat.x, y: this.axis.y + sp * lat.y, z },
          { x: this.axis.x - sp * lat.x, y: this.axis.y - sp * lat.y, z },
          0,
          0,
          inp,
          [zero, zero],
          R,
        );
        this.s.retractPose = [l.q, r.q];
      }
    }
    this.s.prevPhase = phase;
    const elapsed = Math.max(0, inp.time - inp.armPhaseStart);
    // Avanzamento della transizione della fase (durata nominale dallo storyboard; 1 se non interpolata).
    const dur = blendDuration(this.gesture, phase);
    const sArm = dur > 0 ? smoothstep(elapsed / dur) : 1;
    const sArmRate = dur > 0 ? smoothstepRate(elapsed / dur) / dur : 0;

    // --- Andatura (gambe + bacino) dallo stato locomotorio -----------------------------
    const gait = inp.gait ?? this.standing;
    const h = gait.h;
    const g0 = gait.now;
    const g1 = gait.ahead;
    // Andatura o salto (quota verticale del corpo integrata con mani e inseguimento).
    const body = this.legsAndBody(targets, inp, step.body.legs, phaseChanged, g0, g1, h);
    const lift = body.lift;
    const liftVel = body.liftVel;
    // --- Schiena e sguardo: inclinazione all'indietro in ricezione/rilancio -------------
    // Peso 0 con le braccia a riposo, 1 in ricezione; la transizione segue quella delle braccia.
    let lean: number;
    let leanRate = 0;
    // Peso dello sguardo (0 eretto, 1 verso il pallone) e inclinazione del tronco [rad] per intenzione.
    const leanGoal = step.body.trunk === 'upright' ? 0 : 1;
    // Tronco eretto nello storyboard = nessuna autorità del fondamentale: vale la postura dell'andatura
    // (busto in avanti; `trunk` positivo = indietro). Ricezione e salto: inclinazione del fondamentale.
    const reactive = -(inp.posture?.trunkLean ?? 0);
    const trunkGoal = step.body.trunk === 'receive' ? ps.backLean : step.body.trunk === 'aerial' ? ps.aerialLean : reactive;
    let trunk = trunkGoal;
    let trunkRate = 0;
    if (dur > 0) {
      lean = this.s.fromLean + (leanGoal - this.s.fromLean) * sArm;
      leanRate = (leanGoal - this.s.fromLean) * sArmRate;
      trunk = this.s.fromTrunk + (trunkGoal - this.s.fromTrunk) * sArm;
      trunkRate = (trunkGoal - this.s.fromTrunk) * sArmRate;
    } else lean = leanGoal;
    this.s.lastLean = lean;
    this.s.lastTrunk = trunk;
    // lombare_flex negativo = tronco inclinato all'indietro (asse +Y, il corpo guarda verso +X).
    this.ref(targets, 'a_lombare_flex', -trunk, -trunkRate);
    // Dopo un bagher spalle e tronco tornano neutri con la transizione della fase.
    const undo = dur > 0 ? 1 - sArm : 0;
    this.s.lastTilt = this.s.fromTilt * undo;
    this.ref(targets, 'a_lombare_lat', this.s.lastTilt, dur > 0 ? -this.s.fromTilt * sArmRate : 0);
    this.s.lastAdd = [this.s.fromAdd[0] * undo, this.s.fromAdd[1] * undo];
    this.ref(targets, 'a_spalla_add_sx', this.s.lastAdd[0], dur > 0 ? -this.s.fromAdd[0] * sArmRate : 0);
    this.ref(targets, 'a_spalla_add_dx', this.s.lastAdd[1], dur > 0 ? -this.s.fromAdd[1] * sArmRate : 0);
    this.neck(targets, inp, lean, leanRate, trunk);

    // --- Stato del pallone ------------------------------------------------------------
    const p = inp.ballPosition;
    const v = inp.ballVelocity;
    if (!recompute) {
      this.s.lastAcc = this.s.prevTick === inp.tick - 1 ? (v.z - this.s.prevVz) / dt : 0;
      this.s.prevVz = v.z;
      this.s.prevTick = inp.tick;
    }
    if (!recompute) {
      // Velocità delle spalle (il tronco reagisce alla spinta): entra nel feedforward dell'IK.
      if (this.s.prevShoulder) {
        const d = (a: Vec3, b: Vec3): Vec3 => ({ x: (a.x - b.x) / dt, y: (a.y - b.y) / dt, z: (a.z - b.z) / dt });
        this.s.shoulderVel = [d(inp.shoulderLeft, this.s.prevShoulder[0]), d(inp.shoulderRight, this.s.prevShoulder[1])];
      }
      this.s.prevShoulder = [{ ...inp.shoulderLeft }, { ...inp.shoulderRight }];
    }
    // Pallone in presa: riferimento integrato di frenata e spinta.
    const inContactPhase = step.hands === 'carry';
    // Il riferimento orizzontale parte dalla velocità dei palmi prima dell'urto (non da quella del pallone,
    // già deviata dal primo impatto): le mani proseguono senza strappi verso la velocità del rilancio.
    // Nuovo ciclo all'ingresso in presa da una fase con pallone libero: il piano del ciclo precedente
    // (conservato durante rilascio e accompagnamento per la telemetria) non si riusa.
    if (inContactPhase && phaseChanged && prevStep?.hands !== 'carry') this.s.plan = null;
    if (inContactPhase && this.s.plan === null) {
      const aim = this.throwTarget ?? this.axis;
      this.s.plan = this.makePlan(p.z, v.z, p.x, p.y, aim.x, aim.y, this.s.palmVxyPrev);
    }
    if (!inContactPhase && step.hands !== 'separate' && step.hands !== 'follow') this.s.plan = null;
    const requiredSpeed = releaseSpeed(cfg.gravity, this.zTarget, p.z);
    const pl = this.s.plan;
    if (pl && inContactPhase && !recompute) {
      // Riferimento integrato a passo fisso: frenata fino a v=0 in zLow, spinta fino a vRel in zRel,
      // poi crociera a vRel (accelerazione nulla) finché il pallone misurato non raggiunge la velocità necessaria.
      if (!pl.pushStarted && pl.vr >= 0) {
        pl.zRel = pl.zr + st.pushStroke;
        pl.vRel = releaseSpeed(cfg.gravity, this.zTarget, pl.zRel);
        pl.aPush = Math.min(pushAcceleration(pl.vRel, st.pushStroke), st.maxPlanAcceleration);
        pl.pushStarted = true;
      }
      // In spinta l'accelerazione si annulla gradualmente avvicinandosi a vRel (costante `pushTaper`):
      // niente gradino di accelerazione, quindi niente frustata di gomito e polso al rilascio.
      pl.ar = !pl.pushStarted
        ? pl.aBrake
        : Math.max(0, Math.min(pl.aPush, (pl.vRel - pl.vr) / st.pushTaper));
      pl.vr += pl.ar * dt;
      pl.zr += pl.vr * dt;
      const k = Math.min(1, dt / tm.horizontalBlend);
      pl.vxc += (pl.vxr - pl.vxc) * k;
      pl.vyc += (pl.vyr - pl.vyc) * k;
      pl.xr += pl.vxc * dt;
      pl.yr += pl.vyc * dt;
    }
    const planAcc = pl && inContactPhase ? pl.ar : 0;

    // --- Bersagli dei palmi --------------------------------------------------------------
    const below = rc.palmBelowBall;
    const axis = this.axis;
    let palmZ: number;
    let palmVz = 0;
    let cx = clamp(p.x, axis.x - rc.trackRange, axis.x + rc.trackRange);
    let cy = clamp(p.y, axis.y - rc.trackRange, axis.y + rc.trackRange);
    // Le mani seguono la verticale del pallone: velocità orizzontale del pallone in feedforward
    // (nulla dove il bersaglio è saturato), così all'impatto non c'è velocità relativa orizzontale.
    let palmVx = cx === p.x ? v.x : 0;
    let palmVy = cy === p.y ? v.y : 0;
    switch (step.hands) {
      case 'spike': // solo nella schiacciata (`computeSpike`)
      case 'platform': // solo nel bagher (`computeBagher`)
      case 'toRest':
      case 'rest':
      case 'toReady':
        // Posa di ricezione (davanti alla fronte), raggiunta alla fine della risalita; solidale con la
        // quota del corpo (caricamento e salto): le mani salgono e scendono con il bacino.
        palmZ = rc.catchHeight - below - rc.readyDrop + lift;
        palmVz = liftVel;
        break;
      case 'high': {
        // Mani alte sopra la fronte, solidali con il corpo (atterraggio, ripetizioni ravvicinate):
        // dalla quota relativa d'ingresso alla posa di ricezione con la transizione della fase.
        const goalRel = rc.catchHeight - below - rc.readyDrop;
        if (phaseChanged || this.s.highFromRel === null) this.s.highFromRel = (this.s.palmL?.z ?? goalRel + lift) - lift;
        const from = this.s.highFromRel;
        palmZ = from + (goalRel - from) * sArm + lift;
        palmVz = liftVel + (goalRel - from) * sArmRate;
        break;
      }
      case 'sync': {
        // Sincronizzazione: le mani accelerano verso il basso (aSync) fino a `syncRatio`·v del pallone
        // e la discesa parte alla distanza residua per cui raggiungono quella velocità all'impatto:
        // con accelerazione a da ferme, t1 = vs/a e il pallone chiude g* = t1·(|v| - vs/2).
        const palmCatch = rc.catchHeight - below + lift;
        if (this.s.antZ === null || recompute) {
          this.s.antZ ??= this.s.palmL?.z ?? palmCatch;
        }
        if (!recompute && !this.s.syncStarted && liftVel !== 0) {
          // Prima della discesa sincronizzata le mani salgono con il corpo in volo.
          this.s.antZ += liftVel * dt;
        }
        if (!recompute) {
          const aSync = st.syncAcceleration;
          const gap = p.z - below - this.s.antZ;
          const vs = st.syncRatio * Math.max(-v.z, 0);
          const gStart = (vs / aSync) * (Math.max(-v.z, 0) - vs / 2) + 0.005;
          if (v.z < 0 && gap <= gStart) this.s.syncStarted = true;
          // La discesa si ferma dopo `syncDepth` metri (niente fuga del riferimento verso il basso).
          const room = this.s.antZ - (palmCatch - st.syncDepth);
          const vGoal = this.s.syncStarted && room > 0 ? Math.max(-vs, -room / 0.01) : 0;
          this.s.antV += clamp(vGoal - this.s.antV, -aSync * dt, aSync * dt);
          this.s.antZ += this.s.antV * dt;
        }
        palmZ = this.s.antZ;
        palmVz = this.s.antV;
        break;
      }
      case 'carry': {
        // Le mani (con il pallone in presa) inseguono il riferimento integrato dal controllore;
        // in orizzontale il riferimento converge sull'asse di palleggio.
        palmZ = (pl ? pl.zr : p.z) - below;
        palmVz = pl ? pl.vr : v.z;
        cx = pl ? pl.xr : axis.x;
        cy = pl ? pl.yr : axis.y;
        palmVx = pl ? pl.vxc : 0;
        palmVy = pl ? pl.vyc : 0;
        break;
      }
      case 'separate':
        // Presa disattivata: le mani frenano e il pallone, più veloce, si separa.
        this.s.releasePalmZ ??= (this.s.palmL?.z ?? p.z - below) - ps.releaseDrop;
        palmZ = this.s.releasePalmZ;
        cx = axis.x;
        cy = axis.y;
        palmVx = 0;
        palmVy = 0;
        break;
      case 'follow': {
        // Accompagnamento dopo il rilascio: dalla posa di rilascio (`releaseDrop` sotto l'ultima quota
        // dei palmi, velocità iniziale nulla: il pallone, più veloce, si separa) le braccia si estendono
        // sopra la testa fino alla distanza spalla-polso `followReach`·(omero + avambraccio), con le mani
        // sull'asse di palleggio. Quote relative al corpo (solidali con volo e atterraggio).
        if (this.s.follow === null) {
          const fromRel = (this.s.palmL?.z ?? p.z - below) - ps.releaseDrop - lift;
          // Polso: palmo spostato verso l'esterno di HAND_PALM_INWARD (vedi `armTowards`).
          const wristOut = rc.palmHalfSpacing + HAND_PALM_INWARD;
          let dh = 0;
          let shZ = 0;
          for (const [sh, sgn] of [
            [inp.shoulderLeft, 1],
            [inp.shoulderRight, -1],
          ] as const) {
            dh = Math.max(dh, Math.hypot(axis.x + sgn * wristOut * lat.x - sh.x, axis.y + sgn * wristOut * lat.y - sh.y));
            shZ += sh.z / 2;
          }
          const r = ps.followReach * (UPPER_ARM + FOREARM);
          const goalRel = shZ - lift + HAND_PALM + Math.sqrt(Math.max(r * r - dh * dh, 0));
          // Mai verso il basso: l'accompagnamento non riporta le mani sotto la posa di rilascio.
          this.s.follow = { fromRel, goalRel: Math.max(goalRel, fromRel), start: inp.time };
        }
        const f = this.s.follow;
        const x = (inp.time - f.start) / tm.followDuration;
        palmZ = f.fromRel + (f.goalRel - f.fromRel) * smoothstep(x) + lift;
        palmVz = liftVel + ((f.goalRel - f.fromRel) * smoothstepRate(x)) / tm.followDuration;
        // Mai contro il pallone in uscita: palmi sotto la sua superficie inferiore di `followClearance`
        // (quota e velocità misurate), così l'estensione non lo colpisce di nuovo.
        const cap = p.z - below - ps.followClearance;
        if (palmZ > cap) {
          palmZ = cap;
          palmVz = Math.min(palmVz, v.z);
        }
        cx = axis.x;
        cy = axis.y;
        palmVx = 0;
        palmVy = 0;
        break;
      }
    }
    if (step.hands !== 'separate') this.s.releasePalmZ = null;
    if (step.hands !== 'follow') this.s.follow = null;
    if (step.hands !== 'high') this.s.highFromRel = null;
    if (step.hands !== 'sync') {
      this.s.antZ = null;
      this.s.antV = 0;
      this.s.syncStarted = false;
    }
    // Palmi ai lati del pallone lungo l'asse laterale del corpo (segue lo yaw).
    const spacing = rc.palmHalfSpacing;
    this.s.palmL = { x: cx + spacing * lat.x, y: cy + spacing * lat.y, z: palmZ };
    this.s.palmR = { x: cx - spacing * lat.x, y: cy - spacing * lat.y, z: palmZ };

    const poses: ArmPose[] = [];
    const reach =
      step.hands === 'rest' || lowering
        ? null
        : this.armsTowards(inp.tick, this.s.palmL, this.s.palmR, palmVz, inContactPhase ? planAcc : 0, inp, this.s.shoulderVel, R, {
            x: palmVx,
            y: palmVy,
          });
    if (!recompute || inContactPhase) this.s.palmVxy = reach ? { x: palmVx, y: palmVy } : { x: 0, y: 0 };
    for (const [i, side, sgn] of [
      [0, 'sx', 1],
      [1, 'dx', -1],
    ] as const) {
      let q: ArmPose;
      let qd: ArmPose;
      let bias: ArmPose | undefined;
      if (reach) ({ q, qd, bias } = reach[i]);
      else if (inp.posture) ({ q, qd } = inp.posture.arms[i]);
      else ({ q, qd } = this.restPose(g0.stridePhase, sgn));
      if (lowering && this.s.fromPose && this.s.retractPose) {
        // Dalla ritrazione al riposo (smoothstep); lo scarto iniziale dalla posa di rilascio decade
        // con costante di tempo 50 ms, senza feedforward (come il vecchio bersaglio filtrato).
        const from = this.s.fromPose[i];
        const ret = this.s.retractPose[i];
        const goal = q;
        const goalRate = qd;
        const decay = Math.exp(-elapsed / tm.retractDecay);
        q = mapPose((k) => ret[k] + (goal[k] - ret[k]) * sArm + (from[k] - ret[k]) * decay);
        qd = mapPose((k) => goalRate[k] * sArm + (goal[k] - ret[k]) * sArmRate);
      } else if (raising && this.s.fromPose) {
        // Interpolazione in spazio giunti dalla posa d'ingresso (profilo smoothstep, velocità continua).
        const from = this.s.fromPose[i];
        const goal = q;
        const goalRate = qd;
        q = mapPose((k) => from[k] + (goal[k] - from[k]) * sArm);
        qd = mapPose((k) => goalRate[k] * sArm + (goal[k] - from[k]) * sArmRate);
      }
      poses.push(q);
      // Feedforward di coppia dell'IK (τ/kp), solo fuori dalle transizioni interpolate.
      if (bias && !raising) q = mapPose((k) => q[k] + bias[k]);
      this.ref(targets, `a_spalla_abd_${side}`, q.abd, qd.abd);
      // Riferimento entro il limite di `spalla_abd` (-0,50) con margine: niente urti sul fine corsa.
      targets[`a_spalla_abd_${side}`] = Math.max(targets[`a_spalla_abd_${side}`], -0.45);
      this.ref(targets, `a_spalla_flex_${side}`, q.flex, qd.flex);
      this.ref(targets, `a_spalla_rot_${side}`, q.rot, qd.rot);
      this.ref(targets, `a_gomito_${side}`, q.elbow, qd.elbow);
      this.ref(targets, `a_polso_flex_${side}`, clamp(q.wristFlex, -1.55, 1.15), qd.wristFlex);
      // Uscita dal bagher: i polsi lasciano le mani giunte con la transizione, oltre il limite del palleggio.
      const devMax = lowering || raising ? Math.max(0.38, this.s.fromPose?.[i].wristDev ?? 0) : 0.38;
      this.ref(targets, `a_polso_dev_${side}`, clamp(q.wristDev, -0.38, devMax), qd.wristDev);
    }
    this.s.lastPose = [poses[0], poses[1]];

    // --- Rilascio: velocità necessaria raggiunta entro la frazione di passo configurata ---
    const releaseReady =
      step.interaction.releaseOnSpeed && v.z + Math.max(this.s.lastAcc, 0) * dt * st.releaseLeadSteps >= requiredSpeed;

    // --- Assistenza orizzontale limitata: servo sulla velocità orizzontale verso (vxr, vyr) ------
    let horizontalAssist: Vec3 = { x: 0, y: 0, z: 0 };
    if (pl && inContactPhase && step.interaction.assist && !releaseReady) {
      // PD sul pallone verso il riferimento orizzontale (x è libera nella presa a due palmi), più la
      // compensazione della spinta orizzontale del vincolo di presa misurata al passo precedente.
      const d = inp.graspDisturbance ?? { x: 0, y: 0, z: 0 };
      let fx = -ia.assistKp * (p.x - pl.xr) - ia.assistKd * (v.x - pl.vxc) - d.x;
      let fy = -ia.assistKp * (p.y - pl.yr) - ia.assistKd * (v.y - pl.vyc) - d.y;
      const f = Math.hypot(fx, fy);
      if (f > ia.assistMaxHorizontal) {
        fx *= ia.assistMaxHorizontal / f;
        fy *= ia.assistMaxHorizontal / f;
      }
      horizontalAssist = { x: fx, y: fy, z: 0 };
    }

    return {
      command: { tick: inp.tick, jointTargets: targets },
      horizontalAssist,
      grip: step.interaction.grip && !releaseReady,
      requiredSpeed,
      releaseReady,
      planAcceleration: planAcc,
      bodyLift: lift,
      jumpStage: this.jumpStage,
    };
  }
}
