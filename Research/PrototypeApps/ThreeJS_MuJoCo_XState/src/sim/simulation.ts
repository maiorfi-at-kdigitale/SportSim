import type { MainModule } from '@mujoco/mujoco';
import { createActor, type Actor } from 'xstate';
import { JuggleController, type FeedforwardRatios } from '../controller/controller';
import { gaitAt } from '../controller/gait';
import { DEFAULT_CONFIG, releaseSpeed, type SimulationConfig } from '../model/config';
import { PhysicsEngine, type ContactSample, type SimulationSnapshot, type Vec3 } from '../physics/engine';
import {
  activePaths,
  ballPhase,
  isFreePhase,
  jugglePhase,
  locomotionPhase,
  regionStates,
  simMachine,
  topState,
  type BallPhase,
  type JugglePhase,
  type LocomotionPhase,
  type Region,
  type TopState,
} from '../machine/simMachine';
import { BodyIK } from '../ik/bodyIK';
import { BodyIKArmSolver, BodyIKGaze } from '../ik/bodyIntents';
import { Telemetry, type CycleInProgress, type CycleMetrics, type TransitionRecord } from '../telemetry/telemetry';

export const STABILIZATION_MODE =
  'Bacino vincolato: solo traslazione verticale attuata (root_z); rotazioni e traslazioni orizzontali bloccate';

export interface SimulationStatus {
  state: TopState;
  phase: JugglePhase | null;
  ballPhase: BallPhase | null;
  locomotion: LocomotionPhase | null;
  /** Foglie attive della macchina a stati (percorsi completi). */
  activePaths: string[];
  /** In pausa: foglie conservate nella history profonda (riprese con «Riprendi»). */
  historyPaths: string[];
  /** Ultime transizioni registrate (più recenti in fondo). */
  recentTransitions: TransitionRecord[];
  /** Piedi al suolo secondo i contatti del solver. */
  feet: 'none' | 'sx' | 'dx' | 'both';
  /** Tempo balistico previsto fino alla quota di presa [s]. */
  timeToCatch: number;
  nominalTargetZ: number;
  tick: number;
  time: number;
  ballZ: number;
  targetZ: number;
  headReferenceZ: number;
  headZ: number;
  lastCycle: CycleMetrics | null;
  currentContactMs: number;
  gripActive: boolean;
  cycles: number;
  fault: string | null;
  error: string | null;
  /** Volontà di sguardo dell'IK generica: realizzabile, al limite del collo, o non richiesta. */
  gaze: 'ok' | 'limit' | 'off';
  /** Contatti tra segmenti del corpo nell'ultimo passo (gestiti dal solver, mai compenetrazioni libere). */
  selfContacts: number;
  /** Compenetrazione massima dei contatti morbidi tra segmenti nell'ultimo passo [m]. */
  selfPenetration: number;
}

/** Il contatto è tra due segmenti del corpo (non pavimento, non pallone). */
export function isSelfContact(c: ContactSample): boolean {
  return c.bodyA !== 'world' && c.bodyB !== 'world' && c.bodyA !== 'pallone' && c.bodyB !== 'pallone';
}

const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());

/**
 * Nucleo della simulazione, indipendente dal renderer: usato dall'app e dai test/validazioni
 * in Node con lo stesso solver WASM. Un tick = un passo fisso del solver.
 */
export class Simulation {
  readonly engine: PhysicsEngine;
  readonly controller: JuggleController;
  /** Cinematica inversa generica del corpo (volontà su posizione/velocità/accelerazione dei nodi). */
  readonly ik: BodyIK;
  readonly armSolver: BodyIKArmSolver | null;
  readonly gaze: BodyIKGaze | null;
  readonly actor: Actor<typeof simMachine>;
  readonly telemetry: Telemetry;
  readonly headReferenceZ: number;
  readonly headReference: Vec3;
  readonly nominalTargetZ: number;
  readonly lastContacts: ContactSample[] = [];
  private readonly shoulderL: number;
  private readonly shoulderR: number;
  private readonly torso: number;
  private readonly head: number;
  private readonly armJoints: { q: number[]; v: number[] }[];
  private readonly palmSites: number[];
  private readonly footBodies: Record<'sx' | 'dx', string> = { sx: 'piede_sx', dx: 'piede_dx' };
  private feet: 'none' | 'sx' | 'dx' | 'both' = 'none';
  private timeToCatch = Infinity;
  private regions: Record<Region, string | null> = { app: 'loading', locomotion: null, ball: null, arms: null };
  private paths: string[] = [];
  private pausedPaths: string[] = [];
  /** Forza orizzontale non dovuta all'assistenza sul pallone in presa, all'ultimo passo [N]. */
  private graspDisturbance: Vec3 = { x: 0, y: 0, z: 0 };
  private cycle: CycleInProgress | null = null;
  private lastCycle: CycleMetrics | null = null;
  /** Tick in cui la presa o forze esterne risultano attive fuori da contact/push (deve restare 0). */
  flightAssistViolations = 0;
  /** Rilasci forzati per superamento del limite di forza di presa. */
  gripForceLimitHits = 0;
  private suspendedTicks = 0;

  constructor(
    mj: MainModule,
    xml: string,
    readonly config: SimulationConfig = DEFAULT_CONFIG,
    actor?: Actor<typeof simMachine>,
  ) {
    this.engine = new PhysicsEngine(mj, xml);
    if (Math.abs(this.engine.timestep - config.dt) > 1e-12) {
      throw new Error(`Passo del modello ${this.engine.timestep} diverso da config.dt ${config.dt}`);
    }
    this.headReference = this.engine.headTop();
    this.headReferenceZ = this.headReference.z;
    this.ik = new BodyIK(this.engine);
    this.armSolver =
      config.ik.armSolver === 'generic'
        ? new BodyIKArmSolver(this.ik, { clearance: config.ik.clearance, preferredArm: config.ik.preferredArm })
        : null;
    this.gaze = config.ik.gaze ? new BodyIKGaze(this.ik) : null;
    this.controller = new JuggleController(
      config,
      feedforwardRatios(this.engine),
      this.headReference,
      this.armSolver ?? undefined,
      this.gaze ?? undefined,
    );
    this.head = this.engine.bodyId('testa');
    this.nominalTargetZ = this.controller.nominalTarget;
    this.palmSites = ['palmo_sx', 'palmo_dx'].map((n) => this.engine.siteId(n));
    this.shoulderL = this.engine.bodyId('omero_sx');
    this.shoulderR = this.engine.bodyId('omero_dx');
    this.torso = this.engine.bodyId('tronco');
    const m = this.engine.model;
    this.armJoints = (['sx', 'dx'] as const).map((side) => {
      const ids = [`spalla_abd_${side}`, `spalla_flex_${side}`, `spalla_rot_${side}`, `gomito_${side}`].map((n) =>
        this.engine.jointId(n),
      );
      return { q: ids.map((j) => m.jnt_qposadr[j]), v: ids.map((j) => m.jnt_dofadr[j]) };
    });
    this.telemetry = new Telemetry(config.telemetry.capacity, config.telemetry.cycleCapacity);
    this.actor = actor ?? createSimActor(config);
    this.resetPhysics();
    // Registro delle transizioni per regione (app, corsa, pallone, braccia), incluse Avvia/Pausa/Reset.
    this.actor.subscribe((snap) => this.logTransitions(snap.value, this.lastEvent));
    this.logTransitions(this.actor.getSnapshot().value, 'init');
    this.send({ type: 'LOADED' });
  }

  private lastEvent = 'init';
  private send(e: Parameters<Actor<typeof simMachine>['send']>[0]): void {
    this.lastEvent = e.type;
    this.actor.send(e);
  }

  private logTransitions(value: unknown, event: string): void {
    const next = regionStates(value);
    // In pausa le sottomacchine restano nella history profonda: si registra solo la regione `app`
    // e si conservano (per HUD e registro) gli ultimi stati di corsa, pallone e braccia.
    if (next.app === 'paused' || (this.regions.app === 'paused' && next.app === 'running')) {
      next.locomotion = this.regions.locomotion;
      next.ball = this.regions.ball;
      next.arms = this.regions.arms;
      if (next.app === 'paused') this.pausedPaths = this.paths;
    }
    this.paths = next.app === 'paused' ? this.pausedPaths : activePaths(value);
    const tick = this.engine.tick;
    const time = this.engine.time;
    for (const region of Object.keys(next) as Region[]) {
      if (next[region] !== this.regions[region]) {
        this.telemetry.recordTransition({ tick, time, region, from: this.regions[region], to: next[region], event });
      }
    }
    this.regions = next;
  }

  /** Quota target del rilancio corrente (cambia al primo contatto di ogni ciclo). */
  get targetZ(): number {
    return this.controller.zTarget;
  }

  /** Asse di palleggio (verticale davanti alla fronte). */
  get axis(): { x: number; y: number } {
    return this.controller.axis;
  }

  get state(): TopState {
    return topState(this.actor.getSnapshot().value);
  }

  get phase(): JugglePhase | null {
    return jugglePhase(this.actor.getSnapshot().value);
  }

  /** Verifica che il target più alto estraibile sia raggiungibile con la massima velocità di rilascio ammessa. */
  targetReachable(): boolean {
    const v = releaseSpeed(this.config.gravity, this.controller.sampler.max, this.config.juggle.releaseHeight);
    return v > 0 && v <= this.config.juggle.maxReleaseSpeed;
  }

  start(): void {
    if (this.state === 'ready' && !this.targetReachable()) {
      this.send({ type: 'FAULT', reason: 'targetUnreachable' });
      return;
    }
    this.send({ type: 'START' });
  }

  pause(): void {
    this.send({ type: 'PAUSE' });
  }

  /** Reset esplicito: riporta solver, controllore, macchina e telemetria allo stato iniziale. */
  reset(): void {
    this.send({ type: 'RESET' });
    this.resetPhysics();
  }

  private resetPhysics(): void {
    // Il pallone parte fermo sull'asse di palleggio.
    this.engine.reset(this.config.ball.initialHeight, this.controller.axis.x, this.controller.axis.y);
    // Braccia nella posa di riposo: nella posa zero del modello le mani compenetrerebbero le cosce.
    this.engine.setInitialPose(restArmJoints(this.config));
    this.controller.reset();
    this.ik.reset();
    if (this.armSolver) this.armSolver.gripLoad = { x: 0, y: 0, z: 0 };
    this.telemetry.clear();
    this.feet = 'none';
    this.timeToCatch = Infinity;
    this.graspDisturbance = { x: 0, y: 0, z: 0 };
    this.cycle = null;
    this.lastCycle = null;
    this.flightAssistViolations = 0;
    this.gripForceLimitHits = 0;
    this.suspendedTicks = 0;
  }

  /** Centro della sfera della testa (0,10 m lungo l'asse locale z del corpo `testa`). */
  private headCenter(): Vec3 {
    const p = this.engine.bodyPosition(this.head);
    const R = this.engine.bodyRotation(this.head);
    return { x: p.x + R[2] * 0.1, y: p.y + R[5] * 0.1, z: p.z + R[8] * 0.1 };
  }

  private armMeasure(i: number) {
    const a = this.armJoints[i];
    const q = this.engine.qpos();
    const v = this.engine.qvel();
    const [abd, flex, rot, elbow] = a.q.map((k) => q[k]);
    const [abdRate, flexRate, rotRate, elbowRate] = a.v.map((k) => v[k]);
    return { abd, flex, rot, elbow, abdRate, flexRate, rotRate, elbowRate };
  }

  /** Esegue un passo fisso se lo stato è `running`. Restituisce false se non avanza. */
  tick(): boolean {
    if (this.state !== 'running') return false;
    const t0 = now();
    const e = this.engine;
    const contacts = e.observeContacts(true);
    this.lastContacts.length = 0;
    this.lastContacts.push(...contacts.samples);
    const p = e.ballPosition();
    const v = e.ballVelocity();
    const head = e.headTop();
    const axis = this.controller.axis;
    const phaseBefore = this.phase ?? 'raising';
    const on = (f: string) => contacts.samples.some((c) => (c.bodyA === f && c.bodyB === 'world') || (c.bodyB === f && c.bodyA === 'world'));
    const fl = on(this.footBodies.sx);
    const fr = on(this.footBodies.dx);
    this.feet = fl && fr ? 'both' : fl ? 'sx' : fr ? 'dx' : 'none';
    this.timeToCatch = ballisticTimeTo(p.z, v.z, this.config.juggle.catchHeight, this.config.gravity);
    const gait = gaitAt(e.time, this.config.athlete);
    const armPhaseStart = () => this.actor.getSnapshot().context.armStartTick * this.config.dt;

    // Prima l'osservazione al controllore per la decisione di rilascio, poi la macchina.
    const pre = this.controller.compute({
      tick: e.tick,
      time: e.time,
      phase: phaseBefore,
      ballPosition: p,
      ballVelocity: v,
      contacts,
      shoulderLeft: e.bodyPosition(this.shoulderL),
      shoulderRight: e.bodyPosition(this.shoulderR),
      headTop: head,
      headCenter: this.headCenter(),
      armPhaseStart: armPhaseStart(),
      torsoRotation: e.bodyRotation(this.torso),
      graspDisturbance: this.graspDisturbance,
      armLeft: this.armMeasure(0),
      armRight: this.armMeasure(1),
    });
    this.send({
      type: 'TICK',
      obs: {
        tick: e.tick,
        time: e.time,
        ballZ: p.z,
        ballVz: v.z,
        handBall: contacts.handBall,
        grip: e.gripActive,
        ballFloor: contacts.ballFloor,
        releaseReady: pre.releaseReady,
        timeToCatch: this.timeToCatch,
        gait: { support: gait.support, stanceProgress: gait.stanceProgress },
      },
    });
    if (this.state !== 'running') {
      e.setGrip(false);
      e.setBallExternalForce({ x: 0, y: 0, z: 0 });
      this.finishTickTiming(t0);
      return false;
    }
    const phase = this.phase ?? 'raising';
    const out =
      phase === phaseBefore
        ? pre
        : this.controller.compute(
            {
              tick: e.tick,
              time: e.time,
              phase,
              ballPosition: p,
              ballVelocity: v,
              contacts,
              shoulderLeft: e.bodyPosition(this.shoulderL),
              shoulderRight: e.bodyPosition(this.shoulderR),
              headTop: head,
              headCenter: this.headCenter(),
              armPhaseStart: armPhaseStart(),
              torsoRotation: e.bodyRotation(this.torso),
              graspDisturbance: this.graspDisturbance,
              armLeft: this.armMeasure(0),
              armRight: this.armMeasure(1),
            },
            true,
          );
    e.applyActuation(out.command);
    // La presa si attiva solo su contatto reale rilevato dal solver e resta solo in contact/push.
    e.setGrip(out.grip && (e.gripActive || contacts.handBall));
    // Assistenza orizzontale solo con presa attiva in contact/push; altrimenti forza esterna nulla.
    const assist = e.gripActive && (phase === 'contact' || phase === 'push') ? out.horizontalAssist : { x: 0, y: 0, z: 0 };
    e.setBallExternalForce(assist);
    const assistMag = Math.hypot(assist.x, assist.y);
    if (this.cycle && !this.cycle.inFlight) this.cycle.assistImpulse += assistMag * this.config.dt;
    const external = e.ballExternalForce();
    if ((e.gripActive || external.x || external.y || external.z) && !(phase === 'contact' || phase === 'push')) {
      this.flightAssistViolations++;
    }
    // Dopo il rilascio il contatto mani-pallone torna attivo appena le superfici sono separate
    // (o al più dopo 20 ms), così la compenetrazione residua non aggiunge spinta.
    if (!e.gripActive && e.handContactSuspended) {
      this.suspendedTicks++;
      if (e.handBallClearance() > 0.005 || this.suspendedTicks > 10) {
        e.restoreHandContact();
        this.suspendedTicks = 0;
      }
    }
    const gripThisTick = e.gripActive;
    const preBad = e.findNonFinite();
    const warnBefore = e.instabilityWarnings().count;
    if (!preBad) e.step();

    // Limite di forza della presa, misurato dall'accelerazione calcolata dal solver.
    const fBall = e.ballNonGravityForce();
    const fMag = Math.hypot(fBall.x, fBall.y, fBall.z);
    // Disturbo orizzontale del vincolo di presa (forza non gravitazionale meno l'assistenza applicata).
    this.graspDisturbance = gripThisTick ? { x: fBall.x - assist.x, y: fBall.y - assist.y, z: 0 } : { x: 0, y: 0, z: 0 };
    // Carico delle mani per il feedforward dell'IK: forza del vincolo di presa e dei contatti sul pallone.
    if (this.armSolver) {
      this.armSolver.gripLoad =
        gripThisTick || contacts.handBall ? { x: fBall.x - assist.x, y: fBall.y - assist.y, z: fBall.z } : { x: 0, y: 0, z: 0 };
    }
    if (gripThisTick && fMag > this.config.juggle.gripForceLimit) {
      e.setGrip(false);
      e.setBallExternalForce({ x: 0, y: 0, z: 0 });
      this.gripForceLimitHits++;
      if (typeof process !== 'undefined' && process.env?.DEBUG_GRIP) console.log('gripLimit', e.tick, phase, fMag.toFixed(0));
    }
    this.trackCycle(phase, contacts.handBall, gripThisTick, fMag, p, v, axis);
    this.telemetry.countStates(this.paths);

    const warn = e.instabilityWarnings();
    const bad =
      preBad ??
      e.findNonFinite() ??
      (warn.count > warnBefore ? `avviso MuJoCo "${warn.text}" (stato azzerato dal solver)` : null);
    if (bad) {
      e.setGrip(false);
      e.setBallExternalForce({ x: 0, y: 0, z: 0 });
      this.send({ type: 'DIVERGED', message: `Valore non finito nel solver: ${bad} (tick ${e.tick})` });
    }
    const c = this.cycle;
    const contactDuration =
      c && c.firstContactTick >= 0 && !c.inFlight ? (c.lastContactTick - c.firstContactTick + 1) * this.config.dt : 0;
    this.telemetry.record({
      tick: e.tick,
      time: e.time,
      ballZ: p.z,
      ballVz: v.z,
      horizontalError: Math.hypot(p.x - axis.x, p.y - axis.y),
      handBallContacts: contacts.handBallCount,
      contactDuration,
      phase,
      state: this.state,
      locomotion: this.regions.locomotion,
      ball: this.regions.ball,
      feet: this.feet,
      targetZ: this.targetZ,
      grip: gripThisTick,
      assistForce: assistMag,
      handForce: gripThisTick || contacts.handBall ? fMag : 0,
    });
    this.finishTickTiming(t0);
    return this.state === 'running';
  }

  private finishTickTiming(t0: number): void {
    this.telemetry.tickDurationsMs.push(now() - t0);
  }

  private trackCycle(
    phase: JugglePhase,
    handBall: boolean,
    grip: boolean,
    handForce: number,
    p: Vec3,
    v: Vec3,
    axis: { x: number; y: number },
  ): void {
    const tick = this.engine.tick;
    if (handBall && (!this.cycle || this.cycle.inFlight)) {
      // Nuovo contatto: chiude il volo precedente (con apice) e apre un nuovo ciclo.
      if (this.cycle?.inFlight) this.closeCycle(tick);
      this.cycle = {
        firstContactTick: tick,
        lastContactTick: tick,
        gripTicks: 0,
        peakHandForce: 0,
        assistImpulse: 0,
        releaseSpeed: 0,
        releaseHeight: 0,
        apex: -Infinity,
        maxHorizontal: 0,
        flightAssistTicks: 0,
        inFlight: false,
        target: this.controller.zTarget,
        restReached: false,
        minPalmZ: Infinity,
        readyAt: NaN,
      };
    }
    const c = this.cycle;
    if (!c) return;
    if (!c.inFlight) {
      if (handBall || grip) {
        c.lastContactTick = tick;
        c.peakHandForce = Math.max(c.peakHandForce, handForce);
      }
      if (grip) c.gripTicks++;
      if (isFreePhase(phase)) {
        c.inFlight = true;
        c.releaseSpeed = v.z;
        c.releaseHeight = p.z;
      }
    } else {
      c.apex = Math.max(c.apex, p.z);
      c.maxHorizontal = Math.max(c.maxHorizontal, Math.hypot(p.x - axis.x, p.y - axis.y));
      if (grip) c.flightAssistTicks++;
      if (phase === 'rest') c.restReached = true;
      if (phase === 'anticipate' && Number.isNaN(c.readyAt)) c.readyAt = this.engine.time;
      for (const s of this.palmSites) c.minPalmZ = Math.min(c.minPalmZ, this.engine.sitePosition(s).z);
    }
  }

  private closeCycle(endTick: number): void {
    const c = this.cycle;
    if (!c || !Number.isFinite(c.apex)) return;
    const dt = this.config.dt;
    this.lastCycle = this.telemetry.closeCycle({
      target: c.target,
      apex: c.apex,
      apexError: c.apex - c.target,
      contactDuration: (c.lastContactTick - c.firstContactTick + 1) * dt,
      gripDuration: c.gripTicks * dt,
      assistImpulse: c.assistImpulse,
      peakHandForce: c.peakHandForce,
      horizontalError: c.maxHorizontal,
      assisted: c.gripTicks > 0,
      releaseSpeed: c.releaseSpeed,
      releaseHeight: c.releaseHeight,
      flightAssistTicks: c.flightAssistTicks,
      restReached: c.restReached,
      minPalmZ: c.minPalmZ,
      // Il contatto successivo avviene in questo tick: anticipo della posa di ricezione.
      readyLead: Number.isNaN(c.readyAt) ? 0 : this.engine.time - c.readyAt,
      startTick: c.firstContactTick,
      endTick,
    });
  }

  status(): SimulationStatus {
    const snap = this.actor.getSnapshot();
    const c = this.cycle;
    // In pausa si mostrano le fasi conservate dalla history (riprese con «Riprendi»).
    const value = this.state === 'paused' ? pathsToValue(this.pausedPaths) : snap.value;
    const self = this.lastContacts.filter(isSelfContact);
    return {
      state: this.state,
      phase: jugglePhase(value),
      ballPhase: ballPhase(value),
      locomotion: locomotionPhase(value),
      activePaths: activePaths(snap.value),
      historyPaths: this.state === 'paused' ? [...this.pausedPaths] : [],
      recentTransitions: this.telemetry.transitions.toArray().slice(-10),
      feet: this.feet,
      timeToCatch: this.timeToCatch,
      nominalTargetZ: this.nominalTargetZ,
      tick: this.engine.tick,
      time: this.engine.time,
      ballZ: this.engine.ballPosition().z,
      targetZ: this.targetZ,
      headReferenceZ: this.headReferenceZ,
      headZ: this.engine.headTop().z,
      lastCycle: this.lastCycle,
      currentContactMs: c && !c.inFlight ? (c.lastContactTick - c.firstContactTick + 1) * this.config.dt * 1000 : 0,
      gripActive: this.engine.gripActive,
      cycles: this.telemetry.cycles.size,
      fault: snap.context.fault,
      error: snap.context.errorMessage,
      gaze: this.controller.gazeFeasible === null ? 'off' : this.controller.gazeFeasible ? 'ok' : 'limit',
      selfContacts: self.length,
      selfPenetration: self.reduce((w, c) => Math.max(w, -(c.distance ?? 0)), 0),
    };
  }

  snapshot(): SimulationSnapshot {
    return this.engine.snapshot();
  }

  dispose(): void {
    this.actor.stop();
    this.ik.dispose();
    this.engine.dispose();
  }
}

/** Crea e avvia l'attore XState (stato iniziale `loading`), con guard espressi in tick e metri. */
export function createSimActor(config: SimulationConfig): Actor<typeof simMachine> {
  const j = config.juggle;
  const actor = createActor(simMachine, {
    input: {
      timeoutTicks: Math.round(j.contactTimeout / config.dt),
      missHeight: j.catchHeight - j.cushionDepth - 0.35,
      lowerTicks: Math.round(j.lowerDuration / config.dt),
      raiseTicks: Math.round(j.raiseDuration / config.dt),
      raiseLead: j.raiseDuration + j.prepMargin,
    },
  });
  actor.start();
  return actor;
}

/** Angoli di riposo delle braccia (sinistro da configurazione, destro speculare) per nome del giunto. */
export function restArmJoints(config: SimulationConfig): Record<string, number> {
  const r = config.athlete.restArm;
  const out: Record<string, number> = {};
  for (const side of ['sx', 'dx']) {
    out[`spalla_abd_${side}`] = r.abd;
    out[`spalla_flex_${side}`] = r.flex;
    out[`spalla_rot_${side}`] = r.rot;
    out[`gomito_${side}`] = r.elbow;
    out[`polso_flex_${side}`] = r.wristFlex;
    out[`polso_dev_${side}`] = r.wristDev;
  }
  return out;
}

/** Ricostruisce un valore di stato annidato dai percorsi delle foglie. */
function pathsToValue(paths: string[]): unknown {
  const root: Record<string, unknown> = {};
  for (const p of paths) {
    const parts = p.split('.');
    let node = root;
    parts.slice(0, -2).forEach((k) => (node = (node[k] ??= {}) as Record<string, unknown>));
    if (parts.length >= 2) node[parts[parts.length - 2]] = parts[parts.length - 1];
  }
  return root;
}

/**
 * Tempo balistico (solo gravità) perché il centro del pallone scenda alla quota `zc`;
 * Infinity se non la raggiunge (es. già sotto e in discesa), 0 se è già lì.
 */
export function ballisticTimeTo(z: number, vz: number, zc: number, g: number): number {
  const disc = vz * vz + 2 * g * (z - zc);
  if (disc < 0) return Infinity;
  const t = (vz + Math.sqrt(disc)) / g;
  return t >= 0 ? t : Infinity;
}

/** kv/kp per attuatore, letti dal modello compilato (gainprm[0], biasprm[2]). */
export function feedforwardRatios(engine: PhysicsEngine): FeedforwardRatios {
  const m = engine.model;
  const gain = m.actuator_gainprm as Float64Array;
  const bias = m.actuator_biasprm as Float64Array;
  const stride = gain.length / m.nu;
  const out: FeedforwardRatios = {};
  engine.actuatorNames().forEach((name, i) => {
    const kp = gain[i * stride];
    const kv = -bias[i * stride + 2];
    out[name] = kp > 0 ? kv / kp : 0;
  });
  return out;
}
