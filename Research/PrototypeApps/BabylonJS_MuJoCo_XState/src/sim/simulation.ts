import type { MainModule } from '@mujoco/mujoco';
import { createActor, type Actor } from 'xstate';
import { JuggleController, type ControllerInput, type FeedforwardRatios } from '../controller/controller';
import { gaitAt, type GaitMotion } from '../controller/gait';
import { planIntercept, type InterceptPlan, type InterceptStatus } from '../controller/intercept';
import {
  applyPolicy,
  BodyMotionController,
  bodyId,
  worldToLocal,
  type MotionIntent,
  type MotionOutput,
  type MotionPolicy,
  type PlanarPose,
  type PlanarVector,
} from '../locomotion/planarMotion';
import { MujocoPlanarRoot } from '../locomotion/mujocoRoot';
import type { MotionPosture } from '../model/config';
import { DEFAULT_CONFIG, releaseSpeed, type SimulationConfig } from '../model/config';
import { PhysicsEngine, type ContactSample, type SimulationSnapshot, type Vec3 } from '../physics/engine';
import {
  activePaths,
  ballPhase,
  isFreePhase,
  jugglePhase,
  locomotionPhase,
  recoveryPhase,
  regionStates,
  simMachine,
  topState,
  type BallPhase,
  type JugglePhase,
  type LocomotionPhase,
  type LossReason,
  type RecoveryPhase,
  type Region,
  type TopState,
} from '../machine/simMachine';
import { BodyIK } from '../ik/bodyIK';
import { BodyIKArmSolver, BodyIKGaze } from '../ik/bodyIntents';
import { Telemetry, type BallEvent, type CycleInProgress, type CycleMetrics, type TransitionRecord } from '../telemetry/telemetry';

export const STABILIZATION_MODE =
  'Bacino assistito: traslazioni X/Y, quota Z e yaw attuati (root_x/y/z/yaw); beccheggio e rollio del bacino bloccati';

/** Identità dell'atleta nel modulo di moto (un controllore per corpo, nessun singleton). */
export const ATHLETE_ID = bodyId('atleta');

/** Modalità di locomozione: inseguimento automatico del pallone o comandi manuali dall'interfaccia. */
export type LocomotionMode = 'auto' | 'manual';

/** Postura (politica di moto) associata alla fase delle braccia/mani. */
export function postureFor(phase: JugglePhase): MotionPosture {
  // Braccia che scendono o a riposo (anche a palla persa, in attesa della nuova): corsa libera.
  if (phase === 'lowering' || phase === 'rest' || phase === 'recover') return 'run';
  if (phase === 'raising' || phase === 'anticipate') return 'receive';
  return 'hold'; // contatto, spinta, rilascio: pallone nelle mani
}

export interface BodyStatus {
  x: number;
  y: number;
  /** Yaw misurato [rad]. */
  yaw: number;
  /** Velocità di riferimento [m/s] e di rotazione [rad/s]. */
  speed: number;
  yawRate: number;
  posture: MotionPosture;
  mode: LocomotionMode;
}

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
  /** Corpo nel piano: posa misurata e moto di riferimento. */
  body: BodyStatus;
  /** Punto ideale di ricezione corrente (mondo). */
  idealPoint: PlanarVector;
  intercept: InterceptStatus | null;
  catchPoint: PlanarVector | null;
  bodyTarget: PlanarVector | null;
  /** Fase del recupero della palla persa (null se in gioco), identità e conteggi del ciclo di vita. */
  recovery: RecoveryPhase | null;
  ballGeneration: number;
  losses: number;
  respawns: number;
  /** Palloni persi ancora in moto libero nel mondo (deposito dei palloni a terra). */
  groundBalls: number;
  /** Deriva orizzontale dell'ultimo rilancio [m/s]. */
  lastDrift: PlanarVector | null;
  /** Rilanci ancora da eseguire con deriva imposta (scenario «palla irraggiungibile»). */
  forcedThrowsPending: number;
}

const isBallBody = (name: string) => name === 'pallone' || name.startsWith('pallone_a_terra_');

/** Il contatto è tra due segmenti del corpo (non pavimento, non pallone attivo né palloni a terra). */
export function isSelfContact(c: ContactSample): boolean {
  return c.bodyA !== 'world' && c.bodyB !== 'world' && !isBallBody(c.bodyA) && !isBallBody(c.bodyB);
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
  /** Tick con presa o forza esterna sul pallone mentre la palla è persa (deve restare 0). */
  lostBallForceViolations = 0;
  private suspendedTicks = 0;
  /** Adattatore MuJoCo del root planare (posa misurata, comandi degli attuatori del root). */
  readonly root: MujocoPlanarRoot;
  /** Moto dell'atleta (modulo generico): integra il riferimento una volta per tick. */
  readonly motion: BodyMotionController;
  /** Offset ideale di ricezione nel riferimento del corpo (bacino → verticale davanti alla fronte). */
  readonly idealOffset: PlanarVector;
  private mode: LocomotionMode = 'auto';
  private manualIntent: MotionIntent = { kind: 'stop', heading: { mode: 'hold' } };
  private interceptPlan: InterceptPlan | null = null;
  private posture: MotionPosture = 'receive';
  /** Generazione (identità) della palla attiva: cresce a ogni nuova palla. */
  private generation = 1;
  private lastDrift: PlanarVector | null = null;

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
    this.root = new MujocoPlanarRoot(this.engine);
    // Offset ideale nel riferimento del corpo: verticale della testa eretta più `contactForward` in avanti.
    const pose0 = this.root.measuredPose();
    this.idealOffset = worldToLocal(
      { x: this.headReference.x - pose0.x, y: this.headReference.y - pose0.y },
      pose0.yaw,
    );
    this.idealOffset.x += config.juggle.contactForward;
    this.motion = new BodyMotionController(ATHLETE_ID, pose0, { positionLeash: config.locomotion.positionLeash });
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
      this.idealOffset,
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

  /** Asse di palleggio: verticale del punto ideale di ricezione corrente (segue posa e yaw del corpo). */
  get axis(): { x: number; y: number } {
    return this.controller.axis;
  }

  get locomotionMode(): LocomotionMode {
    return this.mode;
  }

  /** Modalità di locomozione: `auto` insegue il pallone, `manual` esegue l'intenzione impostata. */
  setLocomotionMode(mode: LocomotionMode): void {
    this.mode = mode;
    if (mode === 'manual') this.manualIntent = { kind: 'stop', heading: { mode: 'hold' } };
  }

  /** Intenzione di moto manuale (direzione continua, riferimento locale/mondo, orientamento). */
  setManualIntent(intent: MotionIntent): void {
    this.manualIntent = intent;
  }

  /** Scenario verificabile: i prossimi `n` rilanci ricevono una deriva che rende la palla irraggiungibile. */
  forceUnreachable(n = 1): void {
    this.controller.forceUnreachable(n);
  }

  /** Ultimo piano d'inseguimento (null fuori dal volo libero o in modalità manuale). */
  get intercept(): InterceptPlan | null {
    return this.interceptPlan;
  }

  get ballGeneration(): number {
    return this.generation;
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
    // Il pallone parte fermo sopra il punto ideale di ricezione della posa iniziale.
    this.engine.reset(this.config.ball.initialHeight, this.idealOffset.x, this.idealOffset.y);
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
    this.regionsGroundedLogged = 0;
    this.flightAssistViolations = 0;
    this.gripForceLimitHits = 0;
    this.lostBallForceViolations = 0;
    this.suspendedTicks = 0;
    for (const k of Object.keys(this.lossCounts) as LossReason[]) this.lossCounts[k] = 0;
    this.motion.reset(this.root.measuredPose());
    this.interceptPlan = null;
    this.posture = 'receive';
    this.generation = 1;
    this.lastDrift = null;
    // Il reset esplicito riporta anche la modalità automatica (comportamento predefinito deterministico).
    this.mode = 'auto';
    this.manualIntent = { kind: 'stop', heading: { mode: 'hold' } };
  }

  /** Moto di riferimento del bacino nel suo riferimento, per il posizionamento dei piedi. */
  private gaitMotion(): GaitMotion {
    const o = this.motion.output;
    if (!o) return { vx: 0, vy: 0, wz: 0 };
    const v = worldToLocal({ x: o.twist.vx, y: o.twist.vy }, o.pose.yaw);
    return { vx: v.x, vy: v.y, wz: o.twist.wz };
  }

  private recordBallEvent(event: BallEvent['event'], reason?: string): void {
    this.telemetry.ballEvents.push({
      tick: this.engine.tick,
      time: this.engine.time,
      generation: this.generation,
      event,
      reason,
      position: this.engine.ballPosition(),
    });
  }

  /** Palla persa: presa e forze disattivate, piano di presa e ciclo in corso abbandonati. */
  private onBallLost(): void {
    const e = this.engine;
    e.setGrip(false);
    e.setBallExternalForce({ x: 0, y: 0, z: 0 });
    // Da qui il pallone è libero: rimbalzi e urti con i parametri di un pallone da pallavolo.
    e.setBallLoose(true);
    this.controller.abandonBall();
    if (this.armSolver) this.armSolver.gripLoad = { x: 0, y: 0, z: 0 };
    this.graspDisturbance = { x: 0, y: 0, z: 0 };
    const c = this.cycle;
    if (c) {
      if (c.inFlight) this.closeCycle(e.tick, true);
      this.cycle = null;
    }
    const reason = this.actor.getSnapshot().context.lossReason ?? 'missed';
    this.lossCounts[reason]++;
    this.recordBallEvent('lost', reason);
  }

  /** Palle perse per motivo dall'ultimo reset. */
  readonly lossCounts: Record<LossReason, number> = { missed: 0, floor: 0, contactTimeout: 0 };

  /**
   * Confine di respawn: la palla persa resta nel mondo e continua il suo moto (stato fisico passato a
   * un corpo del deposito dei palloni a terra); il corpo `pallone` diventa la nuova palla, nuova
   * generazione, ferma sopra il punto ideale corrente, a una quota da cui la caduta fino alla quota
   * di presa dura `respawnFallTime`. Atleta, tempo globale e storico non cambiano.
   */
  private respawnBall(): void {
    const j = this.config.juggle;
    const t = this.config.ball.respawnFallTime;
    const z = j.catchHeight + 0.5 * this.config.gravity * t * t;
    const retiredAs = this.engine.retireBall(this.generation);
    this.recordBallEvent('retired', retiredAs ?? undefined);
    this.engine.respawnBall({ x: this.controller.axis.x, y: this.controller.axis.y, z });
    this.controller.abandonBall();
    this.cycle = null;
    this.suspendedTicks = 0;
    this.generation++;
    this.recordBallEvent('respawned');
    this.send({ type: 'BALL_RESPAWNED', generation: this.generation });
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
    const cfg = this.config;
    const contacts = e.observeContacts(true);
    this.lastContacts.length = 0;
    this.lastContacts.push(...contacts.samples);
    let p = e.ballPosition();
    let v = e.ballVelocity();
    const head = e.headTop();
    const pose = this.root.measuredPose();
    const phaseBefore = this.phase ?? 'raising';
    const on = (f: string) => contacts.samples.some((c) => (c.bodyA === f && c.bodyB === 'world') || (c.bodyB === f && c.bodyA === 'world'));
    const fl = on(this.footBodies.sx);
    const fr = on(this.footBodies.dx);
    this.feet = fl && fr ? 'both' : fl ? 'sx' : fr ? 'dx' : 'none';
    this.timeToCatch = ballisticTimeTo(p.z, v.z, cfg.juggle.catchHeight, cfg.gravity);
    const gait = gaitAt(e.time, cfg.athlete);
    // Moto del bacino per il passo: riferimento del tick precedente (integrato una volta per tick).
    const gaitMotion = this.gaitMotion();
    const input = (phase: JugglePhase): ControllerInput => ({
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
      armPhaseStart: this.actor.getSnapshot().context.armStartTick * cfg.dt,
      torsoRotation: e.bodyRotation(this.torso),
      graspDisturbance: this.graspDisturbance,
      armLeft: this.armMeasure(0),
      armRight: this.armMeasure(1),
      bodyPose: pose,
      gaitMotion,
    });

    if (this.armSolver) this.armSolver.bodyYaw = pose.yaw;
    // Prima l'osservazione al controllore per la decisione di rilascio, poi la macchina.
    const pre = this.controller.compute(input(phaseBefore));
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
        // Piano d'inseguimento del tick precedente (1 passo di ritardo): con pallone destinato a essere
        // irraggiungibile le braccia non risalgono e restano nell'oscillazione della corsa.
        catchUnreachable: this.interceptPlan?.status === 'unreachable',
        gait: { support: gait.support, stanceProgress: gait.stanceProgress },
      },
    });
    if (this.state !== 'running') {
      e.setGrip(false);
      e.setBallExternalForce({ x: 0, y: 0, z: 0 });
      this.finishTickTiming(t0);
      return false;
    }
    // Ciclo di vita della palla: perdita (presa e forze off) e, a terra dopo l'attesa, nuova palla.
    if (this.phase === 'recover' && phaseBefore !== 'recover') this.onBallLost();
    const recovery = recoveryPhase(this.actor.getSnapshot().value);
    if (recovery === 'grounded' && this.regionsGroundedLogged !== this.generation) {
      this.regionsGroundedLogged = this.generation;
      this.recordBallEvent('grounded');
    }
    if (recovery === 'respawn') {
      this.respawnBall();
      p = e.ballPosition();
      v = e.ballVelocity();
      this.timeToCatch = ballisticTimeTo(p.z, v.z, cfg.juggle.catchHeight, cfg.gravity);
    }
    const phase = this.phase ?? 'raising';
    const axis = { ...this.controller.axis };
    const out = phase === phaseBefore ? pre : this.controller.compute(input(phase), true);

    // --- Locomozione: politica dalla postura, intenzione (inseguimento o manuale), un passo per tick.
    this.posture = postureFor(phase);
    const base = cfg.locomotion.policies[this.posture];
    const free = isFreePhase(phase) && !contacts.handBall;
    this.interceptPlan =
      this.mode === 'auto' && free
        ? planIntercept({
            ballPosition: p,
            ballVelocity: v,
            catchHeight: cfg.juggle.catchHeight,
            gravity: cfg.gravity,
            pose: this.motion.reference,
            idealOffset: this.idealOffset,
            limits: base.limits,
            arriveRadius: cfg.locomotion.arriveRadius,
          })
        : null;
    const policy: MotionPolicy = this.mode === 'manual' ? { ...base, limits: cfg.locomotion.manual } : base;
    const intent: MotionIntent =
      this.mode === 'manual' ? this.manualIntent : (this.interceptPlan?.intent ?? { kind: 'stop', heading: { mode: 'hold' } });
    const motion: MotionOutput = this.motion.update(e.tick, pose, applyPolicy(intent, policy), policy.limits, cfg.dt);
    Object.assign(out.command.jointTargets, this.root.commands(motion));

    e.applyActuation(out.command);
    // La presa si attiva solo su contatto reale rilevato dal solver e resta solo in contact/push.
    e.setGrip(out.grip && (e.gripActive || contacts.handBall));
    // Assistenza orizzontale solo con presa attiva in contact/push; altrimenti forza esterna nulla.
    const assist = e.gripActive && (phase === 'contact' || phase === 'push') ? out.horizontalAssist : { x: 0, y: 0, z: 0 };
    e.setBallExternalForce(assist);
    const assistMag = Math.hypot(assist.x, assist.y);
    if (this.cycle && !this.cycle.inFlight) this.cycle.assistImpulse += assistMag * cfg.dt;
    const external = e.ballExternalForce();
    if ((e.gripActive || external.x || external.y || external.z) && !(phase === 'contact' || phase === 'push')) {
      this.flightAssistViolations++;
      if (phase === 'recover') this.lostBallForceViolations++;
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
    // Palloni persi già passati al deposito: moto libero con la sola resistenza dell'aria.
    e.applyGroundBallDrag(cfg.ball.airDensity, cfg.ball.dragCoefficient, cfg.ball.radius);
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
    if (gripThisTick && fMag > cfg.juggle.gripForceLimit) {
      e.setGrip(false);
      e.setBallExternalForce({ x: 0, y: 0, z: 0 });
      this.gripForceLimitHits++;
      if (typeof process !== 'undefined' && process.env?.DEBUG_GRIP) console.log('gripLimit', e.tick, phase, fMag.toFixed(0));
    }
    this.trackCycle(phase, contacts.handBall, gripThisTick, fMag, p, v, axis, pose);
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
      c && c.firstContactTick >= 0 && !c.inFlight ? (c.lastContactTick - c.firstContactTick + 1) * cfg.dt : 0;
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
      bodyX: pose.x,
      bodyY: pose.y,
      bodyYaw: pose.yaw,
      bodySpeed: Math.hypot(motion.twist.vx, motion.twist.vy),
      posture: this.posture,
      intercept: this.interceptPlan?.status ?? null,
      ballGeneration: this.generation,
    });
    this.finishTickTiming(t0);
    return this.state === 'running';
  }

  /** Generazione per cui è già stato registrato l'arrivo a terra (un evento per palla persa). */
  private regionsGroundedLogged = 0;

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
    pose: PlanarPose,
  ): void {
    const tick = this.engine.tick;
    if (phase === 'recover') return; // palla persa: ciclo già chiuso, nessuna metrica fino alla nuova palla
    if (handBall && (!this.cycle || this.cycle.inFlight)) {
      // Nuovo contatto: chiude il volo precedente (con apice e precisione dell'inseguimento) e apre un nuovo ciclo.
      if (this.cycle?.inFlight) this.closeCycle(tick, false, Math.hypot(p.x - axis.x, p.y - axis.y), pose);
      this.cycle = {
        firstContactTick: tick,
        lastContactTick: tick,
        gripTicks: 0,
        peakHandForce: 0,
        assistImpulse: 0,
        releaseSpeed: 0,
        releaseHeight: 0,
        apex: -Infinity,
        flightAssistTicks: 0,
        inFlight: false,
        target: this.controller.zTarget,
        restReached: false,
        minPalmZ: Infinity,
        readyAt: NaN,
        drift: { x: 0, y: 0 },
        forcedDrift: false,
        recenter: { x: 0, y: 0 },
        releaseVelocityXY: { x: 0, y: 0 },
        bodyAtRelease: { x: pose.x, y: pose.y },
        generation: this.generation,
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
      const plan = this.controller.currentPlan;
      if (plan) {
        c.drift = { ...plan.drift };
        c.forcedDrift = plan.forced;
        c.recenter = { x: plan.vxr - plan.drift.x, y: plan.vyr - plan.drift.y };
      }
      if (isFreePhase(phase)) {
        c.inFlight = true;
        c.releaseSpeed = v.z;
        c.releaseHeight = p.z;
        c.releaseVelocityXY = { x: v.x, y: v.y };
        c.bodyAtRelease = { x: pose.x, y: pose.y };
        this.lastDrift = { ...c.drift };
      }
    } else {
      c.apex = Math.max(c.apex, p.z);
      if (grip) c.flightAssistTicks++;
      if (phase === 'rest') c.restReached = true;
      if (phase === 'anticipate' && Number.isNaN(c.readyAt)) c.readyAt = this.engine.time;
      for (const s of this.palmSites) c.minPalmZ = Math.min(c.minPalmZ, this.engine.sitePosition(s).z);
    }
  }

  private closeCycle(endTick: number, lost: boolean, horizontalError?: number, pose?: PlanarPose): void {
    const c = this.cycle;
    if (!c || !Number.isFinite(c.apex)) return;
    const dt = this.config.dt;
    const e = this.engine;
    const body = pose ?? this.root.measuredPose();
    const ball = e.ballPosition();
    const axis = this.controller.axis;
    this.lastCycle = this.telemetry.closeCycle({
      target: c.target,
      apex: c.apex,
      apexError: c.apex - c.target,
      contactDuration: (c.lastContactTick - c.firstContactTick + 1) * dt,
      gripDuration: c.gripTicks * dt,
      assistImpulse: c.assistImpulse,
      peakHandForce: c.peakHandForce,
      horizontalError: horizontalError ?? Math.hypot(ball.x - axis.x, ball.y - axis.y),
      assisted: c.gripTicks > 0,
      releaseSpeed: c.releaseSpeed,
      releaseHeight: c.releaseHeight,
      flightAssistTicks: c.flightAssistTicks,
      restReached: c.restReached,
      minPalmZ: c.minPalmZ,
      // Il contatto successivo avviene in questo tick: anticipo della posa di ricezione.
      readyLead: Number.isNaN(c.readyAt) ? 0 : this.engine.time - c.readyAt,
      drift: c.drift,
      forcedDrift: c.forcedDrift,
      releaseVelocityXY: c.releaseVelocityXY,
      effectiveDrift: { x: c.releaseVelocityXY.x - c.recenter.x, y: c.releaseVelocityXY.y - c.recenter.y },
      bodyTravel: Math.hypot(body.x - c.bodyAtRelease.x, body.y - c.bodyAtRelease.y),
      lost,
      generation: c.generation,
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
      recentTransitions: this.telemetry.transitions.lastN(10),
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
      body: {
        ...this.root.measuredPose(),
        speed: Math.hypot(this.motion.velocity.vx, this.motion.velocity.vy),
        yawRate: this.motion.velocity.wz,
        posture: this.posture,
        mode: this.mode,
      },
      idealPoint: { ...this.controller.axis },
      intercept: this.interceptPlan?.status ?? null,
      catchPoint: this.interceptPlan?.catchPoint ?? null,
      bodyTarget: this.interceptPlan?.bodyTarget ?? null,
      recovery: recoveryPhase(value),
      ballGeneration: this.generation,
      losses: snap.context.losses,
      respawns: snap.context.respawns,
      groundBalls: this.engine.groundBalls().length,
      lastDrift: this.lastDrift,
      forcedThrowsPending: this.controller.pendingForcedThrows,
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
      groundTicks: Math.round(config.ball.groundDwell / config.dt),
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
