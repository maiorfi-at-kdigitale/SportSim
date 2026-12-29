import type { Actor } from 'xstate';
import {
  JuggleController,
  type ArmIntentSolver,
  type ControllerInput,
  type FeedforwardRatios,
  type GazeSolver,
} from '../controller/controller';
import { AthleteLocomotion, type LocomotionFrame } from '../controller/locomotionState';
import type { FootSide, Foothold } from '../controller/stepping';
import type { InterceptPlan } from '../controller/intercept';
import { BodyIK } from '../ik/bodyIK';
import { BodyIKArmSolver, BodyIKGaze } from '../ik/bodyIntents';
import { ATHLETE_ROOT, MujocoPlanarRoot, type PlanarRootNames } from '../locomotion/mujocoRoot';
import {
  BodyMotionController,
  bodyId,
  type MotionIntent,
  type PlanarPose,
  type PlanarVector,
} from '../locomotion/planarMotion';
import type { MotionPosture, SimulationConfig } from '../model/config';
import { derivePalleggio } from '../fundamentals/palleggio';
import { athletePrefix } from '../model/team';
import type { Handedness } from '../controller/spike';
import type { ContactObservation, PhysicsEngine, Vec3 } from '../physics/engine';
import {
  activePaths,
  jugglePhase,
  recoveryPhase,
  regionStates,
  topState,
  type JugglePhase,
  type RecoveryPhase,
  type Region,
  type simMachine,
} from '../machine/simMachine';
import type { Technique } from './technique';
import type { Telemetry } from '../telemetry/telemetry';

/** Modalità di locomozione: inseguimento automatico del pallone o comandi manuali dall'interfaccia. */
export type LocomotionMode = 'auto' | 'manual';

/** Nomi del root planare dell'atleta con prefisso `prefix`. */
export function rootNames(prefix: string): PlanarRootNames {
  const out = { ...ATHLETE_ROOT };
  for (const k of Object.keys(out) as (keyof PlanarRootNames)[]) out[k] = prefix + out[k];
  return out;
}

/** kv/kp per attuatore dell'atleta `prefix`, con i nomi SENZA prefisso (quelli usati dal controllore). */
export function athleteFeedforward(engine: PhysicsEngine, prefix: string): FeedforwardRatios {
  const m = engine.model;
  const gain = m.actuator_gainprm as Float64Array;
  const bias = m.actuator_biasprm as Float64Array;
  const stride = gain.length / m.nu;
  const out: FeedforwardRatios = {};
  engine.actuatorNames().forEach((name, i) => {
    if (prefix ? !name.startsWith(prefix) : /^u\d+_/.test(name)) return;
    const kp = gain[i * stride];
    const kv = -bias[i * stride + 2];
    out[name.slice(prefix.length)] = kp > 0 ? kv / kp : 0;
  });
  return out;
}

/**
 * Un uomo della squadra: identità stabile, attore XState, controllore, cinematica inversa e moto
 * planare PROPRI (nessuno stato condiviso con gli altri uomini, salvo il solver e il pallone).
 *
 * Gli oggetti legati al modello compilato (root, IK, risolutori di braccia e sguardo, indici dei
 * corpi) si ricostruiscono con `bind` quando cambia il numero di uomini; controllore, attore,
 * moto di riferimento e intenzioni restano gli stessi (identità e stato logico conservati).
 */
export class Player {
  readonly prefix: string;
  readonly controller: JuggleController;
  readonly motion: BodyMotionController;
  /** Stato locomotorio (andatura, fase, appoggi, postura) di questo atleta. */
  readonly locomotion: AthleteLocomotion;
  /** Indice dell'atleta nel modello compilato corrente (cambia con il numero di uomini). */
  index = 0;
  engine!: PhysicsEngine;
  root!: MujocoPlanarRoot;
  ik!: BodyIK;
  armSolver: BodyIKArmSolver | null = null;
  gaze: BodyIKGaze | null = null;
  private head = 0;
  private torso = 0;
  private shoulderL = 0;
  private shoulderR = 0;
  palmSites: number[] = [];
  /** Attuatori di questo atleta per nome senza prefisso (indici del modello corrente). */
  private actuators: ReadonlyMap<string, number> = new Map();
  private armJoints: { q: number[]; v: number[] }[] = [];
  footBodies: Record<'sx' | 'dx', string> = { sx: 'piede_sx', dx: 'piede_dx' };
  private footIds: Record<FootSide, number> = { sx: -1, dx: -1 };

  /** Avanzamento in volo nel salto della schiacciata (mondo) [m/s], fissato allo stacco. */
  leap: { direction: number; speed: number } | null = null;
  mode: LocomotionMode = 'auto';
  manualIntent: MotionIntent = { kind: 'stop', heading: { mode: 'hold' } };
  interceptPlan: InterceptPlan | null = null;
  posture: MotionPosture = 'receive';
  /** Sta tornando al proprio posto dopo la difesa di una schiacciata. */
  returning = false;
  /** Fondamentale scelto per la ricezione in corso (dal coordinatore). */
  technique: Technique = 'palleggio';
  /** Orientamento da tenere nella ricezione in bagher [rad]. */
  receptionYaw = 0;
  feet: 'none' | 'sx' | 'dx' | 'both' = 'none';
  /** Forza orizzontale non dovuta all'assistenza sul pallone in presa, all'ultimo passo [N]. */
  graspDisturbance: Vec3 = { x: 0, y: 0, z: 0 };
  /** Intenzione di moto dell'ultimo tick: inseguimento, formazione, manuale o arresto. */
  intentKind: 'intercept' | 'formation' | 'manual' | 'stop' = 'stop';

  // Registro delle transizioni (per uomo).
  private regions: Readonly<Record<Region, string | null>> = { app: 'loading', locomotion: null, ball: null, arms: null };
  paths: string[] = [];
  pausedPaths: string[] = [];
  lastEvent = 'init';

  constructor(
    readonly id: number,
    readonly actor: Actor<typeof simMachine>,
    private readonly config: SimulationConfig,
    ff: FeedforwardRatios,
    headReference: Vec3,
    readonly idealOffset: PlanarVector,
    pose: PlanarPose,
    private readonly telemetry: Telemetry,
    /** Etichetta del giocatore nel registro delle transizioni (assente nella modalità singola). */
    public logPlayer: boolean,
    /** Mano con cui schiaccia: resta la stessa finché l'uomo è in squadra. */
    readonly hand: Handedness = 'right',
  ) {
    this.prefix = athletePrefix(id);
    this.motion = new BodyMotionController(bodyId(id === 1 ? 'atleta' : `atleta_${id}`), pose, {
      positionLeash: config.locomotion.positionLeash,
    });
    this.locomotion = new AthleteLocomotion(config, pose);
    // Risolutori indiretti: il controllore resta lo stesso anche quando IK e modello vengono ricostruiti.
    const arms: ArmIntentSolver | undefined =
      config.ik.armSolver === 'generic' ? { solve: (...a) => this.armSolver!.solve(...a) } : undefined;
    const gaze: GazeSolver | undefined = config.ik.gaze ? { gaze: (...a) => this.gaze!.gaze(...a) } : undefined;
    // Ogni uomo esegue lo stesso fondamentale con la propria sequenza di quote e derive (variante
    // immutabile dei soli semi; l'uomo 1 usa la definizione della configurazione così com'è).
    const base = config.palleggio;
    const gesture =
      id === 1
        ? base
        : derivePalleggio(
            {
              params: {
                target: { seed: base.params.target.seed + 7919 * (id - 1) },
                drift: { seed: base.params.drift.seed + 104729 * (id - 1) },
              },
            },
            base,
          );
    this.controller = new JuggleController(config, ff, headReference, idealOffset, arms, gaze, gesture);
    this.controller.hand = hand;
    this.actor.subscribe((snap) => this.logTransitions(snap.value, this.lastEvent));
    this.logTransitions(this.actor.getSnapshot().value, 'init');
  }

  /** Collega l'uomo al modello compilato corrente (indici, root, IK). */
  bind(engine: PhysicsEngine, index: number): void {
    const p = this.prefix;
    const prevLoad = this.armSolver?.gripLoad;
    const prevYaw = this.armSolver?.bodyYaw;
    if (this.ik) this.ik.dispose();
    this.engine = engine;
    this.index = index;
    this.actuators = engine.actuatorsOf(p);
    this.root = new MujocoPlanarRoot(engine, rootNames(p));
    this.ik = new BodyIK(engine, p);
    const c = this.config;
    this.armSolver =
      c.ik.armSolver === 'generic' ? new BodyIKArmSolver(this.ik, { clearance: c.ik.clearance, preferredArm: c.ik.preferredArm }) : null;
    if (this.armSolver && prevLoad) {
      this.armSolver.gripLoad = prevLoad;
      this.armSolver.bodyYaw = prevYaw ?? 0;
    }
    this.gaze = c.ik.gaze ? new BodyIKGaze(this.ik) : null;
    this.head = engine.bodyId(`${p}testa`);
    this.palmSites = ['palmo_sx', 'palmo_dx'].map((n) => engine.siteId(p + n));
    this.shoulderL = engine.bodyId(`${p}omero_sx`);
    this.shoulderR = engine.bodyId(`${p}omero_dx`);
    this.torso = engine.bodyId(`${p}tronco`);
    this.footBodies = { sx: `${p}piede_sx`, dx: `${p}piede_dx` };
    this.footIds = { sx: engine.bodyId(this.footBodies.sx), dx: engine.bodyId(this.footBodies.dx) };
    const m = engine.model;
    this.armJoints = (['sx', 'dx'] as const).map((side) => {
      const ids = [`spalla_abd_${side}`, `spalla_flex_${side}`, `spalla_rot_${side}`, `gomito_${side}`].map((n) =>
        engine.jointId(p + n),
      );
      return { q: ids.map((j) => m.jnt_qposadr[j]), v: ids.map((j) => m.jnt_dofadr[j]) };
    });
  }

  /** Stato logico per una nuova partita (reset esplicito), con il corpo fermo nella posa misurata. */
  resetState(): void {
    this.controller.reset();
    this.ik.reset();
    if (this.armSolver) this.armSolver.gripLoad = { x: 0, y: 0, z: 0 };
    this.feet = 'none';
    this.graspDisturbance = { x: 0, y: 0, z: 0 };
    this.motion.reset(this.root.measuredPose());
    this.locomotion.reset(this.root.measuredPose(), this.measuredFeet());
    this.interceptPlan = null;
    this.leap = null;
    this.returning = false;
    this.posture = 'receive';
    this.technique = 'palleggio';
    this.mode = 'auto';
    this.manualIntent = { kind: 'stop', heading: { mode: 'hold' } };
    this.intentKind = 'stop';
  }

  send(e: Parameters<Actor<typeof simMachine>['send']>[0]): void {
    this.lastEvent = e.type;
    this.actor.send(e);
  }

  get phase(): JugglePhase | null {
    return jugglePhase(this.actor.getSnapshot().value);
  }

  get recovery(): RecoveryPhase | null {
    return recoveryPhase(this.actor.getSnapshot().value);
  }

  get state() {
    return topState(this.actor.getSnapshot().value);
  }

  get regionState(): Readonly<Record<Region, string | null>> {
    return this.regions;
  }

  private logTransitions(value: unknown, event: string): void {
    const shared = regionStates(value);
    // Quasi tutti i tick non cambiano stato: niente da registrare.
    if (shared === this.regions) return;
    let next = shared;
    // In pausa le sottomacchine restano nella history profonda: si registra solo la regione `app`
    // e si conservano (per HUD e registro) gli ultimi stati di corsa, pallone e braccia.
    if (next.app === 'paused' || (this.regions.app === 'paused' && next.app === 'running')) {
      next = { ...shared, locomotion: this.regions.locomotion, ball: this.regions.ball, arms: this.regions.arms };
      if (next.app === 'paused') this.pausedPaths = this.paths;
    }
    this.paths = next.app === 'paused' ? this.pausedPaths : activePaths(value);
    const tick = this.engine?.tick ?? 0;
    const time = this.engine?.time ?? 0;
    for (const region of Object.keys(next) as Region[]) {
      if (next[region] !== this.regions[region]) {
        this.telemetry.recordTransition({
          tick,
          time,
          region,
          from: this.regions[region],
          to: next[region],
          event,
          ...(this.logPlayer ? { player: this.id } : {}),
        });
      }
    }
    this.regions = next;
  }

  /** Caviglie misurate nel solver (origine dei corpi `piede_*`) e yaw dei piedi. */
  measuredFeet(): Record<FootSide, Foothold> {
    const f = (side: FootSide): Foothold => {
      const p = this.engine.bodyPosition(this.footIds[side]);
      const R = this.engine.bodyRotation(this.footIds[side]);
      return { x: p.x, y: p.y, yaw: Math.atan2(R[3], R[0]) };
    };
    return { sx: f('sx'), dx: f('dx') };
  }

  /**
   * Avanza lo stato locomotorio di un tick (moto realizzato dell'ultimo aggiornamento, posa misurata).
   * Con le gambe comandate dal fondamentale (salto) gli appoggi seguono i piedi misurati.
   */
  advanceLocomotion(pose: PlanarPose): LocomotionFrame {
    const c = this.controller;
    const held = c.legsHeld;
    return this.locomotion.advance(this.engine.tick, this.config.dt, this.motion.output, pose, held, c.airborne, held ? this.measuredFeet() : undefined);
  }

  /** Centro della sfera della testa (0,10 m lungo l'asse locale z del corpo `testa`). */
  headCenter(): Vec3 {
    const p = this.engine.bodyPosition(this.head);
    const R = this.engine.bodyRotation(this.head);
    return { x: p.x + R[2] * 0.1, y: p.y + R[5] * 0.1, z: p.z + R[8] * 0.1 };
  }

  armMeasure(i: number) {
    const a = this.armJoints[i];
    const q = this.engine.qpos();
    const v = this.engine.qvel();
    const [abd, flex, rot, elbow] = a.q.map((k) => q[k]);
    const [abdRate, flexRate, rotRate, elbowRate] = a.v.map((k) => v[k]);
    return { abd, flex, rot, elbow, abdRate, flexRate, rotRate, elbowRate };
  }

  /** Ingresso del controllore per la fase `phase` nel tick corrente. */
  input(
    phase: JugglePhase,
    ball: { p: Vec3; v: Vec3 },
    contacts: ContactObservation,
    pose: PlanarPose,
    frame: LocomotionFrame,
  ): ControllerInput {
    const e = this.engine;
    return {
      tick: e.tick,
      time: e.time,
      phase,
      ballPosition: ball.p,
      ballVelocity: ball.v,
      contacts,
      shoulderLeft: e.bodyPosition(this.shoulderL),
      shoulderRight: e.bodyPosition(this.shoulderR),
      headTop: e.headTop(this.index),
      headCenter: this.headCenter(),
      armPhaseStart: this.actor.getSnapshot().context.armStartTick * this.config.dt,
      torsoRotation: e.bodyRotation(this.torso),
      graspDisturbance: this.graspDisturbance,
      armLeft: this.armMeasure(0),
      armRight: this.armMeasure(1),
      bodyPose: pose,
      gait: { now: frame.now, ahead: frame.ahead, h: frame.h },
      posture: frame.posture,
    };
  }

  /** Piedi al suolo secondo i contatti del solver. */
  updateFeet(contacts: ContactObservation): void {
    const on = (f: string) =>
      contacts.samples.some((c) => (c.bodyA === f && c.bodyB === 'world') || (c.bodyB === f && c.bodyA === 'world'));
    const fl = on(this.footBodies.sx);
    const fr = on(this.footBodies.dx);
    this.feet = fl && fr ? 'both' : fl ? 'sx' : fr ? 'dx' : 'none';
  }

  /** Comandi del controllore (nomi senza prefisso) scritti sugli attuatori di questo atleta. */
  actuate(targets: Record<string, number>): void {
    this.engine.writeActuators(targets, this.actuators);
  }

  dispose(): void {
    this.actor.stop();
    this.ik?.dispose();
  }
}
