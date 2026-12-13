import type { MainModule } from '@mujoco/mujoco';
import { createActor, type Actor } from 'xstate';
import { JuggleController, type FeedforwardRatios, type JugglePhase } from '../controller/controller';
import { DEFAULT_CONFIG, releaseSpeed, type SimulationConfig } from '../model/config';
import { PhysicsEngine, type ContactSample, type SimulationSnapshot, type Vec3 } from '../physics/engine';
import { jugglePhase, simMachine, topState, type TopState } from '../machine/simMachine';
import { Telemetry, type CycleInProgress, type CycleMetrics } from '../telemetry/telemetry';

export const STABILIZATION_MODE =
  'Bacino vincolato: solo traslazione verticale attuata (root_z); rotazioni e traslazioni orizzontali bloccate';

export interface SimulationStatus {
  state: TopState;
  phase: JugglePhase | null;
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
}

const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());

/**
 * Nucleo della simulazione, indipendente dal renderer: usato dall'app e dai test/validazioni
 * in Node con lo stesso solver WASM. Un tick = un passo fisso del solver.
 */
export class Simulation {
  readonly engine: PhysicsEngine;
  readonly controller: JuggleController;
  readonly actor: Actor<typeof simMachine>;
  readonly telemetry: Telemetry;
  readonly headReferenceZ: number;
  readonly targetZ: number;
  readonly lastContacts: ContactSample[] = [];
  private readonly shoulderL: number;
  private readonly shoulderR: number;
  private readonly armJoints: { q: number[]; v: number[] }[];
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
    this.headReferenceZ = this.engine.headTop().z;
    this.targetZ = this.headReferenceZ + config.juggle.targetHeadMultiple * config.athlete.nominalHeight;
    this.controller = new JuggleController(config, feedforwardRatios(this.engine), this.headReferenceZ);
    this.shoulderL = this.engine.bodyId('omero_sx');
    this.shoulderR = this.engine.bodyId('omero_dx');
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
    this.actor.send({ type: 'LOADED' });
  }

  get state(): TopState {
    return topState(this.actor.getSnapshot().value);
  }

  get phase(): JugglePhase | null {
    return jugglePhase(this.actor.getSnapshot().value);
  }

  /** Verifica che il target sia raggiungibile con la massima velocità di rilascio ammessa. */
  targetReachable(): boolean {
    const v = releaseSpeed(this.config.gravity, this.targetZ, this.config.juggle.releaseHeight);
    return v > 0 && v <= this.config.juggle.maxReleaseSpeed;
  }

  start(): void {
    if (this.state === 'ready' && !this.targetReachable()) {
      this.actor.send({ type: 'FAULT', reason: 'targetUnreachable' });
      return;
    }
    this.actor.send({ type: 'START' });
  }

  pause(): void {
    this.actor.send({ type: 'PAUSE' });
  }

  /** Reset esplicito: riporta solver, controllore, macchina e telemetria allo stato iniziale. */
  reset(): void {
    this.actor.send({ type: 'RESET' });
    this.resetPhysics();
  }

  private resetPhysics(): void {
    this.engine.reset(this.config.ball.initialHeight);
    this.controller.reset();
    this.telemetry.clear();
    this.cycle = null;
    this.lastCycle = null;
    this.flightAssistViolations = 0;
    this.gripForceLimitHits = 0;
    this.suspendedTicks = 0;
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
    const phaseBefore = this.phase ?? 'recover';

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
      armLeft: this.armMeasure(0),
      armRight: this.armMeasure(1),
    });
    this.actor.send({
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
      },
    });
    if (this.state !== 'running') {
      e.setGrip(false);
      e.setBallExternalForce({ x: 0, y: 0, z: 0 });
      this.finishTickTiming(t0);
      return false;
    }
    const phase = this.phase ?? 'recover';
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
    if (gripThisTick && fMag > this.config.juggle.gripForceLimit) {
      e.setGrip(false);
      e.setBallExternalForce({ x: 0, y: 0, z: 0 });
      this.gripForceLimitHits++;
      if (typeof process !== 'undefined' && process.env?.DEBUG_GRIP) console.log('gripLimit', e.tick, phase, fMag.toFixed(0));
    }
    this.trackCycle(phase, contacts.handBall, gripThisTick, fMag, p, v, head);

    const warn = e.instabilityWarnings();
    const bad =
      preBad ??
      e.findNonFinite() ??
      (warn.count > warnBefore ? `avviso MuJoCo "${warn.text}" (stato azzerato dal solver)` : null);
    if (bad) {
      e.setGrip(false);
      e.setBallExternalForce({ x: 0, y: 0, z: 0 });
      this.actor.send({ type: 'DIVERGED', message: `Valore non finito nel solver: ${bad} (tick ${e.tick})` });
    }
    const c = this.cycle;
    const contactDuration =
      c && c.firstContactTick >= 0 && !c.inFlight ? (c.lastContactTick - c.firstContactTick + 1) * this.config.dt : 0;
    this.telemetry.record({
      tick: e.tick,
      time: e.time,
      ballZ: p.z,
      ballVz: v.z,
      horizontalError: Math.hypot(p.x - head.x, p.y - head.y),
      handBallContacts: contacts.handBallCount,
      contactDuration,
      phase,
      state: this.state,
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

  private trackCycle(phase: JugglePhase, handBall: boolean, grip: boolean, handForce: number, p: Vec3, v: Vec3, head: Vec3): void {
    const dt = this.config.dt;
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
      if (phase === 'flight') {
        c.inFlight = true;
        c.releaseSpeed = v.z;
        c.releaseHeight = p.z;
      }
    } else {
      c.apex = Math.max(c.apex, p.z);
      c.maxHorizontal = Math.max(c.maxHorizontal, Math.hypot(p.x - head.x, p.y - head.y));
      if (grip) c.flightAssistTicks++;
    }
    void dt;
  }

  private closeCycle(endTick: number): void {
    const c = this.cycle;
    if (!c || !Number.isFinite(c.apex)) return;
    const dt = this.config.dt;
    this.lastCycle = this.telemetry.closeCycle({
      apex: c.apex,
      apexError: c.apex - this.targetZ,
      contactDuration: (c.lastContactTick - c.firstContactTick + 1) * dt,
      gripDuration: c.gripTicks * dt,
      assistImpulse: c.assistImpulse,
      peakHandForce: c.peakHandForce,
      horizontalError: c.maxHorizontal,
      assisted: c.gripTicks > 0,
      releaseSpeed: c.releaseSpeed,
      releaseHeight: c.releaseHeight,
      flightAssistTicks: c.flightAssistTicks,
      startTick: c.firstContactTick,
      endTick,
    });
  }

  status(): SimulationStatus {
    const snap = this.actor.getSnapshot();
    const c = this.cycle;
    return {
      state: this.state,
      phase: this.phase,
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
    };
  }

  snapshot(): SimulationSnapshot {
    return this.engine.snapshot();
  }

  dispose(): void {
    this.actor.stop();
    this.engine.dispose();
  }
}

/** Crea e avvia l'attore XState (stato iniziale `loading`), con guard espressi in tick e metri. */
export function createSimActor(config: SimulationConfig): Actor<typeof simMachine> {
  const actor = createActor(simMachine, {
    input: {
      timeoutTicks: Math.round(config.juggle.contactTimeout / config.dt),
      missHeight: config.juggle.catchHeight - config.juggle.cushionDepth - 0.35,
    },
  });
  actor.start();
  return actor;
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
