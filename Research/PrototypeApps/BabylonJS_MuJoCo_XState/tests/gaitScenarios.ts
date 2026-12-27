/**
 * Scenari di locomozione nel solver reale, condivisi da `gaitSolver.test.ts` (soglie) e da
 * `scripts/validate-gait.test.ts` (misure in `validation/gait.json`).
 *
 * Il pallone è tenuto fermo lontano e in alto (`respawnBall` a ogni tick, 30 m sopra e 30 m davanti):
 * il palleggio resta con le braccia a riposo (tempo all'impatto > anticipo della risalita) e le misure
 * riguardano solo il passo, senza i salti del fondamentale.
 */
import type { MainModule } from '@mujoco/mujoco';
import { Simulation } from '../src/sim/simulation';
import type { MotionIntent } from '../src/locomotion/planarMotion';
import { FootSlipMeter, type SlipReport } from './gaitMetrics';
import { MODEL_XML, PALLEGGIO_ONLY } from './helpers';

export interface GaitSegment {
  intent: MotionIntent;
  seconds: number;
}

export interface GaitScenario {
  name: string;
  yaw0?: number;
  segments: GaitSegment[];
  /** Tempo iniziale escluso dalle misure di slittamento [s] (default 0: avvio compreso). */
  settle?: number;
}

export interface GaitResult {
  name: string;
  slip: SlipReport;
  /** Frazioni dei tick per appoggio misurato nel solver (contatti piede-pavimento). */
  solverSupport: { flight: number; single: number; double: number };
  /** Tick per stato della regione `locomotion` (andatura.appoggio). */
  states: Record<string, number>;
  /** Sequenza delle andature realizzate (senza ripetizioni). */
  modes: string[];
  start: { x: number; y: number; yaw: number };
  end: { x: number; y: number; yaw: number };
  /** Inseguimento del riferimento del root (massimo scarto orizzontale) [m]. */
  maxTrackError: number;
  /** Scarto massimo dei limiti d'escursione sulle caviglie in appoggio (bersaglio analitico) [m]. */
  maxStanceClamp: number;
  /** Massima variazione della velocità misurata del bacino in un tick [m/s] (continuità). */
  maxRootSpeedStep: number;
  /** Postura a fine scenario: quota del bacino rispetto alla posa del modello, lombare, gomiti, spalle. */
  posture: { pelvisDrop: number; lumbar: number; elbow: number; shoulderFlex: number };
  /** Spostamento orizzontale massimo del bacino dalla posizione iniziale [m]. */
  maxExcursion: number;
  finalSpeed: number;
  state: string;
  losses: number;
}

export function runGaitScenario(mj: MainModule, sc: GaitScenario): GaitResult {
  const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
  const e = sim.engine;
  sim.start();
  sim.setLocomotionMode('manual');
  const park = () => {
    const q = sim.root.measuredPose();
    e.respawnBall({ x: q.x + 30, y: q.y, z: 30 });
  };
  if (sc.yaw0) {
    // Orientamento iniziale raggiunto sul posto (fuori dalle misure).
    sim.setManualIntent({ kind: 'stop', heading: { mode: 'yaw', yaw: sc.yaw0 } });
    for (let i = 0; i < 2000; i++) {
      park();
      sim.tick();
    }
    sim.setManualIntent({ kind: 'stop', heading: { mode: 'hold' } });
    for (let i = 0; i < 1000; i++) {
      park();
      sim.tick();
    }
  }
  const meter = new FootSlipMeter(sim);
  const start = sim.root.measuredPose();
  // Quota del bacino nella posa del modello (gambe tese, root_z = 0).
  const z0 = (e.model.body_pos as Float64Array)[e.bodyId('bacino') * 3 + 2];
  const states: Record<string, number> = {};
  const modes: string[] = [];
  const sup = { flight: 0, single: 0, double: 0 };
  let maxTrack = 0;
  let maxClamp = 0;
  let maxExc = 0;
  let maxStep = 0;
  let prevV: { vx: number; vy: number } | null = null;
  let t = 0;
  const pl = sim.players[0];
  const feet = [pl.footBodies.sx, pl.footBodies.dx];
  for (const seg of sc.segments) {
    sim.setManualIntent(seg.intent);
    for (let i = 0; i < Math.round(seg.seconds / sim.config.dt); i++, t += sim.config.dt) {
      park();
      if (!sim.tick()) break;
      const measure = t >= (sc.settle ?? 0);
      if (measure && pl.locomotion.mode !== 'jumping') meter.sample(pl.locomotion.mode);
      else meter.skip();
      const loc = sim.status().locomotion ?? 'none';
      states[loc] = (states[loc] ?? 0) + 1;
      const mode = pl.locomotion.mode;
      if (modes[modes.length - 1] !== mode) modes.push(mode);
      const on = feet.filter((f) => sim.lastContacts.some((c) => (c.bodyA === f && c.bodyB === 'world') || (c.bodyB === f && c.bodyA === 'world'))).length;
      if (measure) {
        if (on === 0) sup.flight++;
        else if (on === 1) sup.single++;
        else sup.double++;
      }
      const o = sim.motion.output!;
      const m = sim.root.measuredPose();
      maxTrack = Math.max(maxTrack, Math.hypot(o.pose.x - m.x, o.pose.y - m.y));
      if (measure) maxClamp = Math.max(maxClamp, pl.locomotion.frame?.stanceClamp ?? 0);
      maxExc = Math.max(maxExc, Math.hypot(m.x - start.x, m.y - start.y));
      const v = sim.root.measuredTwist();
      if (prevV) maxStep = Math.max(maxStep, Math.hypot(v.vx - prevV.vx, v.vy - prevV.vy));
      prevV = v;
    }
  }
  const n = sup.flight + sup.single + sup.double || 1;
  const q = e.qpos();
  const jq = (name: string) => q[e.model.jnt_qposadr[e.jointId(name)]];
  const end = sim.root.measuredPose();
  const tw = sim.root.measuredTwist();
  const result: GaitResult = {
    name: sc.name,
    slip: meter.report(),
    solverSupport: { flight: sup.flight / n, single: sup.single / n, double: sup.double / n },
    states,
    modes,
    start,
    end,
    maxTrackError: maxTrack,
    maxStanceClamp: maxClamp,
    maxRootSpeedStep: maxStep,
    posture: {
      pelvisDrop: z0 - e.bodyPosition(e.bodyId('bacino')).z,
      lumbar: jq('lombare_flex'),
      elbow: (jq('gomito_sx') + jq('gomito_dx')) / 2,
      shoulderFlex: (jq('spalla_flex_sx') + jq('spalla_flex_dx')) / 2,
    },
    maxExcursion: maxExc,
    finalSpeed: Math.hypot(tw.vx, tw.vy),
    state: sim.state,
    losses: sim.status().losses,
  };
  sim.dispose();
  return result;
}

const THR = 4 / 3.6;
const mv = (direction: number, speed: number, frame: 'local' | 'world' = 'local'): MotionIntent => ({
  kind: 'move',
  direction,
  frame,
  speed,
  heading: { mode: 'hold' },
});
const STOP: MotionIntent = { kind: 'stop', heading: { mode: 'hold' } };

/** Scenari di riferimento (avvio da fermo compreso nelle misure, salvo `settle`). */
export const GAIT_SCENARIOS: GaitScenario[] = [
  { name: 'attesa', segments: [{ intent: STOP, seconds: 6 }], settle: 0.5 },
  { name: 'avanti 4 km/h', yaw0: 0.6, segments: [{ intent: mv(0, THR), seconds: 4 }] },
  { name: 'laterale destra 4 km/h', yaw0: 0.6, segments: [{ intent: mv(-Math.PI / 2, THR), seconds: 4 }] },
  { name: 'laterale sinistra 4 km/h', yaw0: 0.6, segments: [{ intent: mv(Math.PI / 2, THR), seconds: 4 }] },
  { name: 'diagonale 45° destra 4 km/h', yaw0: 0.6, segments: [{ intent: mv(-Math.PI / 4, THR), seconds: 4 }] },
  { name: 'indietro 4 km/h', yaw0: 0.6, segments: [{ intent: mv(Math.PI, THR), seconds: 4 }] },
  { name: 'rotazione sul posto 1,5 rad/s', segments: [{ intent: { kind: 'stop', heading: { mode: 'rate', rate: 1.5 } }, seconds: 4 }] },
  {
    name: 'corsa orientata (comando all\'indietro, 2,5 m/s) e frenata',
    segments: [
      { intent: mv(Math.PI, 2.5), seconds: 3.2 },
      { intent: STOP, seconds: 2 },
    ],
  },
];
