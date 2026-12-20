import type { PhysicsEngine } from '../physics/engine';
import type { MotionOutput, PlanarPose, PlanarTwist } from './planarMotion';

/** Giunti e attuatori del root planare di un corpo nel modello MJCF. */
export interface PlanarRootNames {
  body: string;
  x: string;
  y: string;
  yaw: string;
  actuatorX: string;
  actuatorY: string;
  actuatorYaw: string;
}

export const ATHLETE_ROOT: PlanarRootNames = {
  body: 'bacino',
  x: 'root_x',
  y: 'root_y',
  yaw: 'root_yaw',
  actuatorX: 'a_root_x',
  actuatorY: 'a_root_y',
  actuatorYaw: 'a_root_yaw',
};

/**
 * Adattatore MuJoCo del modulo di moto generico: legge la posa misurata del root (posizione e yaw)
 * dal solver e traduce il riferimento cinematico in comandi per gli attuatori PD del root
 * (stabilizzazione assistita dichiarata in `athlete.xml`).
 *
 * Comando: ctrl = q* + (kv/kp)·q̇* + (M_ii/kp)·q̈*, con M_ii il termine diagonale della matrice
 * d'inerzia del solver per quel grado di libertà (massa del corpo per le traslazioni, inerzia attorno
 * alla verticale per lo yaw, che cambia con la postura delle braccia). Il moto resta dinamico: è
 * MuJoCo a integrare forze, contatti dei piedi e limiti di forza degli attuatori; l'atleta non
 * viene mai riposizionato direttamente.
 */
export class MujocoPlanarRoot {
  private readonly q: { x: number; y: number; yaw: number };
  private readonly d: { x: number; y: number; yaw: number };
  private readonly offset: { x: number; y: number };
  private readonly gain: { x: number; y: number; yaw: number };
  private readonly ratio: { x: number; y: number; yaw: number };

  constructor(
    private readonly engine: PhysicsEngine,
    readonly names: PlanarRootNames = ATHLETE_ROOT,
  ) {
    const m = engine.model;
    const qadr = m.jnt_qposadr as Int32Array;
    const dadr = m.jnt_dofadr as Int32Array;
    const j = (n: string) => engine.jointId(n);
    this.q = { x: qadr[j(names.x)], y: qadr[j(names.y)], yaw: qadr[j(names.yaw)] };
    this.d = { x: dadr[j(names.x)], y: dadr[j(names.y)], yaw: dadr[j(names.yaw)] };
    const body = engine.bodyId(names.body);
    const pos = m.body_pos as Float64Array;
    this.offset = { x: pos[body * 3], y: pos[body * 3 + 1] };
    const gain = m.actuator_gainprm as Float64Array;
    const bias = m.actuator_biasprm as Float64Array;
    const stride = gain.length / m.nu;
    const names_ = engine.actuatorNames();
    const kp = (a: string) => gain[names_.indexOf(a) * stride];
    const kv = (a: string) => -bias[names_.indexOf(a) * stride + 2];
    for (const a of [names.actuatorX, names.actuatorY, names.actuatorYaw]) {
      if (names_.indexOf(a) < 0) throw new Error(`Attuatore "${a}" assente nel modello`);
    }
    this.gain = { x: kp(names.actuatorX), y: kp(names.actuatorY), yaw: kp(names.actuatorYaw) };
    this.ratio = {
      x: kv(names.actuatorX) / this.gain.x,
      y: kv(names.actuatorY) / this.gain.y,
      yaw: kv(names.actuatorYaw) / this.gain.yaw,
    };
  }

  /** Posa misurata del corpo nel piano: posizione del bacino nel mondo e yaw continuo [rad]. */
  measuredPose(): PlanarPose {
    const q = this.engine.qpos();
    return { x: this.offset.x + q[this.q.x], y: this.offset.y + q[this.q.y], yaw: q[this.q.yaw] };
  }

  /** Velocità misurata (mondo) del root. */
  measuredTwist(): PlanarTwist {
    const v = this.engine.qvel();
    return { vx: v[this.d.x], vy: v[this.d.y], wz: v[this.d.yaw] };
  }

  /** Termine diagonale della matrice d'inerzia (CSR di MuJoCo) per un grado di libertà. */
  private inertia(dof: number): number {
    const e = this.engine;
    const rowadr = e.mv.i32('M_rowadr');
    const rownnz = e.mv.i32('M_rownnz');
    return e.dv.f64('M')[rowadr[dof] + rownnz[dof] - 1];
  }

  /**
   * Riferimenti per gli attuatori del root (nome attuatore -> ctrl). `offset` (facoltativo) è uno
   * spostamento orizzontale periodico a media nulla sommato al riferimento (es. trasferimento del peso
   * sul piede d'appoggio), con la sua velocità per il feedforward.
   */
  commands(out: MotionOutput, offset?: { x: number; y: number; vx: number; vy: number }): Record<string, number> {
    const { pose, twist, accel } = out;
    const n = this.names;
    const o = offset ?? { x: 0, y: 0, vx: 0, vy: 0 };
    return {
      [n.actuatorX]: pose.x + o.x - this.offset.x + this.ratio.x * (twist.vx + o.vx) + (this.inertia(this.d.x) * accel.ax) / this.gain.x,
      [n.actuatorY]: pose.y + o.y - this.offset.y + this.ratio.y * (twist.vy + o.vy) + (this.inertia(this.d.y) * accel.ay) / this.gain.y,
      [n.actuatorYaw]: pose.yaw + this.ratio.yaw * twist.wz + (this.inertia(this.d.yaw) * accel.alpha) / this.gain.yaw,
    };
  }
}
