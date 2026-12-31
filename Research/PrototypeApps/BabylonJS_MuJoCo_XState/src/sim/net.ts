import type { Vec3 } from '../physics/engine';
import { BALL_RADIUS, NET, NET_HEIGHT_CM, NET_TENSION, clampValue } from './court';

/**
 * Rete elastica: griglia di nodi a maglie di 10 cm nel piano x = 0 che si spostano solo lungo x,
 * collegati dalla tensione dei fili; i bordi superiore e inferiore sono cavi più tesi, fissi alle
 * estremità. Il pallone la tocca con un contatto morbido e la reazione si distribuisce sui nodi.
 */
export const NET_COLUMNS = Math.round(NET.width / NET.mesh) + 1;
export const NET_ROWS = Math.round(NET.depth / NET.mesh) + 1;
const NODE_MASS = 0.008;
const NODE_DAMPING = 0.09;
const CABLE_FACTOR = 4;
const CONTACT_STIFFNESS = 3500;
const CONTACT_DAMPING = 4;
const SUBSTEPS = 2;
const REST = 1e-4;

export class ElasticNet {
  /** Spostamento e velocità lungo x, per righe (riga 0 = bordo inferiore). */
  readonly u = new Float64Array(NET_COLUMNS * NET_ROWS);
  private readonly v = new Float64Array(NET_COLUMNS * NET_ROWS);
  private readonly load = new Float64Array(NET_COLUMNS * NET_ROWS);
  height = NET_HEIGHT_CM.default / 100;
  tension: number = NET_TENSION.default;
  /** La rete è in contatto con il pallone. */
  touching = false;
  moving = false;
  /** Lato del pallone rispetto alla rete (−1 o +1), fissato prima del contatto. */
  private side = 0;

  reset(): void {
    this.u.fill(0);
    this.v.fill(0);
    this.touching = false;
    this.moving = false;
    this.side = 0;
  }

  maxDeflection(): number {
    let m = 0;
    for (const x of this.u) m = Math.max(m, Math.abs(x));
    return m;
  }

  /** Avanza di `dt` e restituisce la forza sul pallone [N] (nulla se non c'è contatto). */
  step(p: Vec3, ballVelocity: Vec3, dt: number): Vec3 {
    const force = this.contact(p, ballVelocity);
    if (this.touching || this.moving) this.integrate(dt);
    return force;
  }

  private contact(p: Vec3, ballVelocity: Vec3): Vec3 {
    const bottom = this.height - NET.depth;
    const half = NET.width / 2;
    const none = { x: 0, y: 0, z: 0 };
    this.load.fill(0);
    const wasTouching = this.touching;
    this.touching = false;
    const zc = clampValue(p.z, bottom, this.height);
    if (Math.abs(p.y) > half || Math.abs(p.z - zc) >= BALL_RADIUS || Math.abs(p.x) > 1.5) {
      this.side = Math.sign(p.x) || this.side;
      return none;
    }
    // Spostamento e velocità locali della maglia sotto il pallone (media pesata dei nodi vicini).
    const nodes: number[] = [];
    const weights: number[] = [];
    let total = 0;
    let surface = 0;
    let surfaceSpeed = 0;
    const i0 = Math.round((p.y + half) / NET.mesh);
    const j0 = Math.round((zc - bottom) / NET.mesh);
    for (let j = Math.max(0, j0 - 1); j <= Math.min(NET_ROWS - 1, j0 + 1); j++) {
      for (let i = Math.max(1, i0 - 1); i <= Math.min(NET_COLUMNS - 2, i0 + 1); i++) {
        const dy = -half + i * NET.mesh - p.y;
        const dz = bottom + j * NET.mesh - zc;
        const w = 1 - (dy * dy + dz * dz) / (1.6 * NET.mesh) ** 2;
        if (w <= 0) continue;
        const k = j * NET_COLUMNS + i;
        nodes.push(k);
        weights.push(w);
        total += w;
        surface += w * this.u[k];
        surfaceSpeed += w * this.v[k];
      }
    }
    if (!total) return none;
    surface /= total;
    surfaceSpeed /= total;
    if (!wasTouching) this.side = Math.sign(p.x - surface) || -Math.sign(ballVelocity.x) || 1;
    const s = this.side;
    const along = s * (p.x - surface);
    const dz = p.z - zc;
    const free = Math.max(along, 0);
    const distance = dz === 0 ? along : Math.hypot(free, dz);
    const depth = BALL_RADIUS - distance;
    if (depth <= 0) return none;
    this.touching = true;
    const nx = dz === 0 ? s : (s * free) / distance;
    const nz = dz === 0 ? 0 : dz / distance;
    const approach = (ballVelocity.x - surfaceSpeed) * nx + ballVelocity.z * nz;
    const magnitude = Math.max(0, CONTACT_STIFFNESS * depth - CONTACT_DAMPING * approach);
    const force = { x: magnitude * nx, y: 0, z: magnitude * nz };
    nodes.forEach((k, n) => (this.load[k] = (-force.x * weights[n]) / total));
    return force;
  }

  private integrate(dt: number): void {
    const h = dt / SUBSTEPS;
    const k = this.tension;
    const { u, v, load } = this;
    let peak = 0;
    for (let step = 0; step < SUBSTEPS; step++) {
      for (let j = 0; j < NET_ROWS; j++) {
        const along = j === 0 || j === NET_ROWS - 1 ? CABLE_FACTOR * k : k;
        for (let i = 1; i < NET_COLUMNS - 1; i++) {
          const n = j * NET_COLUMNS + i;
          let f = along * (u[n - 1] + u[n + 1] - 2 * u[n]) - NODE_DAMPING * v[n] + load[n];
          if (j > 0) f += k * (u[n - NET_COLUMNS] - u[n]);
          if (j < NET_ROWS - 1) f += k * (u[n + NET_COLUMNS] - u[n]);
          v[n] += (f / NODE_MASS) * h;
        }
      }
      for (let n = 0; n < u.length; n++) {
        u[n] += v[n] * h;
        const e = Math.abs(u[n]) + Math.abs(v[n]) * 0.02;
        if (e > peak) peak = e;
      }
    }
    this.moving = peak > REST;
    if (!this.moving && !this.touching) {
      u.fill(0);
      v.fill(0);
    }
  }
}
