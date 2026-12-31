import type { Vec3 } from '../physics/engine';
import { clamp, FOREARM, HAND_PALM, HAND_PALM_INWARD, toBodyFrame, UPPER_ARM, type V3 } from './kinematics';
import { strokeAt } from './platform';

/**
 * Colpo di palmo (palleggio e schiacciata della partita): il pallone non è mai comandato. Dall'urto voluto
 * si ricavano normale e velocità del palmo; la cinematica inversa porta braccia e polsi su quella
 * traiettoria e il contatto nel solver produce l'uscita. Riferimento del braccio sinistro, destro speculare.
 */

/** Spalla abduzione, flessione, rotazione, gomito, polso flessione, spalla adduzione, polso deviazione. */
export type PalmArm = [number, number, number, number, number, number, number];

export const PALM_JOINTS = ['spalla_abd', 'spalla_flex', 'spalla_rot', 'gomito', 'polso_flex', 'spalla_add', 'polso_dev'] as const;
const LIMITS: readonly (readonly [number, number])[] = [
  [-0.45, 1.55],
  [-1.15, 3.05],
  [-1.75, 1.75],
  [0, 2.55],
  [-1.55, 1.15],
  [-0.1, 0.8],
  [-0.38, 1],
];

/** Scostamento del centro della superficie del palmo dal centro della mano (athlete.xml) [m]. */
const PALM_FACE = 0.05;
/** Inclinazione della superficie rispetto alla mano (athlete.xml): risparmia estensione del polso [rad]. */
const PALM_TILT = 0.9;
const FACE: V3 = [-Math.cos(PALM_TILT), 0, -Math.sin(PALM_TILT)];
/** Distanza fra il centro del pallone e il centro del palmo al primo contatto [m]. */
export const PALM_REACH = 0.105 + 0.006;
/** Semi-distanza dei centri dei palmi nel palleggio [m]. */
const HAND_SPREAD = 0.082;

/** Restituzione efficace palmo–pallone, misurata nel solver con il cedimento del braccio. */
export const PALM_RESTITUTION = 0.6;

const rotX = (a: number, [x, y, z]: V3): V3 => [x, y * Math.cos(a) - z * Math.sin(a), y * Math.sin(a) + z * Math.cos(a)];
const rotNegY = (f: number, [x, y, z]: V3): V3 => [x * Math.cos(f) - z * Math.sin(f), y, x * Math.sin(f) + z * Math.cos(f)];
const rotZ = (r: number, [x, y, z]: V3): V3 => [x * Math.cos(r) - y * Math.sin(r), x * Math.sin(r) + y * Math.cos(r), z];

/** Centro e normale del palmo sinistro rispetto alla spalla, nel riferimento del tronco. */
export function palmPose([abd, flex, rot, elbow, wf, add, wd]: PalmArm): { p: V3; n: V3 } {
  const chain = (v: V3) => rotZ(-add, rotX(abd, rotNegY(flex, v)));
  const hand = (v: V3) => rotNegY(wf, rotX(wd, v));
  const h = hand([PALM_FACE * FACE[0], -HAND_PALM_INWARD, PALM_FACE * FACE[2] - HAND_PALM]);
  const fore = rotZ(rot, rotNegY(elbow, [h[0], h[1], h[2] - FOREARM]));
  return {
    p: chain([fore[0], fore[1], fore[2] - UPPER_ARM]),
    n: chain(rotZ(rot, rotNegY(elbow, hand(FACE)))),
  };
}

const NORMAL_WEIGHT = 0.5;

/** Gauss–Newton smorzato dalla posa `seed`, entro le corse articolari. */
export function solvePalm(p: V3, n: V3, seed: PalmArm, iterations: number): PalmArm {
  const q = [...seed] as PalmArm;
  const residual = (x: PalmArm) => {
    const pose = palmPose(x);
    return [0, 1, 2].map((k) => p[k] - pose.p[k]).concat([0, 1, 2].map((k) => NORMAL_WEIGHT * (n[k] - pose.n[k])));
  };
  for (let it = 0; it < iterations; it++) {
    const r = residual(q);
    const J = q.map((_, j) => {
      const x = [...q] as PalmArm;
      x[j] += 1e-5;
      return residual(x).map((v, k) => (r[k] - v) / 1e-5);
    });
    const A = J.map((a, i) => J.map((b, j) => a.reduce((s, v, k) => s + v * b[k], i === j ? 2e-3 : 0)));
    const d = gauss(A, J.map((a) => a.reduce((s, v, k) => s + v * r[k], 0)));
    for (let j = 0; j < 7; j++) q[j] = clamp(q[j] + clamp(d[j], -0.35, 0.35), LIMITS[j][0], LIMITS[j][1]);
  }
  return q;
}

function gauss(A: number[][], b: number[]): number[] {
  const n = b.length;
  for (let c = 0; c < n; c++) {
    for (let r = c + 1; r < n; r++) {
      const f = A[r][c] / A[c][c];
      for (let k = c; k < n; k++) A[r][k] -= f * A[c][k];
      b[r] -= f * b[c];
    }
  }
  const x = new Array<number>(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = b[r];
    for (let k = r + 1; k < n; k++) s -= A[r][k] * x[k];
    x[r] = s / A[r][r];
  }
  return x;
}

export type Hand = 'sx' | 'dx';

export interface PalmStrike {
  /** Istante del contatto [s] e centro del pallone in quell'istante. */
  time: number;
  ball: Vec3;
  /** Normale dei palmi e loro velocità lungo la normale al contatto [m/s]. */
  normal: V3;
  speed: number;
  hands: readonly Hand[];
  /** Durata dell'accelerazione prima del contatto e anticipo con cui le braccia si armano [s]. */
  accel: number;
  lead: number;
}

/** Normale e velocità del palmo che trasformano la velocità `vIn` del pallone in `vOut` (urto senza attrito). */
export function solvePalmImpact(vIn: Vec3, vOut: Vec3, restitution = PALM_RESTITUTION): { normal: V3; speed: number } {
  const d: V3 = [vOut.x - vIn.x, vOut.y - vIn.y, vOut.z - vIn.z];
  const m = Math.hypot(...d) || 1;
  const normal: V3 = [d[0] / m, d[1] / m, d[2] / m];
  const speed = vIn.x * normal[0] + vIn.y * normal[1] + vIn.z * normal[2] + m / (1 + restitution);
  return { normal, speed: clamp(speed, -1, 12) };
}

const SEEDS: Record<'volley' | 'spike', PalmArm> = {
  volley: [-0.3, 2.2, -0.6, 1.15, 0.85, 0.05, -0.1],
  spike: [-0.15, 2.5, -0.1, 0.55, -0.05, 0.02, 0.27],
};

/** Posa comoda di riferimento della schiacciata: palmo rispetto alla spalla (braccio sinistro) [m]. */
const SPIKE_PALM: V3 = [0.24, -0.12, 0.62];
/** Pallone rispetto alla spalla a cui corrisponde lo scostamento nominale del gesto (misurato) [m]. */
const SPIKE_NOMINAL: V3 = [0.45, -0.24, 0.64];

/**
 * Di quanto spostare il pallone rispetto al corpo (riferimento del corpo, piano orizzontale) perché il braccio
 * arrivi con il palmo orientato come `normal` (mondo), a corpo orientato `yaw`.
 */
export function spikeOffsetShift(normal: V3, yaw: number, hand: Hand): { x: number; y: number } {
  const sgn = hand === 'sx' ? 1 : -1;
  const c = Math.cos(yaw);
  const s = Math.sin(yaw);
  const n: V3 = [c * normal[0] + s * normal[1], sgn * (c * normal[1] - s * normal[0]), normal[2]];
  const { p } = palmPose(solvePalm(SPIKE_PALM, n, SEEDS.spike, 30));
  return { x: p[0] + n[0] * PALM_REACH - SPIKE_NOMINAL[0], y: sgn * (p[1] + n[1] * PALM_REACH - SPIKE_NOMINAL[1]) };
}

const smooth = (u: number) => {
  const x = clamp(u, 0, 1);
  return x * x * (3 - 2 * x);
};

export interface PalmBody {
  yaw: number;
  /** Orientamento del tronco (3×3 per righe). */
  rotation: ArrayLike<number>;
  shoulders: Record<Hand, Vec3>;
  shoulderVelocity: Record<Hand, Vec3>;
  /** Normali misurate dei palmi nel mondo (senso del colpo). */
  palms: Record<Hand, V3>;
  /** Angoli misurati delle braccia: se presenti, l'inseguimento della traiettoria è chiuso in anello. */
  joints?: Record<Hand, PalmArm>;
}

/** Costante di tempo e limite della correzione dell'orientamento misurato. */
const TRIM_TIME = 0.07;
const TRIM_MAX = 0.45;
/** Schiacciata (anello chiuso sugli angoli): correzione più pronta, ritardo compensato e anteprima. */
const SPIKE_TRIM_TIME = 0.035;
const LAG_TIME = 0.015;
const LAG_MAX = 0.45;
const PREVIEW = 0.02;

/** Fine dell'accompagnamento dopo il contatto [s]. */
export const PALM_RELEASE = 0.4;

/** Braccia del colpo di palmo di un uomo: tiene la soluzione precedente come partenza della successiva. */
export class PalmStroke {
  private last: Partial<Record<Hand, PalmArm>> = {};
  /** Correzione integrale della normale per mano: compensa ciò che braccio e polso non realizzano. */
  private trim: Partial<Record<Hand, V3>> = {};
  /** Correzione integrale degli angoli: compensa il ritardo del braccio sul riferimento. */
  private lag: Partial<Record<Hand, number[]>> = {};

  reset(): void {
    this.last = {};
    this.trim = {};
    this.lag = {};
  }

  /** Sovrascrive (con raccordo) i riferimenti delle braccia del colpo in `targets`. */
  apply(targets: Record<string, number>, ff: Readonly<Record<string, number>>, s: PalmStrike, now: number, body: PalmBody, dt: number): void {
    const t = now - s.time;
    if (t < -s.lead || t > PALM_RELEASE) return this.reset();
    const w = smooth((t + s.lead) / Math.min(0.25, s.lead - s.accel)) * (1 - smooth((t - 0.18) / (PALM_RELEASE - 0.18)));
    const n = s.normal;
    let lat: V3 = [-Math.sin(body.yaw), Math.cos(body.yaw), 0];
    const k = lat[0] * n[0] + lat[1] * n[1];
    lat = [lat[0] - k * n[0], lat[1] - k * n[1], -k * n[2]];
    const norm = Math.hypot(...lat) || 1;
    const H = 0.004;
    const along = (x: number) => s.speed * strokeAt(x, s.accel, 0.015, 0.12);
    for (const hand of s.hands) {
      const sgn = hand === 'sx' ? 1 : -1;
      const spread = s.hands.length > 1 ? (sgn * HAND_SPREAD) / norm : 0;
      const sh = body.shoulders[hand];
      const sv = body.shoulderVelocity[hand];
      const ball = [s.ball.x, s.ball.y, s.ball.z];
      const at = (dt: number): V3 => {
        const shift = along(t + dt) - PALM_REACH;
        const world = [sh.x + sv.x * dt, sh.y + sv.y * dt, sh.z + sv.z * dt];
        const v = [0, 1, 2].map((i) => ball[i] + n[i] * shift + lat[i] * spread - world[i]) as V3;
        const local = toBodyFrame(body.rotation, v);
        return [local[0], sgn * local[1], local[2]];
      };
      const trim = (this.trim[hand] ??= [0, 0, 0]);
      if (w > 0.95 && t < 0) {
        for (let i = 0; i < 3; i++) trim[i] = clamp(trim[i] + ((n[i] - body.palms[hand][i]) * dt) / (body.joints ? SPIKE_TRIM_TIME : TRIM_TIME), -TRIM_MAX, TRIM_MAX);
      }
      const aimed: V3 = [n[0] + trim[0], n[1] + trim[1], n[2] + trim[2]];
      const am = Math.hypot(...aimed);
      const nb = toBodyFrame(body.rotation, [aimed[0] / am, aimed[1] / am, aimed[2] / am]);
      const normal: V3 = [nb[0], sgn * nb[1], nb[2]];
      const prev = this.last[hand];
      const q = solvePalm(at(0), normal, prev ?? SEEDS[s.hands.length > 1 ? 'volley' : 'spike'], prev ? 2 : 40);
      const preview = body.joints ? PREVIEW : 0;
      const ahead = preview ? solvePalm(at(preview), normal, q, 4) : q;
      const next = solvePalm(at(preview + H), normal, ahead, 2);
      this.last[hand] = q;
      const lag = (this.lag[hand] ??= [0, 0, 0, 0, 0, 0, 0]);
      const measured = body.joints?.[hand];
      if (measured && w > 0.5 && t < 0) {
        for (let j = 0; j < 7; j++) lag[j] = clamp(lag[j] + ((q[j] - measured[j]) * dt) / LAG_TIME, -LAG_MAX, LAG_MAX);
      }
      PALM_JOINTS.forEach((name, j) => {
        const key = `a_${name}_${hand}`;
        const rate = clamp((next[j] - ahead[j]) / H, -30, 30);
        const goal = ahead[j] + lag[j] + (ff[key] ?? 0) * rate;
        targets[key] = (targets[key] ?? q[j]) * (1 - w) + goal * w;
      });
    }
  }
}
