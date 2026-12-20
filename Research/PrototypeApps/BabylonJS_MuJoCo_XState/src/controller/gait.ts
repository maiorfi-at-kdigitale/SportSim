/**
 * Geometria e IK delle gambe (athlete.xml) e contratto dei riferimenti di gambe e bacino. Il passo
 * (appoggi ancorati nel mondo, cadenza, andature) è in `stepping.ts` e `locomotionState.ts`.
 */
export const THIGH = 0.4;
export const SHIN = 0.42;
export const ANKLE_HEIGHT = 0.08;
/** Quota del giunto d'anca con root_z = 0. */
export const HIP_HEIGHT0 = 0.9;
export interface LegTargets {
  /** Flessione d'anca [rad]. */
  hip: number;
  knee: number;
  /** Flessione della caviglia [rad]. */
  ankle: number;
  /** Abduzione d'anca (positiva = verso l'esterno) [rad]. */
  abd: number;
  /** Rotazione d'anca attorno all'asse della coscia [rad]. */
  rot: number;
  /** Inversione della caviglia (tiene la suola parallela al suolo) [rad]. */
  inv: number;
}

/** Semi-distanza laterale delle anche nel riferimento del bacino (athlete.xml: coscia a ±0,09 m). */
export const HIP_HALF_WIDTH = 0.09;
/**
 * IK della gamba sinistra: angoli (flessione, abduzione, ginocchio) che portano la caviglia in
 * (x, y, z) rispetto al giunto d'anca, nel riferimento del bacino, con rotazione d'anca `rot` data.
 * Catena di athlete.xml: flessione (asse -Y) → abduzione (X) → rotazione (Z) → ginocchio (Y).
 * La gamba destra è speculare: si risolve con (x, -y, z) e gli stessi angoli.
 */
export function legIK(x: number, y: number, z: number, rot = 0): { hip: number; abd: number; knee: number } {
  const r0 = Math.hypot(x, y, z) || 1e-9;
  const L = Math.min(Math.max(r0, 0.3), THIGH + SHIN - 1e-6);
  const X = (x * L) / r0;
  const Y = (y * L) / r0;
  const Z = (z * L) / r0;
  const cosK = (L * L - THIGH * THIGH - SHIN * SHIN) / (2 * THIGH * SHIN);
  const knee = Math.acos(Math.min(1, Math.max(-1, cosK)));
  // Caviglia nel riferimento della coscia (ginocchio flesso: tibia all'indietro), poi rotazione d'anca.
  const vx0 = -SHIN * Math.sin(knee);
  const vz = -THIGH - SHIN * Math.cos(knee);
  const vx = vx0 * Math.cos(rot);
  const vy = vx0 * Math.sin(rot);
  // Abduzione: vy·cos a - vz·sin a = Y.
  const R = Math.hypot(vy, vz);
  const abd = Math.asin(Math.min(1, Math.max(-1, Y / R))) - Math.atan2(vy, -vz);
  const w = vy * Math.sin(abd) + vz * Math.cos(abd);
  // Flessione: rotazione nel piano x-z che porta (vx, w) su (X, Z).
  let hip = Math.atan2(Z, X) - Math.atan2(w, vx);
  if (hip > Math.PI) hip -= 2 * Math.PI;
  if (hip <= -Math.PI) hip += 2 * Math.PI;
  return { hip, abd, knee };
}

/** Cinematica diretta della caviglia sinistra rispetto all'anca (catena di athlete.xml; destra speculare). */
export function legFK(hip: number, abd: number, rot: number, knee: number): [number, number, number] {
  let v = [-SHIN * Math.sin(knee), 0, -SHIN * Math.cos(knee) - THIGH];
  v = [v[0] * Math.cos(rot) - v[1] * Math.sin(rot), v[0] * Math.sin(rot) + v[1] * Math.cos(rot), v[2]];
  v = [v[0], v[1] * Math.cos(abd) - v[2] * Math.sin(abd), v[1] * Math.sin(abd) + v[2] * Math.cos(abd)];
  return [v[0] * Math.cos(hip) - v[2] * Math.sin(hip), v[1], v[0] * Math.sin(hip) + v[2] * Math.cos(hip)];
}

export interface GaitTargets {
  left: LegTargets;
  right: LegTargets;
  /** Riferimento per lo slide verticale del bacino (root_z) [m]. */
  rootZ: number;
  rootZVel: number;
  /** Piedi in appoggio: 'both' (doppio appoggio), 'sx', 'dx' oppure null in volo (entrambi staccati). */
  support: 'sx' | 'dx' | 'both' | null;
  /** Avanzamento dell'appoggio singolo in [0, 1] (0 = atterraggio), null in doppio appoggio o in volo. */
  stanceProgress: number | null;
  /** Fase di volo (0 se in volo), null in appoggio. */
  flightProgress: number | null;
  /** Fase della falcata (2 passi) in [0, 1): 0 = atterraggio del piede sinistro. */
  stridePhase: number;
}

/** Distanza anca-caviglia per una flessione di ginocchio `knee` [rad]. */
export function legLength(knee: number): number {
  return Math.sqrt(THIGH * THIGH + SHIN * SHIN + 2 * THIGH * SHIN * Math.cos(knee));
}

/** Gamba tesa verso il suolo con la caviglia sotto l'anca, a distanza verticale `d` anca-caviglia. */
export function legUnderHip(d: number): { hip: number; knee: number } {
  const dd = Math.min(Math.max(d, 0.3), THIGH + SHIN - 1e-6);
  const cosK = (dd * dd - THIGH * THIGH - SHIN * SHIN) / (2 * THIGH * SHIN);
  const knee = Math.acos(Math.min(1, Math.max(-1, cosK)));
  return { hip: Math.atan2(SHIN * Math.sin(knee), THIGH + SHIN * Math.cos(knee)), knee };
}

export function legVerticalExtent(l: LegTargets): number {
  return THIGH * Math.cos(l.hip) + SHIN * Math.cos(l.hip - l.knee) + ANKLE_HEIGHT;
}
