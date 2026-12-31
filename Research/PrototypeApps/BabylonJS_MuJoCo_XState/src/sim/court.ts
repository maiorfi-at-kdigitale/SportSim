import { wrapAngle, type PlanarPose, type PlanarVector } from '../locomotion/planarMotion';
import type { Vec3 } from '../physics/engine';
import { gaussian } from '../controller/spike';
import type { Rng } from './passing';

/**
 * Campo, rete e traiettorie della partita (funzioni pure). Misure FIVB, Regole 2025-2028, regole 1 e 2.
 * Mondo Z-up: la rete sta nel piano x = 0, la metà campo A in x < 0 e la B in x > 0.
 */
export const COURT = { halfLength: 9, halfWidth: 4.5, attackLine: 3, lineWidth: 0.05 } as const;
export const NET = {
  width: 9.5,
  depth: 1,
  mesh: 0.1,
  antennaLength: 1.8,
  antennaAbove: 0.8,
  antennaRadius: 0.005,
  stripe: 0.1,
  /** Pali 0,5–1 m fuori dalle linee laterali. */
  postY: 5.25,
} as const;
export const NET_HEIGHT_CM = { min: 100, max: 350, default: 240 } as const;
/** Tensione dei fili della maglia [N/m]: più alta = rete più rigida. */
export const NET_TENSION = { min: 100, max: 1000, default: 400 } as const;
export const SIDE_PLAYERS = { min: 1, max: 6, default: 3 } as const;
export const BALL_RADIUS = 0.105;

export type Side = 0 | 1;
export const sideSign = (side: Side) => (side === 0 ? -1 : 1);
export const sideOfX = (x: number): Side => (x < 0 ? 0 : 1);
export const otherSide = (side: Side): Side => (side === 0 ? 1 : 0);

export const clampValue = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));
export function normalizeSetting(value: unknown, range: { min: number; max: number }, fallback: number): number {
  const n = typeof value === 'string' && value.trim() !== '' ? Number(value) : value;
  return typeof n === 'number' && Number.isFinite(n) ? clampValue(Math.round(n), range.min, range.max) : fallback;
}

export const SETTER_DEPTH = 1;

/** Posti di seconda linea (distanza dalla rete, ascissa laterale) che coprono in modo uniforme 3–9 m × 9 m. */
const BACK_ROW: readonly (readonly (readonly [number, number])[])[] = [
  [],
  [[6, 0]],
  [[6, -2.25], [6, 2.25]],
  [[4.5, -2.25], [4.5, 2.25], [7.5, 0]],
  [[4.5, -2.25], [4.5, 2.25], [7.5, -2.25], [7.5, 2.25]],
  [[4.5, -3], [4.5, 0], [4.5, 3], [7.5, -2.25], [7.5, 2.25]],
  [[4.5, -3], [4.5, 0], [4.5, 3], [7.5, -3], [7.5, 0], [7.5, 3]],
];

/**
 * Posti di una squadra, rivolti verso la rete. Con almeno 3 uomini il primo è l'alzatore: vicino al
 * centro, a 1 m dalla rete, spalle alla rete. Gli altri si dividono la seconda linea.
 */
export function sideSlots(n: number, side: Side): PlanarPose[] {
  const s = sideSign(side);
  const toNet = side === 0 ? 0 : Math.PI;
  const setter = n >= 3;
  const out: PlanarPose[] = setter ? [{ x: s * SETTER_DEPTH, y: 0, yaw: wrapAngle(toNet + Math.PI) }] : [];
  for (const [depth, y] of BACK_ROW[setter ? n - 1 : n]) out.push({ x: s * depth, y, yaw: toNet });
  return out;
}

export const SET_APEX = { mean: 5.5, sigma: 0.25, min: 5, max: 6 } as const;
/** Quota d'impatto della schiacciata alla massima elevazione [m]. */
export const SPIKE_CONTACT_HEIGHT = 3.5;
export const SET_DEPTH = { mean: 2, sigma: 2 / 3, min: 0, max: 4 } as const;
/** Distanza minima dalla rete del punto di alzata (il pallone non deve toccarla). */
const SET_MIN_X = 0.45;

export interface SetPlan {
  /** Proiezione a terra del punto più alto dell'alzata. */
  x: number;
  y: number;
  apex: number;
  /** Profondità del rettangolo estratta [m]. */
  depth: number;
}

/** Alzata: apice gaussiano alto (`SET_APEX`) sopra un punto del rettangolo rete × profondità gaussiana × linee laterali. */
export function drawSet(side: Side, rng: Rng): SetPlan {
  const depth = clampValue(SET_DEPTH.mean + SET_DEPTH.sigma * gaussian(rng), SET_DEPTH.min, SET_DEPTH.max);
  const apex = clampValue(SET_APEX.mean + SET_APEX.sigma * gaussian(rng), SET_APEX.min, SET_APEX.max);
  const x = sideSign(side) * Math.max(SET_MIN_X, rng() * depth);
  const y = (2 * rng() - 1) * (COURT.halfWidth - 0.25);
  return { x, y, apex, depth };
}

/** Velocità da `from` che porta il punto più alto del volo sopra `to`, alla quota `apex`. */
export function launchToApex(from: Vec3, to: PlanarVector, apex: number, g: number): Vec3 {
  const rise = Math.max(0.05, apex - from.z);
  const t = Math.sqrt((2 * rise) / g);
  return { x: (to.x - from.x) / t, y: (to.y - from.y) / t, z: g * t };
}

/** Velocità da `from` che, salendo fino ad `apex`, scende alla quota `z` sopra `to`; e la durata del volo. */
export function launchToCatch(from: Vec3, to: PlanarVector, apex: number, z: number, g: number): { v: Vec3; time: number } {
  const top = Math.max(apex, from.z + 0.1, z + 0.1);
  const up = Math.sqrt((2 * (top - from.z)) / g);
  const time = up + Math.sqrt((2 * (top - z)) / g);
  return { v: { x: (to.x - from.x) / time, y: (to.y - from.y) / time, z: g * up }, time };
}

/** Margine sopra il nastro richiesto al centro del pallone, oltre il raggio [m]. */
const NET_MARGIN = 0.12;

/**
 * Velocità che fa cadere il pallone in `target` (quota del suo raggio) nella metà campo opposta
 * scavalcando la rete, con la massima velocità orizzontale consentita da `maxSpeed` e `minTime`.
 */
export function launchOverNet(from: Vec3, target: PlanarVector, netHeight: number, g: number, maxSpeed: number, minTime = 0, margin = NET_MARGIN): { v: Vec3; time: number } {
  const dx = target.x - from.x;
  const dy = target.y - from.y;
  const d = Math.hypot(dx, dy);
  const f = clampValue(-from.x / dx, 0.02, 0.98);
  const clear = netHeight + BALL_RADIUS + margin;
  const missing = clear - from.z - (BALL_RADIUS - from.z) * f;
  const needed = missing > 0 ? Math.sqrt((2 * missing) / (g * f * (1 - f))) : 0;
  const time = Math.max(needed, d / maxSpeed, minTime);
  return { v: { x: dx / time, y: dy / time, z: (BALL_RADIUS - from.z) / time + (g * time) / 2 }, time };
}

/** Limiti dei tiri che il braccio sa eseguire: profondità, margine laterale, angolo e franco sul nastro. */
export interface AttackShape {
  minDepth?: number;
  sideMargin?: number;
  maxAngle?: number;
  margin?: number;
}

/**
 * Bersaglio a terra nella metà campo `side` più difficile da difendere: lontano dai difensori e
 * raggiunto presto. Si estrae fra il terzo migliore dei punti, con preferenza per i primi: la
 * precisione non è perfetta e la difesa ha qualche possibilità.
 */
export function chooseAttackTarget(
  from: Vec3,
  side: Side,
  defenders: readonly PlanarVector[],
  netHeight: number,
  g: number,
  maxSpeed: number,
  rng: Rng,
  shape: AttackShape = {},
): PlanarVector {
  const { minDepth = 1, sideMargin = 1, maxAngle = Math.PI, margin } = shape;
  const scored: { x: number; y: number; score: number }[] = [];
  for (let depth = minDepth; depth <= COURT.halfLength - 0.6; depth += 0.7) {
    // Mai rasente le linee laterali: l'urto reale non è mai esatto.
    for (let y = -COURT.halfWidth + sideMargin; y <= COURT.halfWidth - sideMargin; y += 0.8) {
      const target = { x: sideSign(side) * depth, y };
      if (Math.abs(Math.atan2(y - from.y, Math.abs(target.x - from.x))) > maxAngle) continue;
      const { time } = launchOverNet(from, target, netHeight, g, maxSpeed, 0, margin);
      const free = Math.min(6, ...defenders.map((p) => Math.hypot(p.x - target.x, p.y - target.y)));
      scored.push({ ...target, score: free - 3 * time });
    }
  }
  // Dall'estremità della rete nessun punto è entro l'angolo: si attacca in diagonale verso il centro.
  if (!scored.length) return { x: sideSign(side) * 5, y: from.y - Math.sign(from.y) * Math.abs(from.x - sideSign(side) * 5) * Math.tan(maxAngle) };
  scored.sort((a, b) => b.score - a.score);
  const pick = scored[Math.floor((scored.length / 3) * rng() ** 1.5)];
  return { x: pick.x, y: pick.y };
}

/**
 * Lettura della rincorsa. Il pallone passa in media a `bias + side·y + turn·rotazione` di lato (regressione
 * sulle schiacciate simulate); i difensori si dispongono a `gap` l'uno dall'altro attorno a quel punto, a
 * profondità alterne [m].
 */
export const DEFENCE_READ = { bias: 1.2, side: 0.5, turn: 4.2, depthShift: 0.3, gap: 2.4, depth: 4, deep: 5.2 } as const;

/**
 * Dove aspettare una schiacciata prima che parta, con ciò che si vede: il punto in cui scende l'alzata
 * (`contact`) e la rotazione del busto dello schiacciatore rispetto alla fronte alla rete (`turn`).
 * Ognuno guarda il punto d'impatto e tiene l'ordine laterale che ha già (`homes`), per non incrociarsi.
 */
export function readAttack(contact: PlanarVector, turn: number, side: Side, homes: readonly PlanarVector[]): PlanarPose[] {
  const s = sideSign(side);
  const r = DEFENCE_READ;
  // Riferimento del difensore: ruotando il campo di 180° la previsione resta la stessa.
  const centre = s * (r.bias + r.side * s * contact.y + r.depthShift * s * contact.x + r.turn * turn);
  const n = homes.length;
  const half = (r.gap * (n - 1)) / 2;
  const limit = COURT.halfWidth - 0.5;
  const middle = clampValue(centre, -Math.max(0, limit - half), Math.max(0, limit - half));
  const order = homes.map((_, i) => i).sort((a, b) => s * (homes[a].y - homes[b].y));
  const out: PlanarPose[] = new Array(n);
  order.forEach((i, k) => {
    const depth = k % 2 === 1 ? r.deep : r.depth;
    const at = { x: s * depth, y: clampValue(middle + s * (k * r.gap - half), -limit, limit) };
    out[i] = { ...at, yaw: wrapAngle(Math.atan2(contact.y - at.y, contact.x - at.x)) };
  });
  return out;
}

/** Il punto a terra è dentro il campo (la linea è dentro). */
export const insideCourt = (p: PlanarVector) =>
  Math.abs(p.x) <= COURT.halfLength + BALL_RADIUS / 2 && Math.abs(p.y) <= COURT.halfWidth + BALL_RADIUS / 2;

/** Il pallone tocca una delle due antenne. */
export function touchesAntenna(p: Vec3, netHeight: number, radius = BALL_RADIUS): boolean {
  const bottom = netHeight - NET.depth;
  const top = netHeight + NET.antennaAbove;
  const dz = p.z - clampValue(p.z, bottom, top);
  return Math.hypot(p.x, Math.abs(p.y) - COURT.halfWidth, dz) <= radius + NET.antennaRadius;
}
