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

/** Raggio iniziale del cerchio di schieramento, estratto a ogni nuovo lancio [m]. */
export const drawRadius = (rng: Rng) => 5 + rng();

/** Semiapertura dell'arco di ogni squadra attorno all'asse lungo del campo [rad]. */
const ARC = (50 * Math.PI) / 180;
export const SETTER_DEPTH = 1;

/**
 * Posti di una squadra sul cerchio centrato al centro del campo. Con almeno 3 uomini il primo è
 * l'alzatore: vicino al centro, a 1 m dalla rete, spalle alla rete.
 */
export function sideSlots(n: number, side: Side, radius: number): PlanarPose[] {
  const s = sideSign(side);
  const axis = side === 0 ? Math.PI : 0;
  const setter = n >= 3;
  const onArc = setter ? n - 1 : n;
  const out: PlanarPose[] = setter ? [{ x: s * SETTER_DEPTH, y: 0, yaw: axis }] : [];
  for (let i = 0; i < onArc; i++) {
    const theta = axis + (onArc === 1 ? 0 : ARC * ((2 * i) / (onArc - 1) - 1));
    out.push({ x: radius * Math.cos(theta), y: radius * Math.sin(theta), yaw: wrapAngle(theta + Math.PI) });
  }
  return out;
}

export const SET_APEX = { mean: 3.5, sigma: 1 / 6, min: 3, max: 4 } as const;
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

/** Alzata: apice gaussiano in [3, 4] m sopra un punto del rettangolo rete × profondità gaussiana × linee laterali. */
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
export function launchOverNet(from: Vec3, target: PlanarVector, netHeight: number, g: number, maxSpeed: number, minTime = 0): { v: Vec3; time: number } {
  const dx = target.x - from.x;
  const dy = target.y - from.y;
  const d = Math.hypot(dx, dy);
  const f = clampValue(-from.x / dx, 0.02, 0.98);
  const clear = netHeight + BALL_RADIUS + NET_MARGIN;
  const missing = clear - from.z - (BALL_RADIUS - from.z) * f;
  const needed = missing > 0 ? Math.sqrt((2 * missing) / (g * f * (1 - f))) : 0;
  const time = Math.max(needed, d / maxSpeed, minTime);
  return { v: { x: dx / time, y: dy / time, z: (BALL_RADIUS - from.z) / time + (g * time) / 2 }, time };
}

/** Errore di esecuzione della schiacciata: angoli (orizzontale e verticale) e modulo gaussiani. */
export const SPIKE_ERROR = { azimuth: (2 * Math.PI) / 180, elevation: (2.5 * Math.PI) / 180, speed: 0.04 } as const;

export function perturb(v: Vec3, rng: Rng): Vec3 {
  const az = Math.atan2(v.y, v.x) + SPIKE_ERROR.azimuth * gaussian(rng);
  const el = Math.atan2(v.z, Math.hypot(v.x, v.y)) + SPIKE_ERROR.elevation * gaussian(rng);
  const s = Math.hypot(v.x, v.y, v.z) * (1 + SPIKE_ERROR.speed * gaussian(rng));
  return { x: s * Math.cos(el) * Math.cos(az), y: s * Math.cos(el) * Math.sin(az), z: s * Math.sin(el) };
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
): PlanarVector {
  const scored: { x: number; y: number; score: number }[] = [];
  for (let depth = 1; depth <= COURT.halfLength - 0.6; depth += 0.7) {
    for (let y = -COURT.halfWidth + 0.5; y <= COURT.halfWidth - 0.5; y += 0.8) {
      const target = { x: sideSign(side) * depth, y };
      const { time } = launchOverNet(from, target, netHeight, g, maxSpeed);
      const free = Math.min(6, ...defenders.map((p) => Math.hypot(p.x - target.x, p.y - target.y)));
      scored.push({ ...target, score: free - 3 * time });
    }
  }
  scored.sort((a, b) => b.score - a.score);
  const pick = scored[Math.floor((scored.length / 3) * rng() ** 1.5)];
  return { x: pick.x, y: pick.y };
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
