/**
 * Le decisioni di un pallavolista, espresse come azioni sullo stato di gioco percepito: chi gioca il
 * prossimo pallone e come, dove alzare, chi attacca, dove aspettare l'attacco avversario. Funzioni pure.
 */
import { gaussian } from '../../controller/spike';
import { wrapAngle, type MotionLimits, type PlanarPose, type PlanarVector } from '../../locomotion/planarMotion';
import type { Vec3 } from '../../physics/engine';
import { COURT, SETTER_DEPTH, clampValue, sideSign, type Side } from '../court';
import type { Rng } from '../passing';
import { depthOf, teamOf, timeToReach, type GameState, type PlayerView } from './perception';

/** Fase di gioco di una squadra. */
export type TeamPhase = 'reception' | 'setting' | 'attack' | 'defence' | 'cover';

/** Azione assegnata a un uomo. `spot`: dove stare; il fondamentale lo esegue il coordinatore. */
export type Action =
  | { kind: 'receive'; technique: 'bagher' | 'palleggio' }
  | { kind: 'set'; technique: 'bagher' | 'palleggio' }
  | { kind: 'attack' }
  | { kind: 'freeBall'; technique: 'bagher' | 'palleggio' }
  | { kind: 'defend'; spot: PlanarPose }
  | { kind: 'cover'; spot: PlanarPose }
  | { kind: 'base'; spot: PlanarPose };

export function teamPhase(state: GameState, side: Side): TeamPhase {
  if (state.ball.side !== side) return 'defence';
  if (state.ball.net.outcome === 'net') return 'cover';
  const touches = state.possession === side ? state.touches : 0;
  return touches === 0 ? 'reception' : touches === 1 ? 'setting' : 'attack';
}

/** Palleggio se il pallone scende alto e quasi in verticale («a campanile»), altrimenti bagher. */
export function receptionTechnique(state: GameState): 'bagher' | 'palleggio' {
  const { apex, v } = state.ball;
  return apex.z > 3.4 && Math.hypot(v.x, v.y) < 0.22 * Math.sqrt(19.62 * Math.max(0, apex.z - 2)) ? 'palleggio' : 'bagher';
}

/** L'uomo che arriva prima sul pallone; chi ha appena toccato è escluso, `preferred` ha la precedenza. */
export function chooseReceiver(state: GameState, side: Side, at: PlanarVector, time: number, limits: MotionLimits, preferred?: number | null): PlayerView | null {
  const mates = teamOf(state, side).filter((p) => state.possession !== side || p.id !== state.lastToucher);
  const first = mates.find((p) => p.id === preferred);
  if (first && timeToReach(first, at, limits) <= time) return first;
  return mates.reduce<PlayerView | null>((best, p) => (!best || timeToReach(p, at, limits) < timeToReach(best, at, limits) ? p : best), null);
}

/** Alza l'alzatore di ruolo (il primo, con almeno tre uomini); se ha ricevuto lui, il più vicino alla rete. */
export function chooseSetter(state: GameState, side: Side, receiver: number): number | null {
  const mates = teamOf(state, side);
  if (mates.length < 2) return null;
  if (mates.length >= 3 && mates[0].id !== receiver) return mates[0].id;
  return mates.filter((p) => p.id !== receiver).sort((a, b) => depthOf(a, side) - depthOf(b, side))[0].id;
}

/**
 * Possibili attaccanti, dal migliore: chi non sta alzando, parte dietro la linea d'attacco (circa 4 m,
 * così ha rincorsa) ed è vicino all'alzatore di lato.
 */
export function rankAttackers(state: GameState, side: Side, setter: number, setterAt: PlanarVector): number[] {
  const cost = (p: PlayerView) =>
    Math.abs(depthOf(p, side) - 4) + 0.8 * Math.abs(p.y - setterAt.y) + (depthOf(p, side) < COURT.attackLine ? 3 : 0);
  return teamOf(state, side)
    .filter((p) => p.id !== setter)
    .sort((a, b) => cost(a) - cost(b))
    .map((p) => p.id);
}

/** Punto verso cui il ricevitore indirizza il pallone: la posizione dell'alzatore, a un metro dalla rete. */
export function passTarget(side: Side, setter: PlayerView): PlanarVector {
  const s = sideSign(side);
  return { x: s * clampValue(depthOf(setter, side), SETTER_DEPTH, 2), y: clampValue(setter.y, -1.5, 1.5) };
}

export const SET_APEX = { mean: 3.5, sigma: 0.12, min: 3.35, max: 3.75 } as const;
/** Distanza fra lo schiacciatore e la verticale dell'apice, verso la rete [m]. */
export const SET_AHEAD = { mean: 1.5, sigma: 0.5, min: 0, max: 3 } as const;
/** Rettangolo in cui cade la verticale dell'apice: entro i 3 m, abbastanza lontano da non finire in rete. */
// `far` sta sotto i 3 m per assorbire l'errore di esecuzione del palleggio.
export const SET_ZONE = { near: 1.2, far: 2.6, halfWidth: COURT.halfWidth - 0.8, reach: 1.2 } as const;
/** Il punto d'impatto non scende sotto questa distanza dalla rete: lo schiacciatore atterra senza toccarla [m]. */
export const SPIKE_MIN_DEPTH = 1.5;
/** Spinta orizzontale massima che la presa del palleggio regge [m/s]. */
export const SET_MAX_SPEED = 3.8;

export interface SetDecision {
  /** Verticale dell'apice e sua quota. */
  apex: Vec3;
  ahead: number;
  /** Punto in cui l'alzata scende alla quota d'impatto. */
  contact: Vec3;
  /** Velocità del pallone al rilascio dalle mani dell'alzatore. */
  velocity: Vec3;
}

/**
 * Alzata: una campana con apice medio a 3,5 m, la cui verticale cade entro i 3 m dalla rete nel campo
 * di chi schiaccia, davanti a lui di `ahead` metri.
 */
export function planSet(side: Side, release: Vec3, attacker: PlanarVector, contactHeight: number, g: number, rng: Rng): SetDecision {
  const s = sideSign(side);
  const top = Math.max(release.z + 0.2, contactHeight + 0.2, clampValue(SET_APEX.mean + SET_APEX.sigma * gaussian(rng), SET_APEX.min, SET_APEX.max));
  const ahead = clampValue(SET_AHEAD.mean + SET_AHEAD.sigma * gaussian(rng), SET_AHEAD.min, SET_AHEAD.max);
  const up = Math.sqrt((2 * (top - release.z)) / g);
  const down = Math.sqrt((2 * (top - contactHeight)) / g);
  // Dopo l'apice il pallone prosegue: l'impatto (apice + deriva) deve restare lontano dalla rete.
  const k = down / up;
  const least = (SPIKE_MIN_DEPTH + depthOf(release, side) * k) / (1 + k);
  const depth = clampValue(Math.max(depthOf(attacker, side) - ahead, least), SET_ZONE.near, SET_ZONE.far);
  const y = clampValue(clampValue(attacker.y, release.y - SET_ZONE.reach, release.y + SET_ZONE.reach), -SET_ZONE.halfWidth, SET_ZONE.halfWidth);
  const reach = Math.min(1, (SET_MAX_SPEED * up) / Math.max(1e-6, Math.hypot(s * depth - release.x, y - release.y)));
  const apex = { x: release.x + (s * depth - release.x) * reach, y: release.y + (y - release.y) * reach, z: top };
  const velocity = { x: (apex.x - release.x) / up, y: (apex.y - release.y) / up, z: g * up };
  const contact = { x: apex.x + velocity.x * down, y: apex.y + velocity.y * down, z: contactHeight };
  return { apex, ahead, contact, velocity };
}

/**
 * Lettura della rincorsa: con il punto in cui scende l'alzata e il busto dello schiacciatore i difensori
 * prevedono la zona del colpo e si dispongono affiancati a profondità alterne, tenendo il proprio ordine.
 */
export const DEFENCE_READ = { gap: 2.4, depth: 4, deep: 6 } as const;

export function readAttack(contact: PlanarVector, yaw: number, side: Side, homes: readonly PlanarVector[]): PlanarPose[] {
  const s = sideSign(side);
  const r = DEFENCE_READ;
  const n = homes.length;
  const half = (r.gap * (n - 1)) / 2;
  const limit = COURT.halfWidth - 0.5;
  const middle = Math.max(0, limit - half);
  // Prosecuzione della direzione del busto fino alla profondità di difesa.
  const along = Math.abs(s * r.depth - contact.x);
  const centre = clampValue(contact.y + s * along * Math.tan(clampValue(wrapAngle(yaw - (s > 0 ? 0 : Math.PI)), -0.6, 0.6)), -middle, middle);
  const order = homes.map((_, i) => i).sort((a, b) => homes[a].y - homes[b].y);
  const out: PlanarPose[] = new Array(n);
  order.forEach((i, k) => {
    const at = { x: s * (k % 2 === 1 ? r.deep : r.depth), y: clampValue(centre + k * r.gap - half, -limit, limit) };
    out[i] = { ...at, yaw: wrapAngle(Math.atan2(contact.y - at.y, contact.x - at.x)) };
  });
  return out;
}

/** Copertura del proprio attacco (o di un pallone in rete): due passi dietro e ai lati del punto di gioco. */
export function coverSpots(at: PlanarVector, side: Side, count: number): PlanarPose[] {
  const s = sideSign(side);
  return Array.from({ length: count }, (_, i) => {
    const lane = (i % 2 === 0 ? 1 : -1) * (1.5 + 0.7 * Math.floor(i / 2));
    const x = s * clampValue(depthOf(at, side) + 1.2 + 0.8 * Math.floor(i / 2), 1, COURT.halfLength - 1);
    const y = clampValue(at.y + lane, -COURT.halfWidth + 0.5, COURT.halfWidth - 0.5);
    return { x, y, yaw: wrapAngle(Math.atan2(at.y - y, at.x - x)) };
  });
}
