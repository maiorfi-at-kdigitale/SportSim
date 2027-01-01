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
  | { kind: 'prepare'; spot: PlanarPose }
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

/** Possibili attaccanti, dal migliore: chi non sta alzando ed è più vicino a dove comincia la rincorsa. */
export function rankAttackers(state: GameState, side: Side, setter: number, call: SetCall): number[] {
  const depth = call.depth + RUN_UP_ROOM[call.row];
  const y = laneY(call.lane, side);
  const cost = (p: PlayerView) => Math.hypot(depthOf(p, side) - depth, p.y - y);
  return teamOf(state, side)
    .filter((p) => p.id !== setter)
    .sort((a, b) => cost(a) - cost(b))
    .map((p) => p.id);
}

/**
 * Dove lo schiacciatore chiamato si porta mentre il compagno riceve: dietro il punto in cui l'alzata
 * scenderà (con le alzate alte ben oltre la verticale dell'apice), stimata con l'alzatore al suo posto.
 */
export function prepareSpot(side: Side, call: SetCall, setter: PlanarVector, contactHeight: number, releaseHeight: number, g: number): PlanarPose {
  const s = sideSign(side);
  const { contact } = planSet(side, { x: setter.x, y: setter.y, z: releaseHeight }, call, contactHeight, g);
  const x = s * Math.min(COURT.halfLength - 1, depthOf(contact, side) + RUN_UP_ROOM[call.row]);
  return { x, y: contact.y, yaw: side === 0 ? 0 : Math.PI };
}

/** Punto verso cui il ricevitore indirizza il pallone: la posizione dell'alzatore, a un metro dalla rete. */
export function passTarget(side: Side, setter: PlayerView): PlanarVector {
  const s = sideSign(side);
  return { x: s * clampValue(depthOf(setter, side), SETTER_DEPTH, 2), y: clampValue(setter.y, -1.5, 1.5) };
}

/** `R`: sotto rete; `P` (pipe): dalla seconda linea. */
export type SetRow = 'R' | 'P';

/** La chiamata fra alzatore e schiacciatore, decisa alla ricezione. */
export interface SetCall {
  /** 10: primo tempo; 1: alzata alta, si legge la traiettoria e poi si parte. */
  speed: number;
  /** Da −5 (estremità sinistra, guardando la rete) a 5 (estremità destra). */
  lane: number;
  row: SetRow;
  /** Distanza dalla rete del punto da cui parte la schiacciata [m]. */
  depth: number;
}

export const SET_SPEED = { min: 1, max: 10 } as const;
export const SET_LANES = 5;
export const PIPE_SHARE = 0.25;
/** Apice dell'alzata: da `slow` (velocità 1) a `overContact` sopra la quota d'impatto (velocità 10) [m]. */
export const SET_APEX = { slow: 6, overContact: 0.25 } as const;
/** Distanza dalla rete del punto d'impatto: gaussiana troncata [m]. */
export const HIT_DEPTH: Readonly<Record<SetRow, { mean: number; sigma: number; min: number; max: number }>> = {
  R: { mean: 0.5, sigma: 0.12, min: 0.3, max: 0.8 },
  P: { mean: 2, sigma: 0.15, min: 1.75, max: 2.3 },
};
/** Distanza dalla rete dello stacco di una pipe, dietro la linea dei 3 m [m]. */
export const PIPE_TAKEOFF = 3.4;
/** Scostamento laterale di un passo di posizione [m]: ±5 = 4 m dal centro. */
export const LANE_WIDTH = 0.8;
/** Oltre questa ascissa laterale il pallone non si colpisce più in campo [m]. */
export const SET_LIMIT_Y = COURT.halfWidth - 0.3;
/** Spazio fra il punto d'impatto e l'inizio della rincorsa [m]. */
const RUN_UP_ROOM: Readonly<Record<SetRow, number>> = { R: 3, P: 3.5 };

export function drawSetCall(rng: Rng): SetCall {
  const speed = SET_SPEED.min + Math.floor(rng() * (SET_SPEED.max - SET_SPEED.min + 1));
  const lane = Math.floor(rng() * (2 * SET_LANES + 1)) - SET_LANES;
  const row: SetRow = rng() < PIPE_SHARE ? 'P' : 'R';
  const d = HIT_DEPTH[row];
  return { speed, lane, row, depth: clampValue(d.mean + d.sigma * gaussian(rng), d.min, d.max) };
}

/** La destra di chi guarda la rete è −y nella metà campo A e +y nella B. */
export const laneY = (lane: number, side: Side) => sideSign(side) * lane * LANE_WIDTH;

export function setApexHeight(speed: number, contactHeight: number): number {
  const u = (speed - SET_SPEED.min) / (SET_SPEED.max - SET_SPEED.min);
  return SET_APEX.slow + (contactHeight + SET_APEX.overContact - SET_APEX.slow) * u;
}

export interface SetDecision {
  call: SetCall;
  /** Verticale dell'apice e sua quota. */
  apex: Vec3;
  /** Punto in cui l'alzata scende alla quota d'impatto. */
  contact: Vec3;
  /** Velocità del pallone al rilascio dalle mani dell'alzatore. */
  velocity: Vec3;
}

/**
 * Alzata a parabola: la velocità chiamata fissa la quota dell'apice, la posizione la sua ascissa laterale,
 * la profondità chiamata il punto d'impatto. Il pallone prosegue dopo l'apice: se scenderebbe oltre le
 * antenne, l'apice si avvicina al centro.
 */
export function planSet(side: Side, release: Vec3, call: SetCall, contactHeight: number, g: number): SetDecision {
  const s = sideSign(side);
  const top = Math.max(release.z + 0.2, setApexHeight(call.speed, contactHeight));
  const up = Math.sqrt((2 * (top - release.z)) / g);
  const down = Math.sqrt((2 * (top - contactHeight)) / g);
  const k = down / up;
  const depth = depthOf(release, side) + (call.depth - depthOf(release, side)) / (1 + k);
  const reach = (y: number) => release.y + (y - release.y) * (1 + k);
  const wanted = laneY(call.lane, side);
  const hit = reach(wanted);
  const y = Math.abs(hit) > SET_LIMIT_Y ? release.y + (Math.sign(hit) * SET_LIMIT_Y - release.y) / (1 + k) : wanted;
  const apex = { x: s * depth, y, z: top };
  const velocity = { x: (apex.x - release.x) / up, y: (apex.y - release.y) / up, z: g * up };
  const contact = { x: apex.x + velocity.x * down, y: apex.y + velocity.y * down, z: contactHeight };
  return { call, apex, contact, velocity };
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
