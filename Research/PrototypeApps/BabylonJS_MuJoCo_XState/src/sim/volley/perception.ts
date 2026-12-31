/**
 * Ciò che un pallavolista vede e prevede: compagni e avversari (dove sono, dove stanno andando), il
 * pallone (dove sarà, quando) e la rete (se il pallone passa, la tocca o resta di qua). Funzioni pure.
 */
import { descendingRootTime } from '../../controller/intercept';
import { minTravelTime, type MotionLimits, type PlanarVector } from '../../locomotion/planarMotion';
import type { Vec3 } from '../../physics/engine';
import { BALL_RADIUS, COURT, NET, sideOfX, sideSign, type Side } from '../court';

export interface PlayerView {
  id: number;
  side: Side;
  x: number;
  y: number;
  vx: number;
  vy: number;
  airborne: boolean;
}

/** `clears`: passa sopra il nastro; `net`: tocca la maglia; `under`: passa sotto; `none`: non arriva alla rete. */
export type NetOutcome = 'none' | 'clears' | 'net' | 'under' | 'outside';

export interface BallForecast {
  p: Vec3;
  v: Vec3;
  apex: { time: number; x: number; y: number; z: number };
  net: { outcome: NetOutcome; time: number; z: number };
  /** Metà campo in cui il pallone si giocherà, tenuto conto della rete. */
  side: Side;
  landing: { time: number; x: number; y: number; inside: boolean };
}

export interface GameState {
  time: number;
  ball: BallForecast;
  players: readonly PlayerView[];
  possession: Side | null;
  touches: number;
  lastToucher: number | null;
  netHeight: number;
}

/** Quanto la maglia restituisce della velocità orizzontale: rimbalzo morbido verso il proprio campo. */
export const NET_REBOUND = 0.25;

/** Istante e punto in cui il pallone scende alla quota `height` (volo balistico), o null. */
export function ballAt(p: Vec3, v: Vec3, height: number, g: number): { time: number; x: number; y: number } | null {
  const t = descendingRootTime(p.z, v.z, height, g);
  return Number.isFinite(t) ? { time: t, x: p.x + v.x * t, y: p.y + v.y * t } : null;
}

export function forecastBall(p: Vec3, v: Vec3, netHeight: number, g: number): BallForecast {
  const up = Math.max(0, v.z / g);
  const apex = { time: up, x: p.x + v.x * up, y: p.y + v.y * up, z: p.z + (v.z > 0 ? (v.z * v.z) / (2 * g) : 0) };
  const floor = descendingRootTime(p.z, v.z, BALL_RADIUS, g);
  const ground = Number.isFinite(floor) ? floor : 0;
  const crossing = v.x !== 0 ? -p.x / v.x : -1;
  const net: BallForecast['net'] = { outcome: 'none', time: Infinity, z: 0 };
  if (crossing > 0 && crossing < ground) {
    net.time = crossing;
    net.z = p.z + v.z * crossing - (g * crossing * crossing) / 2;
    if (Math.abs(p.y + v.y * crossing) > COURT.halfWidth - BALL_RADIUS) net.outcome = 'outside';
    else if (net.z > netHeight + BALL_RADIUS) net.outcome = 'clears';
    else net.outcome = net.z > netHeight - NET.depth ? 'net' : 'under';
  }
  const from = sideOfX(p.x);
  const side = net.outcome === 'clears' || net.outcome === 'under' ? ((1 - from) as Side) : from;
  let x = p.x + v.x * ground;
  if (net.outcome === 'net') x = -NET_REBOUND * v.x * (ground - net.time);
  const y = p.y + v.y * ground;
  const inside = Math.abs(x) <= COURT.halfLength + BALL_RADIUS / 2 && Math.abs(y) <= COURT.halfWidth + BALL_RADIUS / 2;
  return { p, v, apex, net, side, landing: { time: ground, x, y, inside } };
}

/** Distanza dalla rete, positiva nella propria metà campo. */
export const depthOf = (at: { x: number }, side: Side) => sideSign(side) * at.x;

/** Posizione attesa fra `t` secondi proseguendo col moto attuale (orizzonte breve). */
export function predictPlayer(p: PlayerView, t: number): PlanarVector {
  const k = Math.min(t, 0.5);
  return { x: p.x + p.vx * k, y: p.y + p.vy * k };
}

export const timeToReach = (p: PlayerView, to: PlanarVector, limits: MotionLimits) =>
  minTravelTime(Math.hypot(to.x - p.x, to.y - p.y), limits);

export const teamOf = (state: GameState, side: Side) => state.players.filter((p) => p.side === side);
