import type { PlanarVector } from '../locomotion/planarMotion';

/**
 * Regole di squadra per passaggi e ricezione (funzioni pure, deterministiche a parità di RNG).
 *
 * Due concetti distinti:
 * - **destinatario**: estratto a caso a ogni rilancio fra TUTTI gli uomini, lanciatore incluso; il
 *   rilancio è diretto verso il suo punto di ricezione;
 * - **ricevitore** (intercettore): l'unico uomo che interviene sulla palla in volo, cioè il più vicino
 *   al punto di ricaduta stimato. Di norma coincide con il destinatario, ma non se il rilancio devia
 *   (deriva casuale, urti) o se la formazione è cambiata nel frattempo.
 */

/** Generatore pseudo-casuale uniforme in [0, 1). */
export type Rng = () => number;

/** Generatore mulberry32 (32 bit, riproducibile a parità di seme). */
export function mulberry32(seed: number): Rng {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/**
 * Destinatario del rilancio: estrazione uniforme fra tutte le identità (lanciatore incluso).
 * Un valore dell'RNG fuori da [0, 1) viene riportato nell'intervallo (niente indici fuori lista).
 */
export function pickDestination(ids: readonly number[], rng: Rng): number {
  if (!ids.length) throw new Error('Nessun uomo fra cui scegliere il destinatario');
  const u = rng();
  const k = Number.isFinite(u) ? Math.min(ids.length - 1, Math.max(0, Math.floor(u * ids.length))) : 0;
  return ids[k];
}

export interface InterceptCandidate {
  id: number;
  /** Punto ideale di ricezione corrente dell'uomo (mondo). */
  point: PlanarVector;
}

/** Due distanze entro questa soglia sono considerate pari: vince l'identità più bassa. */
export const TIE_EPSILON = 1e-9;

/**
 * Ricevitore della palla in volo: l'uomo il cui punto ideale è più vicino al punto di ricaduta
 * stimato. Spareggio deterministico: a pari distanza (entro `TIE_EPSILON`) vince l'identità più
 * bassa. Isteresi: l'eventuale ricevitore corrente resta tale finché un altro non è più vicino di
 * almeno `margin` metri (niente scambi continui quando due uomini sono quasi equidistanti).
 * Restituisce null se non ci sono candidati o il punto non è finito.
 */
export function selectInterceptor(
  candidates: readonly InterceptCandidate[],
  catchPoint: PlanarVector,
  current: number | null = null,
  margin = 0,
): number | null {
  if (!candidates.length || !Number.isFinite(catchPoint.x) || !Number.isFinite(catchPoint.y)) return null;
  let best: InterceptCandidate | null = null;
  let bestD = Infinity;
  let currentD = Infinity;
  for (const c of candidates) {
    const d = Math.hypot(c.point.x - catchPoint.x, c.point.y - catchPoint.y);
    if (!Number.isFinite(d)) continue;
    if (c.id === current) currentD = d;
    if (best === null || d < bestD - TIE_EPSILON || (Math.abs(d - bestD) <= TIE_EPSILON && c.id < best.id)) {
      best = c;
      bestD = d;
    }
  }
  if (best === null) return null;
  if (current !== null && Number.isFinite(currentD) && best.id !== current && bestD > currentD - margin) return current;
  return best.id;
}
