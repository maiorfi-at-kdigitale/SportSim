import { bodyPointToWorld, wrapAngle, type PlanarPose, type PlanarVector } from '../locomotion/planarMotion';

/**
 * Formazione circolare della squadra (funzioni pure, indipendenti da solver e renderer).
 *
 * N uomini stanno su un cerchio equispaziato la cui circonferenza vale circa `SLOT_ARC` metri per
 * uomo: raggio R = SLOT_ARC·N / (2π). Ogni uomo guarda il centro. Il primo uomo occupa il punto
 * (-R, 0) e guarda verso +X, come l'atleta della modalità singola; gli altri seguono in senso
 * antiorario.
 *
 * N = 1 è un caso degenere (un cerchio di un solo punto non ha un centro da guardare): l'unico uomo
 * resta nell'origine e guarda verso +X, cioè esattamente la posa della modalità singola.
 */

/** Arco di circonferenza per uomo [m]. */
export const SLOT_ARC = 5;
export const MIN_PLAYERS = 1;
/**
 * Massimo numero di uomini. Due limiti misurati (vedi README): ogni uomo aggiunge al modello ~30 gradi
 * di libertà attuati e un controllore completo (tick ≈ 0,63 ms in Node con 6 uomini, oltre non sta più
 * nel tempo reale nel browser); e il passaggio più lungo cresce con il diametro del cerchio (9,5 m con
 * 6 uomini), già al limite di ciò che mani e presa riescono a lanciare anche alzando il rilancio.
 */
export const MAX_PLAYERS = 6;

/**
 * Numero di uomini valido a partire da un valore qualsiasi (input dell'interfaccia): i valori non
 * numerici o non finiti restituiscono `fallback`, gli altri sono arrotondati all'intero più vicino e
 * limitati a [MIN_PLAYERS, MAX_PLAYERS].
 */
export function normalizePlayerCount(value: unknown, fallback = MIN_PLAYERS): number {
  const n = typeof value === 'string' && value.trim() !== '' ? Number(value) : value;
  if (typeof n !== 'number' || !Number.isFinite(n)) return clampCount(fallback);
  return clampCount(Math.round(n));
}

function clampCount(n: number): number {
  if (!Number.isFinite(n)) return MIN_PLAYERS;
  return Math.min(MAX_PLAYERS, Math.max(MIN_PLAYERS, Math.round(n)));
}

/** Raggio del cerchio per N uomini [m] (0 per N = 1). */
export function formationRadius(n: number): number {
  return n >= 2 ? (SLOT_ARC * n) / (2 * Math.PI) : 0;
}

/**
 * Pose bersaglio della formazione (posizione del bacino e yaw verso il centro), una per uomo,
 * nell'ordine delle identità. `n` deve essere già normalizzato.
 */
export function formationSlots(n: number, center: PlanarVector = { x: 0, y: 0 }): PlanarPose[] {
  if (!Number.isInteger(n) || n < MIN_PLAYERS) throw new Error(`Numero di uomini non valido: ${n}`);
  if (n === 1) return [{ x: center.x, y: center.y, yaw: 0 }];
  const r = formationRadius(n);
  const out: PlanarPose[] = [];
  for (let i = 0; i < n; i++) {
    const theta = Math.PI + (2 * Math.PI * i) / n;
    out.push({ x: center.x + r * Math.cos(theta), y: center.y + r * Math.sin(theta), yaw: wrapAngle(theta + Math.PI) });
  }
  return out;
}

/** Punto ideale di ricezione di un uomo fermo nella posa `slot` (offset nel riferimento del corpo). */
export function slotIdealPoint(slot: PlanarPose, idealOffset: PlanarVector): PlanarVector {
  return bodyPointToWorld(slot, idealOffset);
}
