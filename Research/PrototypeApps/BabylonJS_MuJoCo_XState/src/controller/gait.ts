import type { SimulationConfig } from '../model/config';

export const THIGH = 0.4;
export const SHIN = 0.42;
export const ANKLE_HEIGHT = 0.08;
/** Quota del giunto d'anca con root_z = 0. */
export const HIP_HEIGHT0 = 0.9;
/** Compenetrazione del piede d'appoggio nel suolo [m]: carica il piede (trasferimento del peso). */
const STANCE_PRELOAD = 0.004;
/** Distanza orizzontale caviglia-punta del piede (box in athlete.xml: 0,05 + 0,12) [m]. */
const TOE = 0.17;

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

/**
 * Moto del bacino nel suo riferimento (avanti = +x, sinistra = +y) [m/s] e velocità di yaw [rad/s].
 * Con moto nullo il passo è la corsa sul posto.
 */
export interface GaitMotion {
  vx: number;
  vy: number;
  wz: number;
}

const STILL: GaitMotion = { vx: 0, vy: 0, wz: 0 };
/** Semi-distanza laterale delle anche nel riferimento del bacino (athlete.xml: coscia a ±0,09 m). */
export const HIP_HALF_WIDTH = 0.09;
/** Limiti dello spostamento dei piedi rispetto all'anca: mezzo passo avanti/indietro, laterale [m]. */
export const MAX_FOOT_REACH = 0.3;
export const MAX_FOOT_LATERAL = 0.07;
/** Limite della rotazione d'anca usata per seguire la rotazione del bacino (athlete.xml ±0,60) [rad]. */
export const MAX_HIP_ROT = 0.5;
const clampAbd = (a: number) => Math.min(0.55, Math.max(-0.35, a));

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

export interface GaitTargets {
  left: LegTargets;
  right: LegTargets;
  /** Riferimento per lo slide verticale del bacino (root_z) [m]. */
  rootZ: number;
  rootZVel: number;
  /** Gamba in appoggio: 'sx', 'dx' oppure null durante la fase di volo (entrambi i piedi staccati). */
  support: 'sx' | 'dx' | null;
  /** Avanzamento dell'appoggio in [0, 1) (0 = atterraggio, 0,5 = punto più basso), null in volo. */
  stanceProgress: number | null;
  /** Avanzamento della fase di volo in [0, 1), null in appoggio. */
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

/** Entro i limiti di `caviglia_flex` in athlete.xml (-0,60…0,80) con margine. */
const clampAnkle = (a: number) => Math.min(0.75, Math.max(-0.55, a));

const smooth = (x: number) => {
  const u = Math.min(1, Math.max(0, x));
  return u * u * (3 - 2 * u);
};

/**
 * Corsa leggera saltellata sul posto (jogging in souplesse). Ogni passo dura 1/stepFrequency
 * ed è composto da un appoggio monopodalico (frazione `stanceFraction`) seguito da una breve
 * fase di volo in cui entrambi i piedi sono staccati: il peso passa da un piede all'altro con
 * un piccolo saltello. Riferimento del bacino:
 *  - volo: parabola balistica (accelerazione -g) con velocità di stacco v0 = g·tVolo/2;
 *  - appoggio: avvallamento sinusoidale z = -A·sin(π s), con A = v0·tAppoggio/π, così la
 *    velocità è continua all'atterraggio e allo stacco (ammortizzazione e spinta).
 * La gamba d'appoggio è risolta con IK (caviglia sotto l'anca) sulla quota del bacino; la gamba
 * libera calcia indietro il tallone e risale col ginocchio, poi si distende per atterrare.
 * Sono riferimenti cinematici per attuatori di posizione, non un controllore di equilibrio.
 */
export function gaitAt(time: number, cfg: SimulationConfig['athlete'], motion: GaitMotion = STILL): GaitTargets {
  const g = 9.81;
  const T = 1 / cfg.stepFrequency;
  const tS = cfg.stanceFraction * T;
  const tF = T - tS;
  const v0 = (g * tF) / 2;
  const dip = (v0 * tS) / Math.PI;
  // Quota d'anca all'atterraggio/stacco (gamba quasi tesa) e quota del bacino corrispondente.
  const hTouch = legLength(cfg.touchdownKnee) + ANKLE_HEIGHT;

  const steps = time / T;
  const k = Math.floor(steps);
  const tau = (steps - k) * T; // tempo dall'atterraggio del passo k
  // Passi pari: appoggio sinistro; dispari: destro.
  const supportSide: 'sx' | 'dx' = k % 2 === 0 ? 'sx' : 'dx';
  let hipZ: number;
  let hipVz: number;
  if (tau < tS) {
    const s = tau / tS;
    hipZ = hTouch - dip * Math.sin(Math.PI * s);
    hipVz = -dip * (Math.PI / tS) * Math.cos(Math.PI * s);
  } else {
    const tf = tau - tS;
    hipZ = hTouch + v0 * tf - 0.5 * g * tf * tf;
    hipVz = v0 - g * tf;
  }
  const support = tau < tS ? supportSide : null;

  // Fase normalizzata della singola gamba sulla falcata (2 passi): 0 = atterraggio.
  const legPhase = (side: 'sx' | 'dx'): number => {
    const offset = side === 'sx' ? 0 : 1;
    const u = (((steps - offset) % 2) + 2) % 2; // [0,2)
    return u * T; // tempo dall'ultimo atterraggio di questa gamba
  };

  // Posizionamento dei piedi con il bacino in moto: in appoggio il piede resta fermo nel mondo, quindi
  // nel riferimento del bacino arretra alla velocità del corpo (da +v·tS/2 a -v·tS/2) e ruota in
  // senso opposto allo yaw; in oscillazione torna avanti per l'appoggio successivo. Con v costante i
  // piedi d'appoggio non strisciano; oltre i limiti di escursione il resto è assorbito dall'attrito.
  const clampAbs = (v: number, m: number) => Math.min(m, Math.max(-m, v));
  const placement = (side: 'sx' | 'dx', u: number) => {
    const sgn = side === 'sx' ? 1 : -1;
    const yawRel = clampAbs(motion.wz * u, MAX_HIP_ROT);
    // Rotazione del punto d'appoggio attorno al centro del bacino (anca a ±HIP_HALF_WIDTH in y).
    const fx = clampAbs(motion.vx * u, MAX_FOOT_REACH) - sgn * HIP_HALF_WIDTH * Math.sin(yawRel);
    const fy = clampAbs(motion.vy * u, MAX_FOOT_LATERAL) + sgn * HIP_HALF_WIDTH * (Math.cos(yawRel) - 1);
    // Piede sinistro: rotazione d'anca = yaw relativo del piede; destro speculare (asse -Z).
    return { fx, fy: sgn * fy, rot: sgn * yawRel };
  };
  const solve = (side: 'sx' | 'dx', u: number, d: number) => {
    const pl = placement(side, u);
    // Gamba destra risolta come speculare della sinistra (y opposto, stessi angoli).
    return { ...legIK(pl.fx, pl.fy, -d, pl.rot), rot: pl.rot };
  };

  const leg = (side: 'sx' | 'dx'): LegTargets => {
    const t = legPhase(side);
    // Caviglia che mantiene la suola parallela al suolo (compensa l'inclinazione della tibia).
    const flat = (l: { hip: number; knee: number }) => l.knee - l.hip;
    if (t < tS) {
      const s = t / tS;
      // Piede piatto in appoggio, poi spinta di punta (flessione plantare) nell'ultimo tratto:
      // la gamba si accorcia di quanto si alza la caviglia ruotando sull'avampiede.
      const push = cfg.toePush * smooth((s - 0.6) / 0.4);
      const stance = solve(side, tS / 2 - t, hipZ - ANKLE_HEIGHT + STANCE_PRELOAD - TOE * Math.sin(push));
      const abd = clampAbd(stance.abd);
      return { hip: stance.hip, knee: stance.knee, ankle: clampAnkle(flat(stance) - push), abd, rot: stance.rot, inv: -abd };
    }
    // Oscillazione: dallo stacco (t = tS) al nuovo atterraggio (t = 2T).
    const swingDur = 2 * T - tS;
    const s = (t - tS) / swingDur;
    // Profilo a plateau: il ginocchio si flette subito dopo lo stacco (il piede lascia il suolo)
    // e si distende solo nell'ultimo tratto, per atterrare con la gamba quasi tesa.
    const lift = smooth(s / 0.3) * (1 - smooth((s - 0.6) / 0.4));
    // Agli estremi coincide con la gamba d'appoggio a quota hTouch: niente salti di riferimento.
    const push = cfg.toePush * (1 - smooth(s / 0.25));
    const land = solve(side, -tS / 2 + tS * smooth(s), hTouch - ANKLE_HEIGHT + STANCE_PRELOAD - TOE * Math.sin(push));
    // Calcio del tallone (ginocchio) e risalita della coscia (anca), poi distensione per atterrare.
    const knee = land.knee + cfg.kneeLift * lift;
    const hip = land.hip + cfg.hipSwing * Math.sin(Math.PI * s) ** 2;
    // Punta ancora estesa subito dopo lo stacco, piede piatto all'atterraggio (avampiede-pianta).
    const ankle = flat({ hip, knee }) * (1 - 0.4 * lift) - push;
    const abd = clampAbd(land.abd);
    return { hip, knee, ankle: clampAnkle(ankle), abd, rot: land.rot, inv: -abd };
  };

  return {
    left: leg('sx'),
    right: leg('dx'),
    rootZ: hipZ - HIP_HEIGHT0,
    rootZVel: hipVz,
    support,
    stanceProgress: tau < tS ? tau / tS : null,
    flightProgress: tau < tS ? null : (tau - tS) / tF,
    stridePhase: ((((steps % 2) + 2) % 2) / 2),
  };
}
