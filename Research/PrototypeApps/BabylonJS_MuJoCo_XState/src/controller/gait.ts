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
  hip: number;
  knee: number;
  ankle: number;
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
export function gaitAt(time: number, cfg: SimulationConfig['athlete']): GaitTargets {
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

  const leg = (side: 'sx' | 'dx'): LegTargets => {
    const t = legPhase(side);
    // Caviglia che mantiene la suola parallela al suolo (compensa l'inclinazione della tibia).
    const flat = (l: { hip: number; knee: number }) => l.knee - l.hip;
    if (t < tS) {
      const s = t / tS;
      // Piede piatto in appoggio, poi spinta di punta (flessione plantare) nell'ultimo tratto:
      // la gamba si accorcia di quanto si alza la caviglia ruotando sull'avampiede.
      const push = cfg.toePush * smooth((s - 0.6) / 0.4);
      const stance = legUnderHip(hipZ - ANKLE_HEIGHT + STANCE_PRELOAD - TOE * Math.sin(push));
      return { hip: stance.hip, knee: stance.knee, ankle: clampAnkle(flat(stance) - push) };
    }
    // Oscillazione: dallo stacco (t = tS) al nuovo atterraggio (t = 2T).
    const swingDur = 2 * T - tS;
    const s = (t - tS) / swingDur;
    // Profilo a plateau: il ginocchio si flette subito dopo lo stacco (il piede lascia il suolo)
    // e si distende solo nell'ultimo tratto, per atterrare con la gamba quasi tesa.
    const lift = smooth(s / 0.3) * (1 - smooth((s - 0.6) / 0.4));
    // Agli estremi coincide con la gamba d'appoggio a quota hTouch: niente salti di riferimento.
    const push = cfg.toePush * (1 - smooth(s / 0.25));
    const land = legUnderHip(hTouch - ANKLE_HEIGHT + STANCE_PRELOAD - TOE * Math.sin(push));
    // Calcio del tallone (ginocchio) e risalita della coscia (anca), poi distensione per atterrare.
    const knee = land.knee + cfg.kneeLift * lift;
    const hip = land.hip + cfg.hipSwing * Math.sin(Math.PI * s) ** 2;
    // Punta ancora estesa subito dopo lo stacco, piede piatto all'atterraggio (avampiede-pianta).
    const ankle = flat({ hip, knee }) * (1 - 0.4 * lift) - push;
    return { hip, knee, ankle: clampAnkle(ankle) };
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
