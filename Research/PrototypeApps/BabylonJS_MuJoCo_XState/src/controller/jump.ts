import type { SimulationConfig } from '../model/config';
import { ANKLE_HEIGHT, HIP_HEIGHT0, legLength, legUnderHip, type LegTargets } from './gait';

/** Compenetrazione dei piedi d'appoggio nel suolo [m] (come nella corsa: carica i piedi). */
const STANCE_PRELOAD = 0.004;
/** Distanza orizzontale caviglia-punta del piede (athlete.xml) [m]. */
const TOE = 0.17;
const clampAnkle = (a: number) => Math.min(0.75, Math.max(-0.55, a));

const smooth = (x: number) => {
  const u = Math.min(1, Math.max(0, x));
  return u * u * (3 - 2 * u);
};

/** Dati di un salto: comuni al palleggio in salto e alla schiacciata. */
export interface JumpShape {
  readonly params: {
    readonly timing: { readonly loadDuration: number; readonly airTime: number; readonly landDuration: number; readonly legBlend: number };
    readonly jump: { readonly loadDepth: number; readonly descentFraction: number; readonly toePush: number };
  };
}

/** Stadio del salto (tempo dall'avvio del caricamento). */
export type JumpStage = 'descent' | 'push' | 'air' | 'land' | 'stand';

export interface JumpProfile {
  stage: JumpStage;
  /** Elevazione del bacino rispetto alla quota d'appoggio a gamba quasi tesa (stacco/atterraggio) [m]. */
  lift: number;
  /** Velocità verticale del bacino [m/s]. */
  vel: number;
  /** Flessione plantare (spinta di punta) [rad]. */
  toe: number;
}

/**
 * Profilo verticale del bacino nel salto, in funzione del tempo `t` dall'avvio del caricamento.
 *  - discesa (`descentFraction`·loadDuration): da fermo a -loadDepth, velocità nulla agli estremi,
 *    profilo cosinusoidale (accelerazione verso il basso < g con i parametri validati);
 *  - spinta: cubica da -loadDepth (fermo) alla quota di stacco con velocità v0 = g·airTime/2;
 *  - volo: parabola balistica (accelerazione -g) di durata airTime, apice g·airTime²/8;
 *  - atterraggio: da velocità -v0 a fermo in landDuration (ammortizzazione, velocità continua);
 *  - appoggio bipodale fermo.
 * Posizione e velocità sono continue in tutti i raccordi: nessun salto del riferimento.
 */
export function jumpProfile(t: number, def: JumpShape, g: number): JumpProfile {
  const { timing, jump } = def.params;
  const L1 = timing.loadDuration * jump.descentFraction;
  const L2 = timing.loadDuration - L1;
  const A = timing.airTime;
  const Ld = timing.landDuration;
  const D = jump.loadDepth;
  const v0 = (g * A) / 2;
  if (t < L1) {
    // Profilo cosinusoidale: accelerazione di picco D·π²/(2·L1²), da tenere sotto g (in appoggio il
    // bacino non può scendere più in fretta della caduta libera; vincolo verificato dai test).
    const u = Math.max(0, t) / L1;
    return {
      stage: 'descent',
      lift: (-D * (1 - Math.cos(Math.PI * u))) / 2,
      vel: (-D * Math.PI * Math.sin(Math.PI * u)) / (2 * L1),
      toe: 0,
    };
  }
  if (t < timing.loadDuration) {
    const u = (t - L1) / L2;
    const b = 3 * D - v0 * L2;
    const c = v0 * L2 - 2 * D;
    return {
      stage: 'push',
      lift: -D + b * u * u + c * u * u * u,
      vel: (2 * b * u + 3 * c * u * u) / L2,
      toe: jump.toePush * smooth((u - 0.5) / 0.5),
    };
  }
  if (t < timing.loadDuration + A) {
    const tf = t - timing.loadDuration;
    // Punte estese dopo lo stacco, piede piatto prima dell'atterraggio.
    return { stage: 'air', lift: v0 * tf - 0.5 * g * tf * tf, vel: v0 - g * tf, toe: jump.toePush * (1 - smooth((tf / A - 0.55) / 0.4)) };
  }
  if (t < timing.loadDuration + A + Ld) {
    const u = (t - timing.loadDuration - A) / Ld;
    const a = -v0 * Ld;
    return { stage: 'land', lift: a * u * (1 - u) * (1 - u), vel: (a * (1 - u) * (1 - 3 * u)) / Ld, toe: 0 };
  }
  return { stage: 'stand', lift: 0, vel: 0, toe: 0 };
}

/** Dati della piegata a piedi a terra. */
export interface AbsorbShape {
  readonly params: {
    readonly jump: { readonly absorbDepth: number; readonly absorbDuration: number; readonly absorbCushion: number; readonly absorbPush: number };
  };
}

/**
 * Profilo del bacino nel palleggio a piedi a terra, con il contatto previsto a `contact` s dall'avvio:
 * piegata che termina poco dopo il contatto, poi estensione fino all'appoggio. Nessuno stacco.
 */
export function absorbProfile(t: number, def: AbsorbShape, contact: number): JumpProfile {
  const { absorbDepth: D, absorbDuration: down, absorbCushion, absorbPush: up } = def.params.jump;
  const low = contact + absorbCushion;
  const rising = t >= low;
  const T = rising ? up : down;
  const u = Math.min(1, Math.max(0, (t - (rising ? low : low - down)) / T));
  const a = (1 - Math.cos(Math.PI * u)) / 2;
  const rate = (Math.PI * Math.sin(Math.PI * u)) / (2 * T);
  return {
    stage: rising ? (u < 1 ? 'push' : 'stand') : 'descent',
    lift: rising ? -D * (1 - a) : -D * a,
    vel: rising ? D * rate : -D * rate,
    toe: 0,
  };
}

/** Durata complessiva del salto: caricamento + volo + atterraggio [s]. */
export function jumpDuration(def: JumpShape): number {
  const t = def.params.timing;
  return t.loadDuration + t.airTime + t.landDuration;
}

/** Quota d'anca dell'appoggio a gamba quasi tesa (stessa della corsa all'atterraggio/stacco) [m]. */
export function standHipHeight(ath: SimulationConfig['athlete']): number {
  return legLength(ath.touchdownKnee) + ANKLE_HEIGHT;
}

export interface JumpTargets {
  left: LegTargets;
  right: LegTargets;
  rootZ: number;
  rootZVel: number;
  profile: JumpProfile;
}

/**
 * Riferimenti articolari del salto a piedi pari: caviglie sotto le anche; in appoggio la gamba si
 * accorcia con il bacino (ginocchia flesse nel caricamento e nell'ammortizzazione), in volo la gamba
 * conserva la geometria dello stacco (i piedi salgono con il corpo). Riferimenti cinematici per
 * attuatori di posizione: il bacino è guidato dallo slide `root_z` (spinta assistita dichiarata).
 */
export function jumpAt(t: number, def: JumpShape, ath: SimulationConfig['athlete'], g: number): JumpTargets {
  return legTargets(jumpProfile(t, def, g), ath);
}

/** Riferimenti di gambe e bacino per uno stato del profilo verticale. */
export function legTargets(pr: JumpProfile, ath: SimulationConfig['athlete']): JumpTargets {
  const hStand = standHipHeight(ath);
  const ground = pr.stage === 'descent' || pr.stage === 'push' || pr.stage === 'land' || pr.stage === 'stand';
  // In appoggio la gamba segue il bacino; in volo resta alla lunghezza dello stacco.
  const hipAbove = ground ? hStand + pr.lift : hStand;
  const d = hipAbove - ANKLE_HEIGHT + STANCE_PRELOAD - TOE * Math.sin(pr.toe);
  const l = legUnderHip(d);
  const leg: LegTargets = { hip: l.hip, knee: l.knee, ankle: clampAnkle(l.knee - l.hip - pr.toe), abd: 0, rot: 0, inv: 0 };
  return {
    left: leg,
    right: { ...leg },
    rootZ: hStand + pr.lift - HIP_HEIGHT0,
    rootZVel: pr.vel,
    profile: pr,
  };
}
