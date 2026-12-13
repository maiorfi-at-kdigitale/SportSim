import type { SimulationConfig } from '../model/config';

export const THIGH = 0.4;
export const SHIN = 0.42;
export const ANKLE_HEIGHT = 0.08;
/** Quota del giunto d'anca con root_z = 0. */
export const HIP_HEIGHT0 = 0.9;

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
}

/**
 * Profilo periodico di corsa sul posto. Ogni gamba alterna appoggio (ginocchio poco flesso)
 * e volo (anca e ginocchio flessi, piede sollevato). Il bacino segue la gamba più lunga,
 * così il piede d'appoggio sfiora il suolo e l'oscillazione verticale resta limitata.
 */
export function legAt(phase: number, cfg: SimulationConfig['athlete']): LegTargets {
  const s = Math.sin(phase);
  const swing = Math.max(0, s);
  const hip = 0.05 + cfg.hipSwing * swing * swing;
  // Flessione di ginocchio a metà appoggio (ammortizzazione): produce l'oscillazione del bacino.
  const stance = Math.max(0, -s);
  const knee = 0.18 + cfg.kneeLift * Math.max(0, Math.sin(phase + 0.35)) ** 1.5 + cfg.stanceKneeFlex * stance * stance;
  const ankle = 0.1 - 0.25 * swing;
  return { hip, knee, ankle };
}

export function legVerticalExtent(l: LegTargets): number {
  return THIGH * Math.cos(l.hip) + SHIN * Math.cos(l.hip - l.knee) + ANKLE_HEIGHT;
}

export function gaitAt(time: number, cfg: SimulationConfig['athlete']): GaitTargets {
  // Una falcata (ciclo completo di una gamba) = 2 passi.
  const w = Math.PI * cfg.stepFrequency;
  const ph = w * time;
  const left = legAt(ph, cfg);
  const right = legAt(ph + Math.PI, cfg);
  const z = (t: number) => {
    const p = w * t;
    return Math.max(legVerticalExtent(legAt(p, cfg)), legVerticalExtent(legAt(p + Math.PI, cfg))) - (HIP_HEIGHT0) - 0.004;
  };
  const rootZ = z(time);
  const h = 1e-3;
  const rootZVel = (z(time + h) - z(time - h)) / (2 * h);
  return { left, right, rootZ, rootZVel };
}
