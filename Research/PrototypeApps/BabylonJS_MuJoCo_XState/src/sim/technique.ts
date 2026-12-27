import type { InterceptPlan } from '../controller/intercept';

/**
 * Scelta del fondamentale di ricezione (funzioni pure). Una ricezione = un volo del pallone: si estrae un
 * solo numero casuale per volo e la decisione non cambia finché il ricevitore resta lo stesso.
 */
export type Technique = 'palleggio' | 'bagher';
/** `auto`: scelta casuale pesata sulla traiettoria; altrimenti il fondamentale indicato, se eseguibile. */
export type TechniqueMode = 'auto' | Technique;
export const TECHNIQUE_MODES: readonly TechniqueMode[] = ['auto', 'palleggio', 'bagher'];

/** Classe della ricezione, che determina la probabilità del bagher. */
export type ReceptionClass = 'highCentered' | 'offCenter' | 'low' | 'fast' | 'flat' | 'palleggioUnreachable' | 'bagherUnreachable';

export interface TechniqueConfig {
  mode: TechniqueMode;
  /** Seme delle estrazioni (generatore separato da passaggi, quote e derive; ri-inizializzato al reset). */
  seed: number;
  /** Probabilità del bagher per le ricezioni in cui entrambi i fondamentali sono eseguibili. */
  bagherProbability: { highCentered: number; offCenter: number; low: number; fast: number; flat: number };
  /** Palla alta: apice almeno a questa distanza sopra la quota di contatto del palleggio [m]. */
  highApexMargin: number;
  /** Palla centrata: spostamento del corpo richiesto dal palleggio entro questo raggio [m]. */
  centeredRadius: number;
  /** Palla veloce: modulo della velocità alla quota di contatto oltre questo valore [m/s]. */
  fastSpeed: number;
  /** Palla radente: angolo di discesa sull'orizzontale sotto questo valore [rad]. */
  flatAngle: number;
}

export const DEFAULT_TECHNIQUE: TechniqueConfig = {
  mode: 'auto',
  seed: 20261227,
  bagherProbability: { highCentered: 0.2, offCenter: 0.5, low: 0.9, fast: 0.9, flat: 0.9 },
  highApexMargin: 0.8,
  centeredRadius: 0.6,
  fastSpeed: 10.5,
  flatAngle: (40 * Math.PI) / 180,
};

/** Osservazioni della traiettoria e dell'eseguibilità dei due fondamentali per il ricevitore. */
export interface ReceptionFeatures {
  /** Apice del volo da qui in avanti [m]. */
  apex: number;
  /** Quota di contatto del palleggio [m]. */
  palleggioHeight: number;
  /** Velocità e angolo di discesa previsti al contatto (del palleggio, o del bagher se più in basso). */
  speed: number;
  descentAngle: number;
  /** Spostamento del corpo richiesto dal palleggio [m]. */
  distance: number;
  palleggioFeasible: boolean;
  bagherFeasible: boolean;
}

export interface TechniqueChoice {
  technique: Technique;
  reception: ReceptionClass;
  /** Probabilità del bagher usata e numero estratto in [0, 1). */
  probability: number;
  draw: number;
}

/** Il fondamentale è eseguibile se il punto è raggiungibile e resta il tempo minimo di preparazione. */
export function isFeasible(plan: Pick<InterceptPlan, 'status' | 'timeToCatch'>, minTime: number): boolean {
  return plan.status === 'tracking' && plan.timeToCatch >= minTime;
}

/** Classe della ricezione: prima l'eseguibilità, poi bassa, radente, veloce, infine centrata o no. */
export function classifyReception(f: ReceptionFeatures, cfg: TechniqueConfig): ReceptionClass {
  if (!f.palleggioFeasible) return 'palleggioUnreachable';
  if (!f.bagherFeasible) return 'bagherUnreachable';
  if (f.apex < f.palleggioHeight + cfg.highApexMargin) return 'low';
  if (f.descentAngle < cfg.flatAngle) return 'flat';
  if (f.speed > cfg.fastSpeed) return 'fast';
  return f.distance <= cfg.centeredRadius ? 'highCentered' : 'offCenter';
}

/** Decisione per una ricezione, dato il numero casuale `draw` del volo. */
export function chooseTechnique(f: ReceptionFeatures, cfg: TechniqueConfig, mode: TechniqueMode, draw: number): TechniqueChoice {
  const reception = classifyReception(f, cfg);
  // Palleggio impossibile: bagher anche se difficile (è il gesto di recupero). Bagher impossibile: palleggio.
  const probability =
    mode === 'palleggio' ? 0 : reception === 'palleggioUnreachable' ? 1 : reception === 'bagherUnreachable' ? 0 : mode === 'bagher' ? 1 : cfg.bagherProbability[reception];
  return { technique: draw < probability ? 'bagher' : 'palleggio', reception, probability, draw };
}
