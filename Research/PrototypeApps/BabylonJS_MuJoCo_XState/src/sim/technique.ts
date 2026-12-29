import type { InterceptPlan } from '../controller/intercept';

/**
 * Scelta del fondamentale di ricezione (funzioni pure). Una ricezione = un volo del pallone: si estrae un
 * solo numero casuale per volo e la decisione non cambia finché il ricevitore resta lo stesso.
 */
export type Technique = 'palleggio' | 'bagher' | 'schiacciata';
/**
 * `auto`: scelta casuale pesata sulla traiettoria e bilanciata sui colpi eseguiti; altrimenti il fondamentale
 * indicato, se eseguibile (`schiacciata`: ogni ricezione prepara una schiacciata).
 */
export type TechniqueMode = 'auto' | Technique;
export const TECHNIQUE_MODES: readonly TechniqueMode[] = ['auto', 'palleggio', 'bagher', 'schiacciata'];

/** Classe della ricezione, che determina la probabilità del bagher. */
export type ReceptionClass = 'highCentered' | 'offCenter' | 'low' | 'fast' | 'flat' | 'palleggioUnreachable' | 'bagherUnreachable' | 'attack' | 'spikeDefence';

export interface TechniqueConfig {
  mode: TechniqueMode;
  /** Seme delle estrazioni (generatore separato da passaggi, quote e derive; ri-inizializzato al reset). */
  seed: number;
  /** Probabilità del bagher per le ricezioni in cui entrambi i fondamentali sono eseguibili. */
  bagherProbability: { highCentered: number; offCenter: number; low: number; fast: number; flat: number };
  /** Distribuzione voluta sui colpi effettivi (solo `auto`). */
  mix: {
    /** Quote di schiacciate e bagher (il resto è palleggio). */
    spikeShare: number;
    bagherShare: number;
    /** Probabilità di base di alzare per una schiacciata e correzione per unità di scarto dalla quota. */
    setUp: number;
    gain: number;
    /** Frazione delle alzate collocate sulla verticale di chi alza, senza rincorsa. */
    standingShare: number;
  };
  /** Palla alta: apice almeno a questa distanza sopra la quota di contatto del palleggio [m]. */
  highApexMargin: number;
  /** Quota dei palleggi eseguiti con i piedi a terra invece che in salto. */
  groundedSetShare: number;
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
  mix: { spikeShare: 0.2, bagherShare: 0.3, setUp: 0.3, gain: 3, standingShare: 0.15 },
  highApexMargin: 0.8,
  groundedSetShare: 0.5,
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
  /** Palleggio con i piedi a terra (assente: in salto). */
  grounded?: boolean;
}

/** Il fondamentale è eseguibile se il punto è raggiungibile e resta il tempo minimo di preparazione. */
export function isFeasible(plan: Pick<InterceptPlan, 'status' | 'timeToCatch'>, minTime: number): boolean {
  return plan.status === 'tracking' && plan.timeToCatch >= minTime;
}

/** Classe della ricezione: prima l'eseguibilità, poi bassa, radente, veloce, infine centrata o no. */
export function classifyReception(f: ReceptionFeatures, cfg: TechniqueConfig): Exclude<ReceptionClass, 'attack' | 'spikeDefence'> {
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
  // `schiacciata`: la ricezione che non diventa un attacco segue le regole di `auto`.
  const probability =
    mode === 'palleggio' ? 0 : reception === 'palleggioUnreachable' ? 1 : reception === 'bagherUnreachable' ? 0 : mode === 'bagher' ? 1 : cfg.bagherProbability[reception];
  return { technique: draw < probability ? 'bagher' : 'palleggio', reception, probability, draw };
}

export type TechniqueCounts = Record<Technique, number>;

const clamp01 = (p: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, p));
const share = (c: TechniqueCounts, k: Technique, target: number) => {
  const total = c.palleggio + c.bagher + c.schiacciata;
  return total ? c[k] / total : target;
};

/** Probabilità che il colpo in corso alzi per una schiacciata: sale se le schiacciate sono sotto quota. */
export function setUpProbability(counts: TechniqueCounts, cfg: TechniqueConfig): number {
  const { spikeShare, setUp, gain } = cfg.mix;
  return clamp01(setUp + gain * (spikeShare - share(counts, 'schiacciata', spikeShare)), 0.02, 0.85);
}

/** Probabilità del bagher corretta con lo scarto dalla quota voluta (mai forzata a 0 o 1). */
export function balancedBagherProbability(p: number, counts: TechniqueCounts, cfg: TechniqueConfig): number {
  const { bagherShare, gain } = cfg.mix;
  return clamp01(p + gain * (bagherShare - share(counts, 'bagher', bagherShare)), 0.02, 0.98);
}
