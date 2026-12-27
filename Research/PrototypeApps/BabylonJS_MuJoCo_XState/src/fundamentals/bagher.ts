import {
  deepFreeze,
  deriveFundamental,
  validateFundamental,
  type DeepPartial,
  type DeepReadonly,
  type FundamentalDefinition,
  type FundamentalEvent,
  type FundamentalShape,
  type PhaseStep,
} from './contract';

/**
 * Fasi del bagher (KDP-76): platform → crouch → strike → impact → follow, poi le braccia tornano al
 * riposo (`lowering`, fase comune gestita dalla statechart). La palla persa usa il recupero comune.
 */
export type BagherPhase = 'platform' | 'crouch' | 'strike' | 'impact' | 'follow';

/** Parametri del gesto (unità SI). */
export interface BagherParams {
  /** Geometria del piano formato da avambracci e spalle (deve coincidere con `g_piano_*` in athlete.xml). */
  platform: {
    /** Distanza gomito–centro del piano lungo l'avambraccio [m]. */
    centerFromElbow: number;
    /** Faccia del piano sopra l'asse dell'avambraccio [m]. */
    faceOffset: number;
    /** Semi-distanza dei polsi con le mani giunte [m]. */
    wristHalfSpacing: number;
    /** Distanza delle spalle sopra il piano degli assi [m]: braccia quasi tese (gomito ≈ asin(d/omero)). */
    shoulderAbove: number;
    /**
     * Coefficiente di restituzione EFFICACE del rimbalzo sul piano (contatto elastico più cedimento
     * delle braccia), misurato nel solver: lega velocità del piano e velocità d'uscita.
     */
    restitution: number;
    /** Limiti d'inclinazione della normale rispetto alla verticale: avanti, indietro, di lato [rad]. */
    maxForwardTilt: number;
    maxBackwardTilt: number;
    maxLateralTilt: number;
    /** Velocità del piano lungo la normale all'impatto: minimo (ammortizza) e massimo [m/s]. */
    minSpeed: number;
    maxSpeed: number;
  };
  posture: {
    /** Inclinazione in avanti del busto [rad]. */
    trunkLean: number;
    /** Frazione dell'inclinazione laterale del piano ottenuta inclinando le spalle (lombare) [-]. */
    shoulderTilt: number;
    /** Deviazione dei polsi che giunge le mani davanti agli avambracci [rad]. */
    wristClasp: number;
    /** Flessione dei polsi verso il basso (avambracci esposti) [rad]. */
    wristDown: number;
    /**
     * Inclinazione massima della testa verso il basso rispetto all'orizzonte [rad]: vicino all'impatto lo
     * sguardo smette di inseguire il pallone fin sugli avambracci e il collo non si piega in avanti.
     */
    maxHeadDrop: number;
    /** Ampiezza del raccordo graduale verso quel limite [rad]. */
    headDropBlend: number;
  };
  legs: {
    /** Abbassamento del bacino all'istante dell'impatto [m]. */
    contactDepth: number;
    /** Abbassamento residuo alla fine dell'accompagnamento [m]. */
    endDepth: number;
    /** Quota della velocità del piano fornita dalle gambe [-] e suo massimo [m/s]. */
    speedShare: number;
    maxLiftSpeed: number;
    /** Semi-larghezza dell'appoggio e sfalsamento avanti/indietro dei piedi [m]. */
    footHalfWidth: number;
    footStagger: number;
  };
  /** Tempi nominali [s]. */
  timing: {
    /** Unione delle mani e braccia in avanti, camminando verso la posizione. */
    joinDuration: number;
    /** Piegata delle gambe. */
    crouchDuration: number;
    /** Colpo: accelerazione del piano fino all'impatto. */
    strikeDuration: number;
    /** Margine tra la fine della piegata e l'inizio del colpo. */
    prepMargin: number;
    /** Accompagnamento dopo il rimbalzo. */
    followDuration: number;
    /** Il piano mantiene la velocità del colpo per questo tempo oltre l'impatto previsto. */
    holdDuration: number;
    /** Durata massima della frenata di braccia e gambe dopo il colpo. */
    brakeDuration: number;
  };
  follow: {
    /** Rotazione massima delle braccia oltre la posa d'impatto [rad]. */
    maxSwing: number;
  };
  /** Pallone mancato: sotto (quota nominale d'impatto − margine) senza contatto [m]. */
  missMargin: number;
}

export type BagherTiming = keyof BagherParams['timing'];
export type BagherStep = DeepReadonly<PhaseStep<BagherPhase | 'lowering', BagherTiming>>;
type BagherFundamental = Omit<FundamentalDefinition<BagherPhase, BagherParams>, 'phases'> & {
  phases: Record<BagherPhase, PhaseStep<BagherPhase | 'lowering', BagherTiming>>;
  exits: readonly string[];
};
export type BagherDefinition = DeepReadonly<BagherFundamental> & { readonly source: string };

/** Fasi con il pallone libero e fase con il pallone sul piano. */
export const BAGHER_FREE_PHASES: readonly BagherPhase[] = ['platform', 'crouch', 'strike', 'follow'];
/** Fasi di preparazione: il ricevitore è impegnato nel bagher e non cambia più. */
export const BAGHER_PREP_PHASES: readonly BagherPhase[] = ['platform', 'crouch', 'strike'];
/** Uscita del gesto: fase delle braccia comune (discesa a riposo). */
export const BAGHER_EXIT = 'lowering';

const PHASE_IDS: ReadonlySet<string> = new Set<BagherPhase>([...BAGHER_FREE_PHASES, 'impact']);
export const isBagherPhase = (p: string | null | undefined): p is BagherPhase => p != null && PHASE_IDS.has(p);

const NONE = { grip: false, assist: false, releaseOnSpeed: false } as const;
const standDown = { to: BAGHER_EXIT, when: { kind: 'event', event: 'standDown' } } as const;

const definition: BagherFundamental & { source: string } = {
  id: 'bagher',
  name: 'Bagher',
  source:
    'Video KDP-76 (51,8 s, 25 fps: risoluzione 0,04 s), viste laterali 21,0–24,9 s e 30,0–33,9 s. Osservazione ' +
    'qualitativa: le mani si uniscono in piedi, poi le gambe si piegano con il busto in avanti e le braccia tese; ' +
    'il colpo nasce da gambe e spalle (gomiti fermi) e le braccia si fermano circa all\'orizzontale. Finestre ' +
    'stimate dai fotogrammi: piegata ≈ 32,2–32,6 s, colpo ≈ 32,64–32,80 s, accompagnamento ≈ 32,80–33,1 s. ' +
    'Piano verso il bersaglio con le spalle inclinate: 25–29 s e 34–38 s. Angoli, quote, velocità, limiti e ' +
    "restituzione sono calibrazione dell'avatar, non misure.",
  initial: 'platform',
  sequence: ['platform', 'crouch', 'strike', 'impact', 'follow'],
  exits: [BAGHER_EXIT],
  phases: {
    platform: {
      id: 'platform',
      label: 'Unione delle mani e piano degli avambracci',
      body: { trunk: 'forward', locomotion: 'receive', legs: 'run' },
      hands: 'platform',
      blend: 'joinDuration',
      interaction: NONE,
      advance: [standDown, { to: 'crouch', when: { kind: 'event', event: 'crouchSoon' } }],
    },
    crouch: {
      id: 'crouch',
      label: 'Piegata sotto il pallone',
      body: { trunk: 'forward', locomotion: 'receive', legs: 'stance' },
      hands: 'platform',
      blend: 'crouchDuration',
      interaction: NONE,
      advance: [standDown, { to: 'strike', when: { kind: 'event', event: 'strikeSoon' } }],
    },
    strike: {
      id: 'strike',
      label: 'Estensione di gambe e spalle verso il pallone',
      body: { trunk: 'forward', locomotion: 'receive', legs: 'stance' },
      hands: 'platform',
      interaction: NONE,
      advance: [standDown, { to: 'impact', when: { kind: 'event', event: 'platformBall' } }],
    },
    impact: {
      id: 'impact',
      label: 'Rimbalzo sul piano',
      body: { trunk: 'forward', locomotion: 'hold', legs: 'stance' },
      hands: 'platform',
      interaction: NONE,
      advance: [{ to: 'follow', when: { kind: 'event', event: 'noHandBall' } }],
    },
    follow: {
      id: 'follow',
      label: 'Accompagnamento verso il bersaglio',
      body: { trunk: 'forward', locomotion: 'hold', legs: 'stance' },
      hands: 'platform',
      interaction: NONE,
      advance: [{ to: BAGHER_EXIT, when: { kind: 'elapsed', duration: 'followDuration' } }],
    },
  },
  params: {
    platform: {
      centerFromElbow: 0.155,
      faceOffset: 0.05,
      wristHalfSpacing: 0.056,
      shoulderAbove: 0.05,
      restitution: 0.72,
      maxForwardTilt: 0.6,
      maxBackwardTilt: 0.35,
      maxLateralTilt: 0.4,
      minSpeed: -0.5,
      maxSpeed: 5,
    },
    posture: { trunkLean: 0.42, shoulderTilt: 0.6, wristClasp: 0.945, wristDown: 0.35, maxHeadDrop: 0, headDropBlend: 0.12 },
    legs: { contactDepth: 0.15, endDepth: 0.03, speedShare: 0.45, maxLiftSpeed: 1.1, footHalfWidth: 0.17, footStagger: 0.07 },
    timing: {
      joinDuration: 0.35,
      crouchDuration: 0.36,
      strikeDuration: 0.18,
      prepMargin: 0.06,
      followDuration: 0.3,
      holdDuration: 0.012,
      brakeDuration: 0.16,
    },
    follow: { maxSwing: 0.35 },
    missMargin: 0.35,
  },
};

/** Eventi nominali del bagher, compilati nella regione `arms`; gli altri sono transizioni fisiche strutturali. */
export const BAGHER_NOMINAL_EVENTS: readonly FundamentalEvent[] = ['standDown', 'crouchSoon', 'strikeSoon'];
const isNominal = (a: BagherStep['advance'][number]) => a.when.kind === 'elapsed' || BAGHER_NOMINAL_EVENTS.includes(a.when.event);
const physical = (step: { readonly advance: readonly BagherStep['advance'][number][] }) =>
  step.advance.filter((a) => !isNominal(a)).map((a) => `${a.when.kind === 'event' ? a.when.event : ''}→${a.to}`).join('|');
const PHYSICAL: Readonly<Record<string, string>> = Object.fromEntries(
  Object.entries(definition.phases).map(([id, step]) => [id, physical(step)]),
);

/** Varianti supportate: parametri, tempi, posture ed eventi nominali; le transizioni fisiche sono fisse. */
export function validateBagher(def: FundamentalShape): string[] {
  const errors: string[] = [];
  const free = [...BAGHER_FREE_PHASES, BAGHER_EXIT] as readonly string[];
  for (const [id, step] of Object.entries(def.phases)) {
    const s = step as unknown as BagherStep;
    if (physical(s) !== PHYSICAL[id]) errors.push(`fase «${id}»: transizioni fisiche non modificabili`);
    for (const a of s.advance.filter(isNominal)) {
      if (id === 'impact') errors.push('fase «impact»: avanzamento nominale non supportato');
      else if (!free.includes(a.to) || a.to === id) errors.push(`fase «${id}»: destinazione «${a.to}» non supportata`);
    }
    if (s.interaction.grip || s.interaction.assist) errors.push(`fase «${id}»: il bagher non ammette presa né assistenza`);
  }
  const p = def.params as unknown as BagherParams;
  if (!(p.platform.restitution > 0 && p.platform.restitution < 1)) errors.push(`restituzione fuori da (0, 1) (${p.platform.restitution})`);
  if (!(p.platform.minSpeed < p.platform.maxSpeed)) errors.push('limiti di velocità del piano incoerenti');
  if (!(p.posture.headDropBlend > 0)) errors.push(`raccordo della testa non positivo (${p.posture.headDropBlend})`);
  for (const k of ['joinDuration', 'crouchDuration', 'strikeDuration', 'followDuration', 'brakeDuration'] as const) {
    if (!(p.timing[k] > 0)) errors.push(`tempo «${k}» non positivo`);
  }
  return errors;
}

{
  const errors = [...validateFundamental(definition), ...validateBagher(definition)];
  if (errors.length) throw new Error(`Definizione del bagher non valida: ${errors.join('; ')}`);
}

/** Definizione di riferimento del bagher (immutabile, condivisa). */
export const BAGHER: BagherDefinition = deepFreeze(definition);

/** Variante del bagher; lancia un'eccezione se incoerente o non supportata. */
export function deriveBagher(patch: DeepPartial<BagherDefinition>, base: BagherDefinition = BAGHER): BagherDefinition {
  return deriveFundamental<BagherDefinition>(base, patch, validateBagher);
}

/** Anticipi [s] sull'impatto previsto con cui partono unione delle mani, piegata e colpo. */
export function bagherLeads(def: BagherDefinition): { platform: number; crouch: number; strike: number } {
  const t = def.params.timing;
  const strike = t.strikeDuration;
  const crouch = strike + t.crouchDuration + t.prepMargin;
  return { strike, crouch, platform: crouch + t.joinDuration };
}
