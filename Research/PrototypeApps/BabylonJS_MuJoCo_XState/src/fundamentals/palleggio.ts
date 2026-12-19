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
 * Fasi del palleggio. Ciclo nominale: lowering → rest → raising → anticipate → contact → push →
 * release → lowering…; `recover` = palla persa (braccia verso il riposo, nessuna presa né forza).
 */
export type PalleggioPhase = 'lowering' | 'rest' | 'raising' | 'anticipate' | 'contact' | 'push' | 'release' | 'recover';

/**
 * Parametri del gesto (unità SI). Valori estratti dal comportamento del prototipo (KDP-69): nessuno è
 * stato ricavato dal video di riferimento, la cui revisione è demandata (vedi `PALLEGGIO.source`).
 */
export interface PalleggioParams {
  /** Ricezione: dove e a che quota le mani attendono il pallone (riferimento del corpo). */
  reception: {
    /**
     * Distanza in avanti (+x del corpo) del punto ideale di ricezione rispetto alla verticale della
     * testa in posa eretta [m]: con la schiena inclinata le mani lavorano davanti alla fronte.
     */
    contactForward: number;
    /** Quota del centro pallone a cui le mani lo attendono [m]. */
    catchHeight: number;
    /** Distanza verticale palmo-centro pallone in presa [m]. */
    palmBelowBall: number;
    /** Semi-distanza laterale delle mani rispetto all'asse del pallone [m]. */
    palmHalfSpacing: number;
    /** Posa di ricezione: palmi sotto la quota di presa di questo margine prima della sincronizzazione [m]. */
    readyDrop: number;
    /** Escursione orizzontale massima dei palmi attorno all'asse di palleggio nell'inseguimento [m]. */
    trackRange: number;
  };
  /** Postura del corpo in ricezione/rilancio e geometria dei movimenti di separazione. */
  posture: {
    /** Inclinazione all'indietro della schiena (giunto lombare) in ricezione e rilancio [rad]. */
    backLean: number;
    /** Estensione del collo (sguardo verso le mani) in ricezione e rilancio [rad]. */
    neckExtension: number;
    /** Estensione del collo con le braccia a riposo [rad]. */
    neckRest: number;
    /** Apertura dei gomiti: rotazione del gomito attorno alla retta spalla-polso [rad]. */
    elbowSwivel: number;
    /** Ritrazione dopo il rilascio: palmi sotto la posa di presa di questo margine [m]. */
    retractDrop: number;
    /** Rilascio: le mani si fermano sotto l'ultima quota dei palmi di questo margine [m]. */
    releaseDrop: number;
  };
  /** Tempi nominali [s] (gli eventi del solver hanno sempre precedenza). */
  timing: {
    /** Durata della discesa delle braccia a riposo dopo il rilascio o la perdita. */
    lowerDuration: number;
    /** Durata della risalita delle braccia in posa di ricezione. */
    raiseDuration: number;
    /** Margine minimo tra fine risalita e impatto previsto: la risalita parte a raiseDuration + margine. */
    prepMargin: number;
    /** Obiettivo progettuale di contatto. */
    contactGoal: number;
    /** Timeout di contatto: oltre il rilancio è fallito, la presa si rilascia e la palla è persa. */
    contactTimeout: number;
    /** Costante di tempo con cui lo scarto dalla posa di rilascio decade durante la discesa. */
    retractDecay: number;
    /** Costante di tempo della transizione della velocità orizzontale del riferimento in presa. */
    horizontalBlend: number;
  };
  /** Meccanica del colpo: sincronizzazione, frenata, spinta e rilascio. */
  stroke: {
    /** Frazione della velocità del pallone raggiunta dai palmi all'impatto. */
    syncRatio: number;
    /** Discesa massima dei palmi durante la sincronizzazione [m]. */
    syncDepth: number;
    /** Accelerazione dei palmi nella sincronizzazione [m/s²]. */
    syncAcceleration: number;
    /** Escursione verticale massima del pallone in frenata [m]. */
    cushionDepth: number;
    /** Corsa verticale della spinta dal punto più basso al rilascio [m]. */
    pushStroke: number;
    /** Costante di tempo con cui l'accelerazione di spinta si annulla vicino alla velocità di rilascio [s]. */
    pushTaper: number;
    /** Accelerazione massima pianificata per il pallone in contatto [m/s²]. */
    maxPlanAcceleration: number;
    /** Quota nominale del centro pallone al rilascio (catchHeight - cushionDepth + pushStroke) [m]. */
    releaseHeight: number;
    /** Massima velocità di rilascio ammessa: oltre il target è irraggiungibile [m/s]. */
    maxReleaseSpeed: number;
    /** Frazione di passo con cui si anticipa il rilascio (compensa la discretizzazione) [passi]. */
    releaseLeadSteps: number;
  };
  /** Interazione mani-pallone e limiti di sicurezza. */
  interaction: {
    /** Rigidezza [N/m] e smorzamento [N/(m/s)] dell'assistenza orizzontale in presa. */
    assistKp: number;
    assistKd: number;
    /** Limite dell'assistenza orizzontale (solo in presa) [N]. */
    assistMaxHorizontal: number;
    /** Limite di forza della presa: oltre, la presa viene rilasciata e l'evento registrato [N]. */
    gripForceLimit: number;
    /** Pallone mancato: sotto (catchHeight - cushionDepth - missMargin) senza mani [m]. */
    missMargin: number;
  };
  /** Quota target del rilancio: gaussiana troncata attorno a zTesta + headMultiple·H. */
  target: {
    headMultiple: number;
    /** Deviazione standard [m]. */
    sigma: number;
    /** Troncamento ±maxDeviation [m]. */
    maxDeviation: number;
    /** Seme del generatore (riproducibile; ri-inizializzato al reset). */
    seed: number;
  };
  /** Componente orizzontale casuale del rilancio (assistenza in contatto/spinta, mai in volo). */
  drift: {
    /** Deviazione standard per asse [m/s]. */
    sigma: number;
    /** Modulo massimo [m/s]. */
    max: number;
    seed: number;
    /** Modulo della deriva imposta nello scenario «palla irraggiungibile» [m/s]. */
    forcedSpeed: number;
  };
}

export type PalleggioTiming = keyof PalleggioParams['timing'];
export type PalleggioStep = DeepReadonly<PhaseStep<PalleggioPhase, PalleggioTiming>>;
export type PalleggioDefinition = DeepReadonly<FundamentalDefinition<PalleggioPhase, PalleggioParams>> & {
  /** Provenienza dei valori (tracciabilità della revisione). */
  readonly source: string;
};

const NO_INTERACTION = { grip: false, assist: false, releaseOnSpeed: false } as const;

const phases: FundamentalDefinition<PalleggioPhase, PalleggioParams>['phases'] = {
  lowering: {
    id: 'lowering',
    label: 'Discesa delle braccia',
    body: { trunk: 'upright', locomotion: 'run' },
    hands: 'toRest',
    blend: 'lowerDuration',
    interaction: NO_INTERACTION,
    advance: [
      // Volo breve: la risalita ha la precedenza sul completamento della discesa.
      { to: 'raising', when: { kind: 'event', event: 'catchSoon' } },
      { to: 'rest', when: { kind: 'elapsed', duration: 'lowerDuration' } },
    ],
  },
  rest: {
    id: 'rest',
    label: 'Riposo in corsa',
    body: { trunk: 'upright', locomotion: 'run' },
    hands: 'rest',
    interaction: NO_INTERACTION,
    advance: [{ to: 'raising', when: { kind: 'event', event: 'catchSoon' } }],
  },
  raising: {
    id: 'raising',
    label: 'Risalita in posa di ricezione',
    body: { trunk: 'receive', locomotion: 'receive' },
    hands: 'toReady',
    blend: 'raiseDuration',
    interaction: NO_INTERACTION,
    advance: [
      { to: 'lowering', when: { kind: 'event', event: 'standDown' } },
      { to: 'anticipate', when: { kind: 'elapsed', duration: 'raiseDuration' } },
    ],
  },
  anticipate: {
    id: 'anticipate',
    label: 'Anticipazione sincronizzata',
    body: { trunk: 'receive', locomotion: 'receive' },
    hands: 'sync',
    interaction: NO_INTERACTION,
    advance: [
      { to: 'lowering', when: { kind: 'event', event: 'standDown' } },
      { to: 'contact', when: { kind: 'event', event: 'handBall' } },
    ],
  },
  contact: {
    id: 'contact',
    label: 'Contatto e frenata',
    body: { trunk: 'receive', locomotion: 'hold' },
    hands: 'carry',
    interaction: { grip: true, assist: true, releaseOnSpeed: false },
    advance: [
      { to: 'lowering', when: { kind: 'event', event: 'ballRisingNoContact' } },
      { to: 'push', when: { kind: 'event', event: 'ballRising' } },
    ],
  },
  push: {
    id: 'push',
    label: 'Spinta',
    body: { trunk: 'receive', locomotion: 'hold' },
    hands: 'carry',
    interaction: { grip: true, assist: true, releaseOnSpeed: true },
    advance: [
      { to: 'release', when: { kind: 'event', event: 'releaseReady' } },
      { to: 'lowering', when: { kind: 'event', event: 'noHandBall' } },
    ],
  },
  release: {
    id: 'release',
    label: 'Rilascio',
    body: { trunk: 'receive', locomotion: 'hold' },
    hands: 'separate',
    interaction: NO_INTERACTION,
    advance: [{ to: 'lowering', when: { kind: 'event', event: 'noHandBall' } }],
  },
  recover: {
    id: 'recover',
    label: 'Recupero della palla persa',
    body: { trunk: 'upright', locomotion: 'run' },
    hands: 'toRest',
    blend: 'lowerDuration',
    interaction: NO_INTERACTION,
    advance: [{ to: 'rest', when: { kind: 'event', event: 'ballRespawned' } }],
  },
};

const definition: FundamentalDefinition<PalleggioPhase, PalleggioParams> & { source: string } = {
  id: 'palleggio',
  name: 'Palleggio',
  source:
    'Estrazione del comportamento del prototipo (KDP-69/KDP-70). Revisione video ' +
    '(https://www.youtube.com/watch?v=GXxtYzTAVEg) non ancora eseguita: nessun tempo o angolo ne deriva.',
  initial: 'raising',
  sequence: ['lowering', 'rest', 'raising', 'anticipate', 'contact', 'push', 'release', 'recover'],
  phases,
  params: {
    reception: {
      contactForward: 0.03,
      catchHeight: 2.08,
      palmBelowBall: 0.112,
      palmHalfSpacing: 0.1,
      readyDrop: 0.04,
      trackRange: 0.35,
    },
    posture: {
      backLean: 0.18,
      neckExtension: 0.82,
      neckRest: 0.25,
      elbowSwivel: 0.4,
      retractDrop: 0.12,
      releaseDrop: 0.02,
    },
    timing: {
      lowerDuration: 0.45,
      raiseDuration: 0.45,
      prepMargin: 0.25,
      contactGoal: 0.12,
      contactTimeout: 0.2,
      retractDecay: 0.05,
      horizontalBlend: 0.03,
    },
    stroke: {
      syncRatio: 0.6,
      syncDepth: 0.12,
      syncAcceleration: 250,
      cushionDepth: 0.1,
      pushStroke: 0.16,
      pushTaper: 0.012,
      maxPlanAcceleration: 400,
      releaseHeight: 2.14,
      maxReleaseSpeed: 12,
      releaseLeadSteps: 0.5,
    },
    interaction: {
      assistKp: 2000,
      assistKd: 60,
      assistMaxHorizontal: 40,
      gripForceLimit: 400,
      missMargin: 0.35,
    },
    target: { headMultiple: 2, sigma: 1 / 3, maxDeviation: 1, seed: 20261214 },
    drift: { sigma: 0.12, max: 0.3, seed: 20261216, forcedSpeed: 2.0 },
  },
};

/** Fasi in cui il pallone è libero (le braccia si preparano, nessuna presa). */
export const PALLEGGIO_FREE_PHASES: readonly PalleggioPhase[] = ['lowering', 'rest', 'raising', 'anticipate'];

/**
 * Eventi NOMINALI: avanzamenti delle braccia con il pallone libero, configurabili per variante (ordine,
 * destinazione, presenza). Insieme alle durate (`elapsed`) sono compilati nella regione `arms` della
 * statechart (`createSimMachine`). Tutti gli altri eventi sono FISICI (contatto, frenata, rilascio,
 * perdita, nuova palla): legati alla struttura della statechart, non modificabili da una variante.
 */
export const PALLEGGIO_NOMINAL_EVENTS: readonly FundamentalEvent[] = ['catchSoon', 'standDown'];

type Advance = PalleggioStep['advance'][number];
const isNominal = (a: Advance) => a.when.kind === 'elapsed' || PALLEGGIO_NOMINAL_EVENTS.includes(a.when.event);
const physicalKey = (a: Advance) => `${a.when.kind === 'event' ? a.when.event : 'elapsed'}→${a.to}`;

/** Transizioni fisiche di riferimento per fase (dalla definizione di base, prima del congelamento). */
const PHYSICAL_ADVANCE: Readonly<Record<string, readonly string[]>> = Object.fromEntries(
  (Object.keys(phases) as PalleggioPhase[]).map((p) => [p, phases[p].advance.filter((a) => !isNominal(a)).map(physicalKey)]),
);

/**
 * Varianti dello storyboard supportate dalla statechart (oltre alla coerenza generica del contratto):
 * - `initial`: una fase con il pallone libero (all'avvio il pallone cade da fermo, nessuna presa);
 * - avanzamenti nominali (`catchSoon`, `standDown`, `elapsed`) solo tra fasi con pallone libero, in
 *   qualunque ordine e combinazione, senza auto-transizioni;
 * - avanzamenti fisici identici a quelli di riferimento per ogni fase (stesso evento, stessa
 *   destinazione, stesso ordine): contatto, perdita e timeout restano prioritari e non configurabili.
 * Ogni variante fuori da questo perimetro è rifiutata (mai ignorata in silenzio).
 */
export function validatePalleggioStoryboard(def: FundamentalShape): string[] {
  const errors: string[] = [];
  const free = PALLEGGIO_FREE_PHASES as readonly string[];
  if (!free.includes(def.initial)) {
    errors.push(`fase iniziale «${def.initial}» non supportata (ammesse: ${free.join(', ')})`);
  }
  for (const [id, step] of Object.entries(def.phases)) {
    const advance = step.advance as readonly Advance[];
    for (const a of advance.filter(isNominal)) {
      const what = a.when.kind === 'elapsed' ? `durata «${a.when.duration}»` : `evento «${a.when.event}»`;
      if (!free.includes(id)) errors.push(`fase «${id}»: avanzamento nominale (${what}) non supportato con il pallone nelle mani o perso`);
      else if (!free.includes(a.to)) errors.push(`fase «${id}»: avanzamento nominale (${what}) verso «${a.to}» non supportato (solo fasi con pallone libero)`);
      else if (a.to === id) errors.push(`fase «${id}»: auto-transizione (${what}) non supportata`);
    }
    const expected = PHYSICAL_ADVANCE[id] ?? [];
    const actual = advance.filter((a) => !isNominal(a)).map(physicalKey);
    if (actual.join('|') !== expected.join('|')) {
      errors.push(
        `fase «${id}»: transizioni fisiche non modificabili (attese [${expected.join(', ')}], ricevute [${actual.join(', ')}])`,
      );
    }
  }
  return errors;
}

{
  const errors = [...validateFundamental(definition), ...validatePalleggioStoryboard(definition)];
  if (errors.length) throw new Error(`Definizione del palleggio non valida: ${errors.join('; ')}`);
}

/** Definizione di riferimento del palleggio (immutabile, condivisa da tutti gli atleti). */
export const PALLEGGIO: PalleggioDefinition = deepFreeze(definition);

/**
 * Variante del palleggio (es. revisione di posture, tempi o avanzamenti nominali) senza modificare la
 * base né il controllore. Lancia un'eccezione se la variante è incoerente o non supportata.
 */
export function derivePalleggio(patch: DeepPartial<PalleggioDefinition>, base: PalleggioDefinition = PALLEGGIO): PalleggioDefinition {
  return deriveFundamental<PalleggioDefinition>(base, patch, validatePalleggioStoryboard);
}

/** Tavola dello storyboard per la fase corrente. */
export function palleggioStep(def: PalleggioDefinition, phase: PalleggioPhase): PalleggioStep {
  return def.phases[phase];
}
