import { absorbProfile } from '../controller/jump';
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
 * Fasi del palleggio in salto (KDP-72). Ciclo nominale: lowering → rest → raising → load → anticipate →
 * contact → push → release → land → (load se la ripetizione è ravvicinata, altrimenti lowering)…;
 * `recover` = palla persa (braccia verso il riposo, nessuna presa né forza).
 */
export type PalleggioPhase =
  | 'lowering'
  | 'rest'
  | 'raising'
  | 'load'
  | 'anticipate'
  | 'contact'
  | 'push'
  | 'release'
  | 'land'
  | 'recover';

/**
 * Parametri del gesto (unità SI). Valori del prototipo (KDP-69) più quelli del salto (KDP-72) e
 * dell'accompagnamento (KDP-73): `airTime` e `landDuration` sono stime da fotogrammi a 25 fps (0,04 s è
 * la risoluzione del campionamento, non una precisione biomeccanica); `loadDuration`, profondità,
 * angoli, quote ed estensione delle braccia sono calibrazione dell'avatar, non misure (vedi
 * `PALLEGGIO.source` e PALLEGGIO.md).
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
    /** Inclinazione all'indietro della schiena (giunto lombare) con il tronco in ricezione [rad]. */
    backLean: number;
    /** Inclinazione all'indietro della schiena in salto (tronco prevalentemente verticale) [rad]. */
    aerialLean: number;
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
    /**
     * Accompagnamento (`follow`): distanza spalla-polso della posa di estensione sopra la testa, in
     * frazione della lunghezza del braccio (1 = gomito bloccato). Calibrazione dell'avatar, non misura:
     * il video mostra braccia estese sopra la testa, non un angolo del gomito.
     */
    followReach: number;
    /** Accompagnamento: distanza minima dei palmi sotto la superficie del pallone in uscita [m]. */
    followClearance: number;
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
    /** Caricamento del salto: dall'inizio della flessione allo stacco (discesa + spinta). Calibrazione. */
    loadDuration: number;
    /** Durata del volo dallo stacco all'atterraggio (determina l'elevazione: g·t²/8). */
    airTime: number;
    /** Ammortizzazione dell'atterraggio: dal contatto dei piedi al ritorno in appoggio fermo. */
    landDuration: number;
    /** Mani alte dopo il rilascio (atterraggio); poi scendono solo se l'impatto è abbastanza lontano (`restWindow`). */
    highHold: number;
    /** Transizione dei palmi verso la posa alta (mani sopra la fronte) dopo il rilascio. */
    highBlend: number;
    /** Accompagnamento: durata dell'estensione dalla posa di rilascio alla posa estesa sopra la testa. */
    followDuration: number;
    /** Transizione delle gambe dall'appoggio bipodale del salto alla corsa. */
    legBlend: number;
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
  /**
   * Salto (quota verticale del corpo). Il bacino segue un riferimento cinematico (attuatore PD
   * dello slide `root_z`, spinta assistita dichiarata in athlete.xml): caricamento con profilo
   * continuo, volo balistico (accelerazione -g), atterraggio ammortizzato con velocità continua.
   */
  jump: {
    /** Abbassamento del bacino nel caricamento (ginocchia flesse) [m]. Calibrazione, non misura. */
    loadDepth: number;
    /** Frazione del caricamento dedicata alla discesa (il resto è la spinta fino allo stacco). */
    descentFraction: number;
    /** Anticipo del contatto rispetto all'apice del salto [s]: il pallone arriva nella fase ascendente. */
    contactBeforeApex: number;
    /** Flessione plantare (spinta di punta) allo stacco e in volo [rad]. */
    toePush: number;
    /** Variante a piedi a terra (`legs: 'absorb'`): abbassamento del bacino [m]. */
    absorbDepth: number;
    /** Durata della piegata [s] e suo termine dopo il contatto previsto [s]. */
    absorbDuration: number;
    absorbCushion: number;
    /** Durata dell'estensione di gambe che spinge il pallone [s]. */
    absorbPush: number;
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
    body: { trunk: 'upright', locomotion: 'run', legs: 'run' },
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
    body: { trunk: 'upright', locomotion: 'run', legs: 'run' },
    hands: 'rest',
    interaction: NO_INTERACTION,
    advance: [{ to: 'raising', when: { kind: 'event', event: 'catchSoon' } }],
  },
  raising: {
    id: 'raising',
    label: 'Risalita delle mani sopra la fronte',
    // Video 54,00–54,08: mani che salgono sopra la fronte con il tronco quasi verticale.
    body: { trunk: 'aerial', locomotion: 'receive', legs: 'run' },
    hands: 'toReady',
    blend: 'raiseDuration',
    interaction: NO_INTERACTION,
    advance: [
      { to: 'lowering', when: { kind: 'event', event: 'standDown' } },
      // Dopo un atterraggio con volo lungo: c'è tempo per abbassare le braccia e correre.
      { to: 'lowering', when: { kind: 'event', event: 'restWindow' } },
      // Il caricamento parte quando l'impatto previsto (alla quota di contatto in salto) è vicino.
      { to: 'load', when: { kind: 'event', event: 'jumpSoon' } },
    ],
  },
  load: {
    id: 'load',
    label: 'Caricamento delle gambe e stacco',
    // Video 54,00–54,08: ginocchia flesse, mani in salita; lo stacco chiude la fase.
    body: { trunk: 'aerial', locomotion: 'receive', legs: 'load' },
    hands: 'toReady',
    blend: 'loadDuration',
    interaction: NO_INTERACTION,
    advance: [
      { to: 'lowering', when: { kind: 'event', event: 'standDown' } },
      { to: 'anticipate', when: { kind: 'elapsed', duration: 'loadDuration' } },
    ],
  },
  anticipate: {
    id: 'anticipate',
    label: 'Volo ed estensione coordinata',
    // Video 54,12–54,44: fase aerea, tronco verticale, braccia alte in estensione verso il pallone.
    body: { trunk: 'aerial', locomotion: 'receive', legs: 'air' },
    hands: 'sync',
    interaction: NO_INTERACTION,
    advance: [
      { to: 'lowering', when: { kind: 'event', event: 'standDown' } },
      { to: 'contact', when: { kind: 'event', event: 'handBall' } },
    ],
  },
  contact: {
    id: 'contact',
    label: 'Contatto e frenata in volo',
    body: { trunk: 'aerial', locomotion: 'hold', legs: 'air' },
    hands: 'carry',
    interaction: { grip: true, assist: true, releaseOnSpeed: false },
    advance: [
      { to: 'land', when: { kind: 'event', event: 'ballRisingNoContact' } },
      { to: 'push', when: { kind: 'event', event: 'ballRising' } },
    ],
  },
  push: {
    id: 'push',
    label: 'Spinta in estensione',
    body: { trunk: 'aerial', locomotion: 'hold', legs: 'air' },
    hands: 'carry',
    interaction: { grip: true, assist: true, releaseOnSpeed: true },
    advance: [
      { to: 'release', when: { kind: 'event', event: 'releaseReady' } },
      { to: 'land', when: { kind: 'event', event: 'noHandBall' } },
    ],
  },
  release: {
    id: 'release',
    label: 'Rilascio e inizio dell\'accompagnamento',
    // Video 54,3–54,5: dopo il rilascio le braccia proseguono in estensione sopra la testa.
    body: { trunk: 'aerial', locomotion: 'hold', legs: 'air' },
    hands: 'follow',
    interaction: NO_INTERACTION,
    advance: [{ to: 'land', when: { kind: 'event', event: 'noHandBall' } }],
  },
  land: {
    id: 'land',
    label: 'Accompagnamento e atterraggio ammortizzato a braccia alte',
    // Video 54,52–54,76: atterraggio ammortizzato con le braccia ancora alte (accompagnamento che
    // prosegue dal rilascio); 54,84: nuova ripetizione. Dopo l'ammortizzazione l'atleta torna alla
    // corsa e può correggere la posizione (inseguimento); le braccia tornano alla posa di ricezione
    // con l'interpolazione di `raising`/`load` (`toReady`).
    body: { trunk: 'aerial', locomotion: 'receive', legs: 'run' },
    hands: 'follow',
    blend: 'highBlend',
    interaction: NO_INTERACTION,
    advance: [
      { to: 'lowering', when: { kind: 'event', event: 'standDown' } },
      // Pallone lontano: braccia giù e corsa per inseguirlo (riposo/corsa preservati).
      { to: 'lowering', when: { kind: 'event', event: 'chase' } },
      // Ripetizione ravvicinata: nuovo caricamento senza abbassare le mani.
      { to: 'load', when: { kind: 'event', event: 'jumpSoon' } },
      // Fine dell'atterraggio: mani alte in attesa (`raising`); scendono solo se il volo lo consente.
      { to: 'raising', when: { kind: 'elapsed', duration: 'highHold' } },
    ],
  },
  recover: {
    id: 'recover',
    label: 'Recupero della palla persa',
    body: { trunk: 'upright', locomotion: 'run', legs: 'run' },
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
    'Prototipo KDP-69/KDP-70 + revisione video KDP-72/KDP-73 (palleggio in salto, fotogrammi 53,92–55,16 s a ' +
    '25 fps, risoluzione 0,04 s). Dal video (osservazione qualitativa): sequenza caricamento → stacco → volo ' +
    'con braccia che si estendono sopra la testa nella spinta e nel rilascio → accompagnamento → atterraggio ' +
    'ammortizzato a braccia alte → ripetizione. Finestre stimate dai fotogrammi (risoluzione 0,04 s, non ' +
    'precisione biomeccanica): airTime ≈ fase aerea 54,12–54,44 s, landDuration ≈ 54,52–54,76 s. Calibrazione ' +
    "dell'avatar (non misure): loadDuration (inizio della discesa non osservato; vincolata dalla fisica), " +
    "profondità del caricamento, inclinazioni, quote, anticipo del contatto, estensione dell'accompagnamento " +
    '(followReach, followDuration, followClearance).',
  initial: 'raising',
  sequence: ['lowering', 'rest', 'raising', 'load', 'anticipate', 'contact', 'push', 'release', 'land', 'recover'],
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
      aerialLean: 0.04,
      neckExtension: 0.82,
      neckRest: 0.25,
      elbowSwivel: 0.4,
      retractDrop: 0.12,
      releaseDrop: 0.02,
      followReach: 0.95,
      followClearance: 0.03,
    },
    timing: {
      lowerDuration: 0.45,
      raiseDuration: 0.45,
      prepMargin: 0.25,
      contactGoal: 0.12,
      contactTimeout: 0.2,
      retractDecay: 0.05,
      horizontalBlend: 0.03,
      loadDuration: 0.4,
      airTime: 0.32,
      landDuration: 0.24,
      highHold: 0.45,
      highBlend: 0.12,
      followDuration: 0.1,
      legBlend: 0.3,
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
    jump: {
      loadDepth: 0.1,
      descentFraction: 0.6,
      contactBeforeApex: 0.03,
      toePush: 0.35,
      absorbDepth: 0.09,
      absorbDuration: 0.3,
      absorbCushion: 0.05,
      absorbPush: 0.24,
    },
    target: { headMultiple: 2, sigma: 1 / 3, maxDeviation: 1, seed: 20261214 },
    drift: { sigma: 0.12, max: 0.3, seed: 20261216, forcedSpeed: 2.0 },
  },
};

/** Fasi in cui il pallone è libero (le braccia si preparano, nessuna presa). */
export const PALLEGGIO_FREE_PHASES: readonly PalleggioPhase[] = ['lowering', 'rest', 'raising', 'load', 'anticipate', 'land'];

/**
 * Eventi fisici di USCITA dalla gestione verso il pallone libero (rilascio o rimbalzo): la loro
 * destinazione è configurabile tra le fasi con pallone libero (palleggio in salto: `land`; sul posto: `lowering`).
 */
export const PALLEGGIO_THROW_EXITS: readonly FundamentalEvent[] = ['ballRisingNoContact', 'noHandBall'];

/**
 * Eventi NOMINALI: avanzamenti delle braccia con il pallone libero, configurabili per variante (ordine,
 * destinazione, presenza). Insieme alle durate (`elapsed`) sono compilati nella regione `arms` della
 * statechart (`createSimMachine`). Tutti gli altri eventi sono FISICI (contatto, frenata, rilascio,
 * perdita, nuova palla): legati alla struttura della statechart, non modificabili da una variante.
 */
export const PALLEGGIO_NOMINAL_EVENTS: readonly FundamentalEvent[] = ['catchSoon', 'standDown', 'jumpSoon', 'chase', 'restWindow'];

type Advance = PalleggioStep['advance'][number];
const isNominal = (a: Advance) => a.when.kind === 'elapsed' || PALLEGGIO_NOMINAL_EVENTS.includes(a.when.event);
const isThrowExit = (a: Advance) => a.when.kind === 'event' && PALLEGGIO_THROW_EXITS.includes(a.when.event);
/** Chiave di confronto: le uscite verso il pallone libero si confrontano per evento (destinazione validata a parte). */
const physicalKey = (a: Advance) => (isThrowExit(a) ? `${a.when.kind === 'event' ? a.when.event : ''}→(libera)` : `${a.when.kind === 'event' ? a.when.event : 'elapsed'}→${a.to}`);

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
    for (const a of advance.filter(isThrowExit)) {
      if (!free.includes(a.to)) errors.push(`fase «${id}»: uscita dopo il rilascio verso «${a.to}» non supportata (solo fasi con pallone libero)`);
    }
    const expected = PHYSICAL_ADVANCE[id] ?? [];
    const actual = advance.filter((a) => !isNominal(a)).map(physicalKey);
    if (actual.join('|') !== expected.join('|')) {
      errors.push(
        `fase «${id}»: transizioni fisiche non modificabili (attese [${expected.join(', ')}], ricevute [${actual.join(', ')}])`,
      );
    }
  }
  const { timing, jump, posture } = def.params as unknown as PalleggioParams;
  const follows = Object.values(def.phases).some((p) => (p as unknown as PalleggioStep).hands === 'follow');
  if (follows) {
    if (!(posture.followReach > 0 && posture.followReach <= 1)) errors.push(`accompagnamento: followReach fuori da (0, 1] (${posture.followReach})`);
    if (!(posture.followClearance >= 0)) errors.push(`accompagnamento: followClearance non valida (${posture.followClearance})`);
    if (!(timing.followDuration > 0)) errors.push(`accompagnamento: followDuration deve essere positiva (${timing.followDuration})`);
  }
  if (jump) {
    if (!(jump.descentFraction > 0 && jump.descentFraction < 1)) errors.push(`salto: descentFraction fuori da (0, 1) (${jump.descentFraction})`);
    if (!(jump.loadDepth >= 0)) errors.push(`salto: loadDepth non valida (${jump.loadDepth})`);
    // Discesa in appoggio: accelerazione di picco del profilo cosinusoidale sotto 9 m/s² (< g).
    const L1 = timing.loadDuration * jump.descentFraction;
    if (L1 > 0 && (jump.loadDepth * Math.PI * Math.PI) / (2 * L1 * L1) > 9) {
      errors.push(`salto: discesa troppo rapida (loadDepth ${jump.loadDepth} m in ${L1.toFixed(3)} s supera g)`);
    }
    if (!(jump.contactBeforeApex >= 0 && jump.contactBeforeApex <= timing.airTime / 2)) {
      errors.push(`salto: contactBeforeApex fuori da [0, airTime/2] (${jump.contactBeforeApex})`);
    }
    const jumps = Object.values(def.phases).some((p) => (p as unknown as PalleggioStep).body.legs === 'load');
    if (jumps && !(timing.loadDuration > 0 && timing.airTime > 0 && timing.landDuration > 0)) {
      errors.push('salto: loadDuration, airTime e landDuration devono essere positivi');
    }
  }
  return errors;
}

/**
 * Fasi raggiungibili dello storyboard: dalla fase iniziale e dal recupero (una perdita è possibile in
 * qualunque fase), seguendo tutti gli avanzamenti (nominali e fisici).
 */
export function reachablePhases(def: PalleggioDefinition): PalleggioPhase[] {
  const seen = new Set<PalleggioPhase>();
  const stack: PalleggioPhase[] = [def.initial, 'recover'];
  while (stack.length) {
    const p = stack.pop()!;
    if (seen.has(p)) continue;
    seen.add(p);
    for (const a of def.phases[p].advance) stack.push(a.to);
  }
  return def.sequence.filter((p) => seen.has(p));
}

/** Grandezze derivate del salto per un'accelerazione di gravità `g` (unità SI). */
export interface PalleggioJump {
  /** Lo storyboard contiene una fase che avvia il salto (`legs: 'load'`). */
  enabled: boolean;
  /** Velocità verticale del bacino allo stacco = g·airTime/2 [m/s]. */
  takeoffSpeed: number;
  /** Elevazione del bacino all'apice rispetto allo stacco = g·airTime²/8 [m]. */
  rise: number;
  /** Elevazione del bacino all'istante di contatto previsto (contactBeforeApex prima dell'apice) [m]. */
  contactLift: number;
  /** Anticipo dell'avvio del caricamento rispetto all'impatto previsto [s]. */
  lead: number;
}

/** Lo storyboard contiene un salto? La definizione è immutabile: si visita una volta sola. */
const jumpEnabled = new WeakMap<PalleggioDefinition, boolean>();

function hasJump(def: PalleggioDefinition): boolean {
  let on = jumpEnabled.get(def);
  if (on === undefined) jumpEnabled.set(def, (on = reachablePhases(def).some((p) => def.phases[p].body.legs === 'load')));
  return on;
}

export function palleggioJump(def: PalleggioDefinition, g: number): PalleggioJump {
  const { timing, jump } = def.params;
  const enabled = hasJump(def);
  const takeoffSpeed = (g * timing.airTime) / 2;
  const rise = (g * timing.airTime * timing.airTime) / 8;
  const c = jump.contactBeforeApex;
  const lead = timing.loadDuration + timing.airTime / 2 - c;
  // A piedi a terra le gambe sono ancora piegate quando il pallone arriva: le mani lo attendono più in basso.
  const absorbLift = def.phases.load.body.legs === 'absorb' ? absorbProfile(lead, def, lead).lift : 0;
  return {
    enabled,
    takeoffSpeed,
    rise,
    contactLift: enabled ? rise - 0.5 * g * c * c : absorbLift,
    lead,
  };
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

/**
 * Palleggio con i piedi a terra: stesse fasi e stessi tempi di quello in salto, ma le gambe ammortizzano
 * l'arrivo del pallone e lo spingono con una piegata contenuta, senza stacco.
 */
export function palleggioPiediATerra(base: PalleggioDefinition = PALLEGGIO): PalleggioDefinition {
  return derivePalleggio(
    {
      source: `${base.source} — variante a piedi a terra.`,
      phases: { load: { body: { legs: 'absorb' } }, anticipate: { body: { locomotion: 'hold' } } },
    },
    base,
  );
}

/**
 * Palleggio sul posto (comportamento del prototipo prima di KDP-72) come variante dello storyboard:
 * nessuna fase di salto raggiungibile (`raising` → `anticipate` dopo `raiseDuration`, rilascio →
 * `lowering`), gambe sempre in corsa, tronco inclinato in ricezione (`backLean`). Stesso controllore,
 * stessa statechart: cambia soltanto la definizione.
 */
export function palleggioSulPosto(base: PalleggioDefinition = PALLEGGIO): PalleggioDefinition {
  const receive = (locomotion: 'receive' | 'hold') => ({ trunk: 'receive' as const, locomotion, legs: 'run' as const });
  return derivePalleggio(
    {
      source: `${base.source} — variante sul posto (senza salto).`,
      phases: {
        raising: {
          body: receive('receive'),
          advance: [
            { to: 'lowering', when: { kind: 'event', event: 'standDown' } },
            { to: 'anticipate', when: { kind: 'elapsed', duration: 'raiseDuration' } },
          ],
        },
        anticipate: { body: receive('receive') },
        contact: {
          body: receive('hold'),
          advance: [
            { to: 'lowering', when: { kind: 'event', event: 'ballRisingNoContact' } },
            { to: 'push', when: { kind: 'event', event: 'ballRising' } },
          ],
        },
        push: {
          body: receive('hold'),
          advance: [
            { to: 'release', when: { kind: 'event', event: 'releaseReady' } },
            { to: 'lowering', when: { kind: 'event', event: 'noHandBall' } },
          ],
        },
        // Rilascio del prototipo: mani ferme sotto l'ultima quota (nessun accompagnamento in estensione).
        release: { body: receive('hold'), hands: 'separate', advance: [{ to: 'lowering', when: { kind: 'event', event: 'noHandBall' } }] },
      },
    },
    base,
  );
}
