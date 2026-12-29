import { deepFreeze, validateFundamental, type DeepReadonly, type FundamentalDefinition, type PhaseStep } from './contract';

/**
 * Fasi della schiacciata (KDP-78): rincorsa → stacco → caricamento del braccio → colpo → impatto →
 * chiusura, poi le braccia tornano al riposo (`lowering`). La variante senza rincorsa usa le stesse fasi:
 * cambia solo il tratto percorso, braccia e testa sono identiche.
 */
export type SpikePhase = 'approach' | 'takeoff' | 'cock' | 'swing' | 'hit' | 'finish';

/** Posa del braccio nello spazio giunti: abduzione, flessione, rotazione, gomito, polso (flessione), adduzione. */
export interface SpikeArm {
  abd: number;
  flex: number;
  rot: number;
  elbow: number;
  wristFlex: number;
  add: number;
}

/** Scostamento di anche e ginocchia in volo rispetto alla gamba dello stacco [rad]. */
export interface SpikeLegs {
  hip: number;
  knee: number;
}

/** Braccio che colpisce (`hit`) e braccio di bilanciamento (`guide`): il lato dipende dalla mano del giocatore. */
export interface SpikeArms {
  hit: SpikeArm;
  guide: SpikeArm;
}

export type SpikeKey = 'ready' | 'backswing' | 'drive' | 'reach' | 'cock' | 'whip' | 'contact' | 'through' | 'finish';

/** Scostamento di una gamba dalla posa di riferimento: flessione d'anca, ginocchio, abduzione d'anca [rad]. */
export interface SpikeLegStyle {
  hip: number;
  knee: number;
  abd: number;
}

export type SpikeLegStage = 'cock' | 'contact' | 'through' | 'landing';
export type SpikeShift = 'cock' | 'whip' | 'through' | 'finish';

/**
 * Ciò che distingue un'esecuzione dall'altra oltre ai parametri numerici del gesto. Nullo nella
 * definizione di riferimento; `varySpike` lo estrae a ogni schiacciata.
 */
export interface SpikeStyle {
  /** Inclinazione laterale del busto (`lombare_lat`) e scostamento del collo nelle pose chiave [rad]. */
  trunkSide: Record<SpikeKey, number>;
  neck: Record<SpikeKey, number>;
  /** Gambe sinistra e destra in volo e alla ricaduta. */
  legs: Record<SpikeLegStage, { sx: SpikeLegStyle; dx: SpikeLegStyle }>;
  /** Anticipo o ritardo delle pose chiave [s]. */
  shift: Record<SpikeShift, number>;
  /** Direzione della rincorsa rispetto allo sguardo (> 0 antioraria) e orientamento del corpo al colpo [rad]. */
  approachAngle: number;
  bodyYaw: number;
  /** Errore di mira: scostamento della palla dal punto ideale sulla mano [m]. */
  aim: { x: number; y: number };
}

export interface SpikeParams {
  style: SpikeStyle;
  /** Pose chiave [rad], nell'ordine in cui il gesto le attraversa. */
  poses: Record<SpikeKey, SpikeArms>;
  /** Inclinazione all'indietro del tronco [rad] (negativa = in avanti) nelle stesse pose. */
  trunk: Record<SpikeKey, number>;
  /** Inclinazione all'indietro della testa nel mondo [rad], tenuta dal caricamento alla chiusura. */
  head: Record<'cock' | 'contact' | 'through', number>;
  /** Il braccio che colpisce è dietro la testa questo tempo dopo lo stacco [s]. */
  windDelay: number;
  /** Gambe in volo: talloni raccolti dietro nel caricamento, gambe avanti nella chiusura. */
  legs: Record<'cock' | 'contact' | 'through', SpikeLegs>;
  swing: {
    /** Velocità angolari del braccio che colpisce all'impatto, in proporzione (flessione, gomito, polso). */
    direction: { flex: number; elbow: number; wristFlex: number };
    /** Rapporto pallone/mano di un urto parzialmente elastico fra il braccio e il pallone. */
    ballToHand: number;
    handSpeedMin: number;
    handSpeedMax: number;
    /** Contributo di tronco e avanzamento in volo alla velocità della mano [m/s]. */
    carriedSpeed: number;
  };
  jump: {
    loadDepth: number;
    /** Frazione di `loadDuration` usata per la discesa. */
    descentFraction: number;
    toePush: number;
    /** Distanza fra i piedi in avanti allo stacco: avanza quello opposto al braccio che colpisce [m]. */
    stagger: number;
  };
  timing: {
    /** Ritorno delle braccia indietro durante la rincorsa. */
    backswingDuration: number;
    /** Piegata e spinta: le braccia passano da dietro a in alto. */
    loadDuration: number;
    airTime: number;
    landDuration: number;
    cockDuration: number;
    /** Colpo per la palla più veloce e per la più lenta: la potenza è la velocità del braccio. */
    swingDurationFast: number;
    swingDurationSlow: number;
    finishDuration: number;
    swingTimeout: number;
    /** Anticipo massimo sull'impatto con cui parte la rincorsa. */
    approachLead: number;
  };
  approach: {
    /** Avanzamento orizzontale in volo: la rincorsa prosegue nella parabola del salto [m/s]. */
    leapSpeed: number;
    /** Limite dell'avanzamento in volo quando deve correggere un ritardo o uno scarto [m/s]. */
    leapSpeedMax: number;
    /** Lunghezza della rincorsa prima dello stacco: chi è più avanti arretra, se c'è tempo [m]. */
    runUp: number;
    /** Distanza percorsa nella piegata, dal piantarsi dei piedi allo stacco [m]. */
    plantDistance: number;
    /** Distanza della palla davanti al giocatore fermo con cui l'alzata la colloca [m]. */
    distance: number;
    /** Sotto questo spostamento del corpo non c'è rincorsa (variante sulla verticale) [m]. */
    standingDistance: number;
    /** Velocità orizzontale della palla oltre la quale non è «piuttosto verticale» [m/s]. */
    standingSpeed: number;
  };
  setUp: {
    /** Apice dell'alzata [m]. */
    apex: number;
    /** Quota di una palla da schiacciare valida [m]. */
    minHeight: number;
    maxHeight: number;
  };
  shot: {
    /** σ dell'angolo orizzontale [rad] (3σ = 45°) e limite. */
    azimuthSigma: number;
    azimuthMax: number;
    /** Arco visivo entro cui si sceglie il bersaglio [rad]. */
    targetArc: number;
    /** σ della direzione verticale [rad] e intervallo ammesso (0 = parallela, negativo = verso terra). */
    elevationSigma: number;
    elevationMin: number;
    /** Velocità media a 0° e a `elevationMin`, e σ [m/s]. */
    speedFlat: number;
    speedSteep: number;
    speedSigma: number;
    /** Aumento della velocità del pallone dato dalla chiusura del busto e dallo slancio delle gambe. */
    trunkPower: number;
    /** Deflessione orizzontale per metro di decentramento mano–palla [rad/m]. */
    offCentreGain: number;
    /** Quota a cui si mira il ricevitore (piano del bagher) [m]. */
    receiveHeight: number;
  };
  defence: {
    /** Distanza minima dall'impatto a cui si avvicina un difensore [m]. */
    minDistance: number;
    /** Apertura fra chi aspetta il colpo e chi copre l'altro lato [rad]. */
    coverAngle: number;
    /** Il piano degli avambracci sta davanti al bacino di [m]. */
    platformReach: number;
  };
}

export type SpikeTiming = keyof SpikeParams['timing'];
export type SpikeStep = DeepReadonly<PhaseStep<SpikePhase | 'lowering', SpikeTiming>>;
type SpikeFundamental = Omit<FundamentalDefinition<SpikePhase, SpikeParams>, 'phases'> & {
  phases: Record<SpikePhase, PhaseStep<SpikePhase | 'lowering', SpikeTiming>>;
  exits: readonly string[];
};
export type SpikeDefinition = DeepReadonly<SpikeFundamental> & { readonly source: string };

export const SPIKE_FREE_PHASES: readonly SpikePhase[] = ['approach', 'takeoff', 'cock', 'swing', 'finish'];
export const SPIKE_PREP_PHASES: readonly SpikePhase[] = ['approach', 'takeoff', 'cock', 'swing'];
const PHASE_IDS: ReadonlySet<string> = new Set<SpikePhase>([...SPIKE_FREE_PHASES, 'hit']);
export const isSpikePhase = (p: string | null | undefined): p is SpikePhase => p != null && PHASE_IDS.has(p);

const NONE = { grip: false, assist: false, releaseOnSpeed: false } as const;
const standDown = { to: 'lowering', when: { kind: 'event', event: 'standDown' } } as const;
const KMH = 1 / 3.6;
const DEG = Math.PI / 180;

const definition: SpikeFundamental & { source: string } = {
  id: 'schiacciata',
  name: 'Schiacciata',
  source:
    'Video KDP-79: 15N1JG8vEbDNR-ylDtAuQJQ8GAm7I-6Wu (vista laterale al rallentatore: braccia indietro, ' +
    'entrambe avanti-alto allo stacco, braccio libero teso alla palla, gomito alto, talloni raccolti, frustata, ' +
    'braccio libero all\'addome, chiusura a busto piegato), 1cMMmi0_Q6FnEhb0cocSTXK2M3-y4YcoF (stessa sequenza ' +
    'vista da dietro) e 17-Bmxs2TGCtlxtPKoS4n1YLw7RqNmvQS (rincorsa e salto in avanti in allenamento). ' +
    'Braccio che colpisce piegato dietro la testa, accanto all\'orecchio, fino alla frustata (indicazione KDP-79). ' +
    'Angoli, tempi e quote sono calibrazione dell\'avatar, non misure.',
  initial: 'approach',
  sequence: ['approach', 'takeoff', 'cock', 'swing', 'hit', 'finish'],
  exits: ['lowering'],
  phases: {
    approach: {
      id: 'approach',
      label: 'Rincorsa, braccia indietro',
      body: { trunk: 'forward', locomotion: 'run', legs: 'run' },
      hands: 'spike',
      blend: 'backswingDuration',
      interaction: NONE,
      advance: [standDown, { to: 'takeoff', when: { kind: 'event', event: 'takeoffSoon' } }],
    },
    takeoff: {
      id: 'takeoff',
      label: 'Piegata, spinta e stacco',
      // A terra il corpo completa rotazione e ultimo aggiustamento; in volo il coordinatore lo tiene fermo.
      body: { trunk: 'aerial', locomotion: 'receive', legs: 'air' },
      hands: 'spike',
      blend: 'loadDuration',
      interaction: NONE,
      advance: [{ to: 'cock', when: { kind: 'event', event: 'cockSoon' } }],
    },
    cock: {
      id: 'cock',
      label: 'Volo: gomito alto dietro la testa',
      body: { trunk: 'aerial', locomotion: 'hold', legs: 'air' },
      hands: 'spike',
      blend: 'cockDuration',
      interaction: NONE,
      advance: [{ to: 'swing', when: { kind: 'event', event: 'swingSoon' } }],
    },
    swing: {
      id: 'swing',
      label: 'Colpo a braccio disteso',
      body: { trunk: 'aerial', locomotion: 'hold', legs: 'air' },
      hands: 'spike',
      interaction: NONE,
      advance: [
        { to: 'hit', when: { kind: 'event', event: 'spikeBall' } },
        // Palla non toccata: il movimento si chiude comunque.
        { to: 'finish', when: { kind: 'elapsed', duration: 'swingTimeout' } },
      ],
    },
    hit: {
      id: 'hit',
      label: 'Impatto della mano sul pallone',
      body: { trunk: 'aerial', locomotion: 'hold', legs: 'air' },
      hands: 'spike',
      interaction: NONE,
      advance: [{ to: 'finish', when: { kind: 'event', event: 'noHandBall' } }],
    },
    finish: {
      id: 'finish',
      label: 'Chiusura del braccio e atterraggio',
      body: { trunk: 'forward', locomotion: 'hold', legs: 'air' },
      hands: 'spike',
      blend: 'finishDuration',
      interaction: NONE,
      advance: [{ to: 'lowering', when: { kind: 'elapsed', duration: 'finishDuration' } }],
    },
  },
  params: {
    style: {
      trunkSide: { ready: 0, backswing: 0, drive: 0, reach: 0, cock: 0, whip: 0, contact: 0, through: 0, finish: 0 },
      neck: { ready: 0, backswing: 0, drive: 0, reach: 0, cock: 0, whip: 0, contact: 0, through: 0, finish: 0 },
      legs: {
        cock: { sx: { hip: 0, knee: 0, abd: 0 }, dx: { hip: 0, knee: 0, abd: 0 } },
        contact: { sx: { hip: 0, knee: 0, abd: 0 }, dx: { hip: 0, knee: 0, abd: 0 } },
        through: { sx: { hip: 0, knee: 0, abd: 0 }, dx: { hip: 0, knee: 0, abd: 0 } },
        landing: { sx: { hip: 0, knee: 0, abd: 0 }, dx: { hip: 0, knee: 0, abd: 0 } },
      },
      shift: { cock: 0, whip: 0, through: 0, finish: 0 },
      approachAngle: 0,
      bodyYaw: 0,
      aim: { x: 0, y: 0 },
    },
    poses: {
      ready: {
        hit: { abd: 0.2, flex: 0.25, rot: 0, elbow: 1.3, wristFlex: 0, add: 0 },
        guide: { abd: 0.2, flex: 0.25, rot: 0, elbow: 1.3, wristFlex: 0, add: 0 },
      },
      // Stacco: le due braccia tese ruotano insieme da dietro il bacino a sopra la testa e lì si arrestano.
      backswing: {
        hit: { abd: 0.25, flex: -1.1, rot: 0, elbow: 0.05, wristFlex: 0, add: 0 },
        guide: { abd: 0.25, flex: -1.1, rot: 0, elbow: 0.05, wristFlex: 0, add: 0 },
      },
      drive: {
        hit: { abd: 0.2, flex: 0, rot: 0, elbow: 0.05, wristFlex: 0, add: 0 },
        guide: { abd: 0.2, flex: 0, rot: 0, elbow: 0.05, wristFlex: 0, add: 0 },
      },
      reach: {
        hit: { abd: 0.15, flex: 2.95, rot: 0, elbow: 0.08, wristFlex: 0, add: 0 },
        guide: { abd: 0.15, flex: 2.95, rot: 0, elbow: 0.08, wristFlex: 0, add: 0 },
      },
      cock: {
        hit: { abd: 0.05, flex: 2.97, rot: 0.24, elbow: 1.4, wristFlex: -0.45, add: -0.1 },
        guide: { abd: 0.05, flex: 2.15, rot: 0, elbow: 0.08, wristFlex: 0, add: 0 },
      },
      whip: {
        hit: { abd: 0.02, flex: 3.0, rot: 0.23, elbow: 1.35, wristFlex: -0.55, add: -0.05 },
        guide: { abd: 0.15, flex: 1.35, rot: 0, elbow: 0.9, wristFlex: 0, add: 0.15 },
      },
      contact: {
        hit: { abd: 0.05, flex: 2.7, rot: 0, elbow: 0.3, wristFlex: 0.1, add: 0 },
        guide: { abd: 0.25, flex: 0.6, rot: 0.2, elbow: 1.85, wristFlex: 0.2, add: 0.2 },
      },
      // Dopo l'impatto il braccio libero si distende lungo il fianco, un po' aperto, per l'equilibrio in ricaduta.
      through: {
        hit: { abd: -0.05, flex: 1.5, rot: 0.2, elbow: 0.15, wristFlex: 0.8, add: 0.35 },
        guide: { abd: 0.35, flex: 0.4, rot: 0.15, elbow: 1.0, wristFlex: 0.1, add: 0.1 },
      },
      finish: {
        hit: { abd: -0.1, flex: 0.4, rot: 0.3, elbow: 0.35, wristFlex: 0.5, add: 0.6 },
        guide: { abd: 0.4, flex: 0.1, rot: 0, elbow: 0.1, wristFlex: 0, add: 0 },
      },
    },
    trunk: { ready: -0.2, backswing: -0.5, drive: -0.35, reach: 0.12, cock: 0.42, whip: 0.28, contact: -0.06, through: -0.66, finish: -0.6 },
    head: { cock: 0.95, contact: 1.25, through: 0.85 },
    windDelay: 0.11,
    legs: { cock: { hip: -0.45, knee: 1.8 }, contact: { hip: -0.04, knee: -0.05 }, through: { hip: 0.32, knee: -0.25 } },
    swing: { direction: { flex: -6, elbow: -22, wristFlex: 14 }, ballToHand: 1.35, handSpeedMin: 5, handSpeedMax: 24, carriedSpeed: 5 },
    jump: { loadDepth: 0.3, descentFraction: 2 / 3, toePush: 0.4, stagger: 0.4 },
    timing: {
      backswingDuration: 0.35,
      loadDuration: 0.6,
      // Elevazione g·airTime²/8 ≈ 1,10 m: il 30% in meno di KDP-79.
      airTime: 0.945,
      landDuration: 0.3,
      cockDuration: 0.25,
      swingDurationFast: 0.13,
      swingDurationSlow: 0.19,
      finishDuration: 0.7,
      /** Senza contatto il colpo si chiude comunque dopo questo tempo. */
      swingTimeout: 0.3,
      approachLead: 2.2,
    },
    approach: { leapSpeed: 1.3, leapSpeedMax: 2.4, runUp: 2.2, plantDistance: 0.9, distance: 2.2, standingDistance: 0.45, standingSpeed: 1.2 },
    setUp: { apex: 8.6, minHeight: 2.75, maxHeight: 4 },
    shot: {
      azimuthSigma: 30 * DEG,
      azimuthMax: 90 * DEG,
      targetArc: 60 * DEG,
      elevationSigma: 10 * DEG,
      elevationMin: -60 * DEG,
      speedFlat: 30 * KMH,
      speedSteep: 130 * KMH,
      speedSigma: 10 * KMH,
      trunkPower: 0.15,
      offCentreGain: 1.2,
      receiveHeight: 1.0,
    },
    defence: { minDistance: 2.2, coverAngle: 45 * DEG, platformReach: 0.6 },
  },
};

{
  const errors = validateFundamental(definition);
  if (errors.length) throw new Error(`Definizione della schiacciata non valida: ${errors.join('; ')}`);
}

/** Definizione di riferimento della schiacciata (immutabile, condivisa). */
export const SPIKE: SpikeDefinition = deepFreeze(definition);
