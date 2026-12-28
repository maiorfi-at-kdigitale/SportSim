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

export interface SpikeParams {
  /** Pose chiave [rad]: `hit` è il braccio destro (che colpisce), `guide` il sinistro. */
  poses: {
    backswing: { hit: SpikeArm; guide: SpikeArm };
    cock: { hit: SpikeArm; guide: SpikeArm };
    contact: { hit: SpikeArm; guide: SpikeArm };
    finish: { hit: SpikeArm; guide: SpikeArm };
  };
  /** Inclinazione all'indietro del tronco [rad] (negativa = in avanti). */
  trunk: { approach: number; cock: number; contact: number; finish: number };
  jump: {
    loadDepth: number;
    /** Frazione di `loadDuration` usata per la discesa. */
    descentFraction: number;
    toePush: number;
    /** Anticipo del contatto rispetto all'apice [s]. */
    contactBeforeApex: number;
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
    /** Deflessione orizzontale per metro di decentramento mano–palla [rad/m]. */
    offCentreGain: number;
    /** Quota a cui si mira il ricevitore (piano del bagher) [m]. */
    receiveHeight: number;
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
    'Video KDP-78: 1AQtSPI4mWQM39UKHnddtwir5mmidjL9m (rallentatore di due schiacciate: braccio libero puntato ' +
    'alla palla, gomito alto dietro la testa, colpo a braccio disteso sopra e davanti, chiusura verso il fianco ' +
    'opposto) e 1Np5J_mPOps3yiwfPiTcUeNWhROgdzPRi (rincorsa: passi crescenti, braccia indietro fino al picco, ' +
    'poi in basso e in alto allo stacco). Angoli, tempi e quote sono calibrazione dell\'avatar, non misure.',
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
    poses: {
      backswing: {
        hit: { abd: 0.25, flex: -0.75, rot: 0, elbow: 0.2, wristFlex: 0, add: 0 },
        guide: { abd: 0.25, flex: -0.75, rot: 0, elbow: 0.2, wristFlex: 0, add: 0 },
      },
      cock: {
        hit: { abd: 0.55, flex: 2.25, rot: -0.3, elbow: 2.2, wristFlex: -0.35, add: 0 },
        guide: { abd: 0.05, flex: 2.35, rot: 0, elbow: 0.15, wristFlex: 0, add: 0 },
      },
      contact: {
        hit: { abd: 0, flex: 2.65, rot: 0, elbow: 0.15, wristFlex: 0, add: 0 },
        guide: { abd: 0.2, flex: 0.9, rot: 0, elbow: 1.5, wristFlex: 0, add: 0 },
      },
      finish: {
        hit: { abd: -0.1, flex: 0.55, rot: 0.3, elbow: 0.45, wristFlex: 0.7, add: 0.55 },
        guide: { abd: 0.25, flex: 0.2, rot: 0, elbow: 1.3, wristFlex: 0, add: 0 },
      },
    },
    trunk: { approach: -0.3, cock: 0.25, contact: 0.05, finish: -0.45 },
    jump: { loadDepth: 0.48, descentFraction: 2 / 3, toePush: 0.4, contactBeforeApex: 0.05 },
    timing: {
      backswingDuration: 0.5,
      loadDuration: 0.76,
      airTime: 1.13,
      landDuration: 0.3,
      cockDuration: 0.3,
      swingDurationFast: 0.14,
      swingDurationSlow: 0.22,
      finishDuration: 0.55,
      /** Senza contatto il colpo si chiude comunque dopo questo tempo. */
      swingTimeout: 0.32,
      approachLead: 2,
    },
    approach: { distance: 1, standingDistance: 0.45, standingSpeed: 1.2 },
    setUp: { apex: 8.6, minHeight: 3, maxHeight: 4 },
    shot: {
      azimuthSigma: 15 * DEG,
      azimuthMax: 45 * DEG,
      targetArc: 60 * DEG,
      elevationSigma: 10 * DEG,
      elevationMin: -60 * DEG,
      speedFlat: 30 * KMH,
      speedSteep: 130 * KMH,
      speedSigma: 10 * KMH,
      offCentreGain: 1.2,
      receiveHeight: 1.0,
    },
  },
};

{
  const errors = validateFundamental(definition);
  if (errors.length) throw new Error(`Definizione della schiacciata non valida: ${errors.join('; ')}`);
}

/** Definizione di riferimento della schiacciata (immutabile, condivisa). */
export const SPIKE: SpikeDefinition = deepFreeze(definition);
