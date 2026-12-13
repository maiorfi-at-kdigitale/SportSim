/**
 * Configurazione tipizzata del prototipo. Unità SI, MuJoCo Z-up.
 * I valori geometrici e di massa devono coincidere con `athlete.xml`:
 * il test `model.test.ts` li confronta con il modello compilato dal solver.
 */
export interface SimulationConfig {
  /** Passo fisso del solver [s]. Non cambia con la velocità di riproduzione. */
  dt: number;
  gravity: number;
  /** Massimo numero di passi fisici eseguiti per singolo frame di rendering. */
  maxSubstepsPerFrame: number;
  /** Massimo tempo reale accumulabile per frame [s]: oltre viene scartato (niente recuperi illimitati). */
  maxFrameDelta: number;
  athlete: {
    nominalHeight: number;
    nominalMass: number;
    /** Frequenza dei passi di corsa [passi/s] (un passo = un appoggio). */
    stepFrequency: number;
    /** Frazione del passo in appoggio monopodalico; il resto è volo (entrambi i piedi staccati). */
    stanceFraction: number;
    /** Flessione del ginocchio d'appoggio all'atterraggio e allo stacco [rad]. */
    touchdownKnee: number;
    /** Flessione aggiuntiva dell'anca nell'oscillazione della gamba libera [rad]. */
    hipSwing: number;
    /** Flessione aggiuntiva del ginocchio nell'oscillazione (calcio del tallone) [rad]. */
    kneeLift: number;
    /** Flessione plantare della spinta di punta allo stacco [rad]. */
    toePush: number;
    /** Apertura dei gomiti: rotazione del gomito attorno alla retta spalla-polso [rad]. */
    elbowSwivel: number;
  };
  ball: {
    radius: number;
    mass: number;
    /** Quota iniziale del centro del pallone (lasciato cadere da fermo) [m]. */
    initialHeight: number;
  };
  juggle: {
    /** Moltiplicatore di H per il target sopra la sommità della testa (target = zTesta + k*H). */
    targetHeadMultiple: number;
    /** Distanza verticale palmo-centro pallone in presa [m]. */
    palmBelowBall: number;
    /** Semi-distanza laterale delle mani rispetto all'asse del pallone [m]. */
    palmHalfSpacing: number;
    /** Quota del centro pallone a cui le mani lo attendono [m]. */
    catchHeight: number;
    /** Escursione verticale massima del pallone in frenata [m]. */
    cushionDepth: number;
    /** Corsa verticale della spinta dal punto più basso al rilascio [m]. */
    pushStroke: number;
    /** Rigidezza [N/m] e smorzamento [N/(m/s)] dell'assistenza orizzontale in presa. */
    assistKp: number;
    assistKd: number;
    /** Limite dell'assistenza orizzontale (solo in presa) [N]. */
    assistMaxHorizontal: number;
    /** Anticipo [s] con cui i palmi iniziano a scendere incontro al pallone. */
    syncTime: number;
    /** Frazione della velocità del pallone raggiunta dai palmi all'impatto. */
    syncRatio: number;
    /** Discesa massima dei palmi durante la sincronizzazione [m]. */
    syncDepth: number;
    /** Costante di tempo [s] con cui l'accelerazione di spinta si annulla vicino a vRel. */
    pushTaper: number;
    /** Accelerazione massima pianificata per il pallone in contatto [m/s²]. */
    maxPlanAcceleration: number;
    /** Quota nominale del centro pallone al rilascio (catchHeight - cushionDepth + pushStroke) [m]. */
    releaseHeight: number;
    /** Obiettivo progettuale di contatto [s]. */
    contactGoal: number;
    /** Timeout massimo di contatto: oltre si segnala mancato rilancio [s]. */
    contactTimeout: number;
    /** Massima velocità di rilascio ammessa: oltre il target è irraggiungibile [m/s]. */
    maxReleaseSpeed: number;
    /** Limite di forza della presa: oltre, la presa viene rilasciata e l'evento registrato [N]. */
    gripForceLimit: number;
    /** Frazione di passo con cui si anticipa il rilascio (compensa la discretizzazione) [passi]. */
    releaseLeadSteps: number;
  };
  telemetry: {
    capacity: number;
    cycleCapacity: number;
  };
}

export const DEFAULT_CONFIG: SimulationConfig = {
  dt: 0.001,
  gravity: 9.81,
  maxSubstepsPerFrame: 100,
  maxFrameDelta: 0.1,
  athlete: {
    nominalHeight: 1.8,
    nominalMass: 75.35,
    stepFrequency: 2.7,
    stanceFraction: 0.65,
    touchdownKnee: 0.35,
    hipSwing: 0.5,
    kneeLift: 1.3,
    toePush: 0.3,
    elbowSwivel: 0.4,
  },
  ball: {
    radius: 0.105,
    mass: 0.27,
    initialHeight: 3.0,
  },
  juggle: {
    targetHeadMultiple: 2,
    palmBelowBall: 0.112,
    palmHalfSpacing: 0.1,
    catchHeight: 2.1,
    cushionDepth: 0.1,
    pushStroke: 0.16,
    assistKp: 2000,
    assistKd: 60,
    assistMaxHorizontal: 40,
    syncTime: 0.05,
    syncRatio: 0.5,
    syncDepth: 0.08,
    pushTaper: 0.012,
    maxPlanAcceleration: 400,
    releaseHeight: 2.12,
    contactGoal: 0.12,
    contactTimeout: 0.2,
    maxReleaseSpeed: 12,
    gripForceLimit: 400,
    releaseLeadSteps: 0.5,
  },
  telemetry: {
    capacity: 36000,
    cycleCapacity: 512,
  },
};

/** Velocità verticale di rilascio per raggiungere zTarget partendo da z (previsione balistica). */
export function releaseSpeed(g: number, zTarget: number, z: number): number {
  const h = zTarget - z;
  return h > 0 ? Math.sqrt(2 * g * h) : 0;
}
