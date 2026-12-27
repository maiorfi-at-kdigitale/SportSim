import type { MotionLimits, MotionPolicy } from '../locomotion/planarMotion';
import type { MotionPosture } from '../fundamentals/contract';
import { PALLEGGIO, type PalleggioDefinition } from '../fundamentals/palleggio';
import { BAGHER, type BagherDefinition } from '../fundamentals/bagher';
import { DEFAULT_TECHNIQUE, type TechniqueConfig } from '../sim/technique';

/** Postura che seleziona la politica di moto (vedi `locomotion.policies`), richiesta dallo storyboard. */
export type { MotionPosture };

/** Angoli del braccio sinistro (il destro è speculare) [rad]. */
export interface ArmAngles {
  abd: number;
  flex: number;
  rot: number;
  elbow: number;
  wristFlex: number;
  wristDev: number;
}

/** Parametri di un'andatura «a piedi» (attesa o camminata): passo con doppio appoggio, nessun volo. */
export interface GroundGaitParams {
  /** Frazione della falcata (2 passi) in cui ogni piede è in appoggio (> 0,5: doppio appoggio). */
  duty: number;
  /** Altezza massima della caviglia sopra la quota d'appoggio nell'oscillazione [m]. */
  swingHeight: number;
  /** Abbassamento del bacino (postura leggermente seduta) [m]. */
  crouch: number;
  /** Oscillazione verticale del bacino a ogni passo (ampiezza) [m]. */
  bob: number;
  /** Spostamento laterale del bacino verso il piede d'appoggio (trasferimento del peso, ampiezza) [m]. */
  sway: number;
  /** Inclinazione in avanti del busto (lombare) [rad]. */
  trunkLean: number;
}

/**
 * Andature dell'atleta. Selezione dalla velocità richiesta (dopo la politica): ≤ `walkRunThreshold`
 * camminata in postura reattiva in qualsiasi direzione, oltre corsa dopo il ri-orientamento.
 */
export interface GaitConfig {
  /** Soglia camminata/corsa [m/s] (4 km/h): a velocità richiesta ≤ soglia si cammina. */
  walkRunThreshold: number;
  /**
   * Distanza minima del bersaglio di un `goTo` SENZA velocità esplicita perché la velocità di frenata
   * richiesta valga come intenzione di corsa [m]: i piccoli riposizionamenti si fanno camminando.
   */
  minRunDistance: number;
  /** Isteresi dell'allineamento prima della corsa: entra sotto `alignEnter`, esce sopra `alignExit` [rad]. */
  alignEnter: number;
  alignExit: number;
  /** Velocità minima ammessa durante un ri-orientamento ampio, frazione della soglia [-]. */
  turnSpeedFloor: number;
  /** Costante della miscela tra andature (postura, cadenza, appoggio) [s]. */
  blendTime: number;
  /** Sotto questa velocità realizzata (e rotazione lenta) l'atleta è in attesa [m/s]. */
  readySpeed: number;
  /** Velocità di rotazione oltre cui un atleta lento è «in rotazione» [rad/s]. */
  turnRate: number;
  /** Semi-distanza laterale nominale dei piedi (caviglie) nel riferimento del bacino [m]. */
  stanceHalfWidth: number;
  /** Piedi davanti al bacino (bacino «indietro») [m]. */
  footForward: number;
  /** Limiti laterali della caviglia rispetto all'asse del bacino: interno (piedi non incrociati) ed esterno [m]. */
  innerFootY: number;
  outerFootY: number;
  /** Escursione massima della caviglia in appoggio rispetto all'anca: avanti, indietro [m]. */
  reachForward: number;
  reachBackward: number;
  /** Rotazione massima dell'anca usata per seguire lo yaw del bacino [rad] (giunto ±0,60). */
  maxHipRot: number;
  /** Attesa reattiva: passi piccoli alternati sul posto. */
  ready: GroundGaitParams & { cadence: number };
  /** Camminata: cadenza adattata all'escursione raggiungibile dell'appoggio. */
  walk: GroundGaitParams & {
    minCadence: number;
    maxCadence: number;
    /** Escursione massima dell'appoggio (spostamento del piede nel riferimento del bacino) [m]. */
    sweepForward: number;
    sweepBackward: number;
    sweepLateral: number;
    /** Rotazione massima del bacino durante un appoggio [rad]. */
    sweepYaw: number;
    /** Appoggio e abbassamento aggiuntivo nei passi laterali (spostamento laterale puro) [-, m]. */
    lateralDuty: number;
    lateralCrouch: number;
  };
  /** Corsa leggera in souplesse (con fase di volo). */
  run: {
    cadence: number;
    /** Aumento della cadenza per m/s oltre la soglia [passi/s per m/s]. */
    cadencePerSpeed: number;
    maxCadence: number;
    /** Frazione della falcata in appoggio per piede (< 0,5: fase di volo). */
    duty: number;
    swingHeight: number;
    crouch: number;
    trunkLean: number;
    /**
     * Gamba libera dal video di riferimento (vedi `RUN_SWING` in `stepping.ts`): picco di flessione del
     * ginocchio nel richiamo del tallone e picco di flessione d'anca nella spinta del ginocchio, alla
     * velocità `fullStrideSpeed` [rad, m/s]. Appena sopra la soglia l'ampiezza si riduce.
     */
    swingKneePeak: number;
    swingHipPeak: number;
    fullStrideSpeed: number;
    /** Flessione plantare della spinta di punta allo stacco [rad]. */
    toePush: number;
    /** Ginocchio d'appoggio all'atterraggio [rad]. */
    touchdownKnee: number;
  };
  /** Braccia della postura reattiva (davanti, leggermente flesse) e della corsa; oscillazione [rad]. */
  arms: {
    ready: ArmAngles;
    run: ArmAngles;
    walkSwing: number;
    runSwing: number;
    /** Corsa: il gomito si chiude quando il braccio va avanti e si apre quando va indietro [rad]. */
    runElbowSwing: number;
  };
}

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
    /** Posa di riposo delle braccia lungo i fianchi (angoli del braccio sinistro; il destro è speculare) [rad]. */
    restArm: { abd: number; flex: number; rot: number; elbow: number; wristFlex: number; wristDev: number };
    /** Ampiezza dell'oscillazione delle braccia a riposo, sincronizzata con la corsa [rad]. */
    restArmSwing: number;
  };
  ball: {
    radius: number;
    mass: number;
    /** Quota iniziale del centro del pallone (lasciato cadere da fermo) [m]. */
    initialHeight: number;
    /**
     * Tempo di caduta libera dalla comparsa di una nuova palla alla quota di presa [s]: fissa la quota
     * di comparsa (catchHeight + g·t²/2) in modo che le braccia abbiano tempo di salire in ricezione.
     */
    respawnFallTime: number;
    /** Permanenza della palla persa sul pavimento prima che ne compaia una nuova [s]. */
    groundDwell: number;
    /** Densità dell'aria per la resistenza aerodinamica dei palloni a terra [kg/m³]. */
    airDensity: number;
    /** Coefficiente di resistenza della sfera (pallone da pallavolo, regime subcritico) [-]. */
    dragCoefficient: number;
  };
  /**
   * Locomozione dell'atleta (modulo generico `src/locomotion`). Le politiche dipendono dalla postura:
   * `run` braccia a riposo, `receive` braccia in ricezione, `hold` pallone in mano o perso (arresto).
   */
  locomotion: {
    policies: Record<MotionPosture, MotionPolicy>;
    /** Limiti per la modalità manuale (comandi dall'interfaccia). */
    manual: MotionLimits;
    /** Raggio entro cui il bersaglio di inseguimento è considerato raggiunto [m]. */
    arriveRadius: number;
    /** Tolleranza riferimento-posa misurata oltre la quale il riferimento viene riavvicinato [m]. */
    positionLeash: number;
    /** Andature (attesa reattiva, camminata a 360°, corsa orientata): vedi `src/controller/stepping.ts`. */
    gait: GaitConfig;
  };
  /**
   * Fondamentale palleggio: storyboard di fasi, posture, posizionamento atleta/palla e meccanica del
   * colpo (`src/fundamentals/palleggio.ts`). Immutabile e condiviso; varianti con `derivePalleggio`.
   */
  palleggio: PalleggioDefinition;
  /** Fondamentale bagher (`src/fundamentals/bagher.ts`). Immutabile e condiviso; varianti con `deriveBagher`. */
  bagher: BagherDefinition;
  /** Scelta del fondamentale, una volta per ricezione (`src/sim/technique.ts`). */
  technique: TechniqueConfig;
  ik: {
    /**
     * Calcolo degli angoli delle braccia: 'analytic' = IK analitica dedicata (`kinematics.ts`, tarata
     * con il modello di presa); 'generic' = cinematica inversa generica del corpo (`src/ik/bodyIK.ts`,
     * volontà sui palmi). 'generic' è sperimentale: non raggiunge ancora la velocità di rilascio.
     */
    armSolver: 'generic' | 'analytic';
    /** In ricezione e rilancio lo sguardo segue il pallone tramite l'IK generica (solo collo). */
    gaze: boolean;
    /** Distanza minima mantenuta tra segmenti del corpo nelle pose richieste [m]. */
    clearance: number;
    /**
     * Postura preferita del braccio sinistro (il destro è speculare) per l'IK generica: sceglie il ramo
     * della soluzione (gomiti aperti, rotazione dell'omero negativa) ed è inseguita nello spazio nullo.
     */
    preferredArm: { abd: number; flex: number; rot: number; elbow: number; wristFlex: number; wristDev: number };
  };
  telemetry: {
    capacity: number;
    cycleCapacity: number;
  };
  /** Squadra (più uomini in cerchio che si passano il pallone). */
  team: {
    /**
     * Velocità orizzontale massima di un rilancio verso un altro uomo [m/s]: oltre, mani e presa non
     * reggono la spinta combinata (misurato: con ~5 m/s la presa supera il limite di forza).
     */
    maxPassSpeed: number;
    /**
     * Quota massima a cui può essere alzato un passaggio lungo per restare sotto `maxPassSpeed` [m]
     * (= target nominale + scostamento massimo: oltre, la frenata in ricezione supera i limiti tarati).
     */
    maxPassApex: number;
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
    restArm: { abd: 0.22, flex: 0.05, rot: 0, elbow: 0.45, wristFlex: 0, wristDev: 0 },
    restArmSwing: 0.15,
  },
  ball: {
    radius: 0.105,
    mass: 0.27,
    initialHeight: 3.6,
    respawnFallTime: 0.85,
    groundDwell: 0.3,
    airDensity: 1.2,
    dragCoefficient: 0.47,
  },
  locomotion: {
    policies: {
      run: {
        translate: true,
        rotate: true,
        limits: { maxSpeed: 2.5, maxAcceleration: 4, maxDeceleration: 5, maxYawRate: 2.5, maxYawAcceleration: 10 },
      },
      receive: {
        translate: true,
        rotate: true,
        // Braccia in ricezione: si cammina (≤ 4 km/h), niente corsa con le mani alte.
        limits: { maxSpeed: 4 / 3.6, maxAcceleration: 3, maxDeceleration: 5, maxYawRate: 1.5, maxYawAcceleration: 8 },
      },
      hold: {
        translate: false,
        rotate: false,
        limits: { maxSpeed: 0, maxAcceleration: 3, maxDeceleration: 6, maxYawRate: 1, maxYawAcceleration: 8 },
      },
    },
    manual: { maxSpeed: 2, maxAcceleration: 3, maxDeceleration: 4, maxYawRate: 2, maxYawAcceleration: 8 },
    arriveRadius: 0.01,
    positionLeash: 0.25,
    gait: {
      walkRunThreshold: 4 / 3.6,
      minRunDistance: 1.0,
      alignEnter: 0.25,
      alignExit: 0.6,
      turnSpeedFloor: 0.25,
      blendTime: 0.3,
      readySpeed: 0.06,
      turnRate: 0.5,
      stanceHalfWidth: 0.12,
      footForward: 0.02,
      innerFootY: 0.07,
      outerFootY: 0.42,
      reachForward: 0.34,
      reachBackward: 0.3,
      maxHipRot: 0.5,
      ready: { cadence: 2.2, duty: 0.62, swingHeight: 0.04, crouch: 0.07, bob: 0.005, sway: 0.012, trunkLean: 0.22 },
      walk: {
        minCadence: 2.2,
        maxCadence: 3.8,
        duty: 0.58,
        swingHeight: 0.075,
        crouch: 0.055,
        bob: 0.01,
        sway: 0.01,
        trunkLean: 0.18,
        sweepForward: 0.44,
        sweepBackward: 0.36,
        sweepLateral: 0.3,
        sweepYaw: 0.8,
        lateralDuty: 0.52,
        lateralCrouch: 0.025,
      },
      run: {
        cadence: 2.8,
        cadencePerSpeed: 0.2,
        maxCadence: 3.2,
        duty: 0.325,
        swingHeight: 0.1,
        crouch: 0.02,
        trunkLean: 0.2,
        swingKneePeak: 1.75,
        swingHipPeak: 0.62,
        fullStrideSpeed: 3.0,
        toePush: 0.35,
        touchdownKnee: 0.3,
      },
      arms: {
        ready: { abd: 0.2, flex: 0.4, rot: 0, elbow: 0.8, wristFlex: 0, wristDev: 0 },
        // Video di riferimento: gomito a ~90°, mano tra fianco e petto, gomito ben dietro il busto.
        run: { abd: 0.12, flex: -0.12, rot: 0, elbow: 1.55, wristFlex: 0, wristDev: 0 },
        walkSwing: 0.1,
        runSwing: 0.45,
        runElbowSwing: 0.18,
      },
    },
  },
  palleggio: PALLEGGIO,
  bagher: BAGHER,
  technique: DEFAULT_TECHNIQUE,
  ik: {
    armSolver: 'analytic',
    gaze: true,
    clearance: 0.01,
    preferredArm: { abd: -0.3, flex: 2.2, rot: -0.6, elbow: 1.2, wristFlex: 0, wristDev: 0.15 },
  },
  telemetry: {
    capacity: 36000,
    cycleCapacity: 512,
  },
  team: {
    maxPassSpeed: 3.6,
    maxPassApex: 6.4,
  },
};

/** Velocità verticale di rilascio per raggiungere zTarget partendo da z (previsione balistica). */
export function releaseSpeed(g: number, zTarget: number, z: number): number {
  const h = zTarget - z;
  return h > 0 ? Math.sqrt(2 * g * h) : 0;
}
