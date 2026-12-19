import type { MotionLimits, MotionPolicy } from '../locomotion/planarMotion';
import type { MotionPosture } from '../fundamentals/contract';
import { PALLEGGIO, type PalleggioDefinition } from '../fundamentals/palleggio';

/** Postura che seleziona la politica di moto (vedi `locomotion.policies`), richiesta dallo storyboard. */
export type { MotionPosture };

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
  };
  /**
   * Fondamentale palleggio: storyboard di fasi, posture, posizionamento atleta/palla e meccanica del
   * colpo (`src/fundamentals/palleggio.ts`). Immutabile e condiviso; varianti con `derivePalleggio`.
   */
  palleggio: PalleggioDefinition;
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
        limits: { maxSpeed: 1.2, maxAcceleration: 3, maxDeceleration: 5, maxYawRate: 1.5, maxYawAcceleration: 8 },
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
  },
  palleggio: PALLEGGIO,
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
