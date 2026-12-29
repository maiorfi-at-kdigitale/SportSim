import type { PalleggioPhase } from '../fundamentals/palleggio';
import type { BagherPhase } from '../fundamentals/bagher';
import type { SpikePhase } from '../fundamentals/spike';
import type { JumpShape } from './jump';
import type { PlanarVector } from '../locomotion/planarMotion';
import type { Vec3 } from '../physics/engine';

/** Riferimenti di un braccio (q* o q̇*): spalla (3), gomito, polso (2). */
export interface ArmPose {
  abd: number;
  flex: number;
  rot: number;
  elbow: number;
  wristFlex: number;
  wristDev: number;
}

/** Riferimenti verticali del contatto, fissati al primo contatto del ciclo. */
export interface ContactPlan {
  zLow: number;
  zRel: number;
  vRel: number;
  /** La spinta è iniziata: zRel/vRel sono stati ricalcolati dal punto più basso del riferimento. */
  pushStarted: boolean;
  /** Stato del riferimento verticale integrato dal controllore (non dal pallone misurato). */
  zr: number;
  vr: number;
  ar: number;
  aBrake: number;
  aPush: number;
  /**
   * Riferimento orizzontale: si muove a velocità costante (vxr, vyr) = ricentraggio verso il punto
   * ideale di ricezione corrente (dopo un volo completo) + deriva casuale del rilancio.
   */
  xr: number;
  yr: number;
  vxr: number;
  vyr: number;
  /**
   * Velocità orizzontale corrente del riferimento [m/s]: parte dalla velocità del pallone in arrivo e
   * converge su (vxr, vyr) con la costante `timing.horizontalBlend`, così le mani non invertono di colpo il moto.
   */
  vxc: number;
  vyc: number;
  /** Deriva orizzontale estratta per questo rilancio [m/s] (inclusa in vxr, vyr). */
  drift: PlanarVector;
  /** Deriva imposta dallo scenario «palla irraggiungibile». */
  forced: boolean;
}

/**
 * Stato dell'esecuzione del gesto di UN atleta (mai condiviso): memoria tra tick di piano di contatto,
 * sincronizzazione, pose di transizione e stime misurate. Il reset lo sostituisce con uno nuovo.
 */
export interface GestureState {
  /** Stima dell'accelerazione verticale del pallone (velocità e tick precedenti). */
  prevVz: number;
  prevTick: number;
  lastAcc: number;
  /** Bersagli dei palmi all'ultimo tick. */
  palmL: Vec3 | null;
  palmR: Vec3 | null;
  plan: ContactPlan | null;
  releasePalmZ: number | null;
  prevShoulder: [Vec3, Vec3] | null;
  shoulderVel: [Vec3, Vec3];
  /** Riferimento verticale dei palmi in anticipazione (discesa sincronizzata con il pallone). */
  antZ: number | null;
  antV: number;
  syncStarted: boolean;
  /** Velocità orizzontale dei palmi richiesta al tick precedente (prima dell'urto) [m/s]. */
  palmVxy: PlanarVector;
  /** `palmVxy` all'inizio del tick corrente (il calcolo preliminare del tick lo sovrascrive). */
  palmVxyPrev: PlanarVector;
  prevPhase: PalleggioPhase | BagherPhase | SpikePhase | null;
  /** Salto in corso diverso da quello del palleggio (schiacciata); null = palleggio. */
  jumpShape: JumpShape | null;
  /** Il «salto» in corso è la piegata a piedi a terra. */
  absorb: boolean;
  lastPose: [ArmPose, ArmPose] | null;
  fromPose: [ArmPose, ArmPose] | null;
  /** Schiacciata in corso: ingresso nel gesto, impatto previsto, velocità del tiro e punto di stacco. */
  spike: { start: number; contact: number; speed: number; plant: { x: number; y: number } | null } | null;
  /** Peso dell'inclinazione all'ingresso nella fase corrente (partenza del blend del tronco, ogni fase). */
  fromLean: number;
  retractPose: [ArmPose, ArmPose] | null;
  /** Peso dell'inclinazione all'ultimo tick (0 = eretto, 1 = ricezione). */
  lastLean: number;
  /** Inclinazione all'indietro del tronco comandata all'ingresso della fase e all'ultimo tick [rad]. */
  fromTrunk: number;
  lastTrunk: number;
  /** Inclinazione laterale del tronco (bagher) all'ingresso della fase e all'ultimo tick [rad]. */
  fromTilt: number;
  lastTilt: number;
  /** Adduzione orizzontale delle spalle (bagher; sinistra, destra) all'ingresso della fase e all'ultimo tick [rad]. */
  fromAdd: [number, number];
  lastAdd: [number, number];
  /** Limite della testa verso il basso (bagher), valido fino al ritorno delle braccia a riposo; null = nessuno. */
  headLimit: { drop: number; blend: number } | null;
  /**
   * Salto in corso: tempo simulato d'avvio del caricamento [s] (null = nessun salto avviato o salto
   * concluso con ritorno alla corsa). Il volo non si interrompe: si conclude sempre con l'atterraggio.
   */
  jumpStart: number | null;
  /** Chi guida le gambe: corsa (`gait`), salto/appoggio bipodale (`jump`) o piegata del bagher (`stance`). */
  legsMode: 'gait' | 'jump' | 'stance';
  /** Riferimenti delle gambe (e del bacino, chiave `lift`) all'ultimo tick, senza feedforward. */
  lastLegs: Record<string, number> | null;
  /** Transizione delle gambe in corso: riferimenti di partenza, inizio [s] e durata [s]. */
  legsFrom: { q: Record<string, number>; start: number; duration: number } | null;
  /** Quota dei palmi rispetto al corpo all'ingresso nella posa alta (mani sopra la fronte) [m]. */
  highFromRel: number | null;
  /**
   * Accompagnamento in corso (`follow`): quote dei palmi rispetto al corpo all'avvio (posa di rilascio)
   * e della posa di estensione sopra la testa [m], tempo d'avvio [s]. Prosegue tra fasi consecutive
   * con la stessa intenzione (rilascio → atterraggio).
   */
  follow: { fromRel: number; goalRel: number; start: number } | null;
}

const zero = (): Vec3 => ({ x: 0, y: 0, z: 0 });

/** Stato iniziale (deterministico) dell'esecuzione del gesto. */
export function createGestureState(): GestureState {
  return {
    prevVz: 0,
    prevTick: -1,
    lastAcc: 0,
    palmL: null,
    palmR: null,
    plan: null,
    releasePalmZ: null,
    prevShoulder: null,
    shoulderVel: [zero(), zero()],
    antZ: null,
    antV: 0,
    syncStarted: false,
    palmVxy: { x: 0, y: 0 },
    palmVxyPrev: { x: 0, y: 0 },
    prevPhase: null,
    lastPose: null,
    fromPose: null,
    spike: null,
    fromLean: 0,
    retractPose: null,
    lastLean: 0,
    fromTrunk: 0,
    lastTrunk: 0,
    fromTilt: 0,
    lastTilt: 0,
    fromAdd: [0, 0],
    lastAdd: [0, 0],
    headLimit: null,
    jumpStart: null,
    jumpShape: null,
    absorb: false,
    legsMode: 'gait',
    lastLegs: null,
    legsFrom: null,
    highFromRel: null,
    follow: null,
  };
}

/**
 * Palla persa: abbandona piano di presa, sincronizzazione e riferimenti del ciclo in corso, conservando
 * pose e stime del corpo (le braccia proseguono senza salti).
 */
export function abandonCycle(s: GestureState): void {
  s.plan = null;
  s.releasePalmZ = null;
  s.antZ = null;
  s.antV = 0;
  s.syncStarted = false;
  s.prevVz = 0;
  s.prevTick = -1;
  s.lastAcc = 0;
}
