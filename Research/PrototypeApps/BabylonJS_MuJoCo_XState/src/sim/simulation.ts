import type { MainModule } from '@mujoco/mujoco';
import { createActor, type Actor } from 'xstate';
import type { FeedforwardRatios } from '../controller/controller';
import { descendingRootTime, planIntercept, type InterceptPlan, type InterceptStatus } from '../controller/intercept';
import {
  bodyId,
  bodyPointToWorld,
  minTravelTime,
  wrapAngle,
  worldToLocal,
  type MotionIntent,
  type MotionLimits,
  type MotionOutput,
  type MotionPolicy,
  type PlanarPose,
  type PlanarVector,
} from '../locomotion/planarMotion';
import type { MujocoPlanarRoot } from '../locomotion/mujocoRoot';
import type { LocomotionMode as GaitMode } from '../controller/locomotionState';
import type { MotionPosture } from '../model/config';
import { isBagherPhase, bagherLeads, BAGHER, BAGHER_PREP_PHASES, type BagherDefinition } from '../fundamentals/bagher';
import { contactGeometry } from '../controller/platform';
import { balancedBagherProbability, chooseTechnique, isFeasible, setUpProbability, type Technique, type TechniqueChoice, type TechniqueMode } from './technique';
import { isSpikePhase, SPIKE, type SpikeDefinition } from '../fundamentals/spike';
import {
  defenceSpots,
  drawShot,
  frontReceivers,
  drawHandedness,
  isStandingSpike,
  type Handedness,
  offCentre,
  spikeBodyTarget,
  spikeContactDelay,
  spikeContactPoint,
  spikeImpact,
  relativeBearing,
  spikeLeads,
  spikeSpeed,
  swingDuration,
  type SpikePlan,
  type SpikeShot,
  varySpike,
} from '../controller/spike';
import { bagherMachineParams, palleggioContactHeight, palleggioInterceptParams, palleggioMachineParams, palleggioPosture } from '../fundamentals/adapters';
import { PALLEGGIO, type PalleggioDefinition } from '../fundamentals/palleggio';
import { DEFAULT_CONFIG, releaseSpeed, type SimulationConfig } from '../model/config';
import { athletePrefix, buildTeamXml } from '../model/team';
import { PhysicsEngine, type ContactObservation, type ContactSample, type SimulationSnapshot, type Vec3 } from '../physics/engine';
import {
  activePaths,
  ballPhase,
  isFreePhase,
  jugglePhase,
  locomotionPhase,
  recoveryPhase,
  createSimMachine,
  simMachine,
  topState,
  type BallPhase,
  type JugglePhase,
  type LocomotionPhase,
  type LossReason,
  type RecoveryPhase,
  type TopState,
} from '../machine/simMachine';
import type { BodyIK } from '../ik/bodyIK';
import type { BodyIKArmSolver, BodyIKGaze } from '../ik/bodyIntents';
import type { JuggleController } from '../controller/controller';
import type { BodyMotionController } from '../locomotion/planarMotion';
import { Telemetry, type BallEvent, type CycleInProgress, type CycleMetrics, type TransitionRecord } from '../telemetry/telemetry';
import { formationRadius, formationSlots, normalizePlayerCount, slotIdealPoint } from './formation';
import { mulberry32, pickDestination, selectInterceptor, type Rng } from './passing';
import { athleteFeedforward, Player, type LocomotionMode } from './player';

export type { LocomotionMode } from './player';

export const STABILIZATION_MODE =
  'Bacino assistito: traslazioni X/Y, quota Z e yaw attuati (root_x/y/z/yaw); beccheggio e rollio del bacino bloccati';

/** Identità dell'atleta (uomo 1) nel modulo di moto (un controllore per corpo, nessun singleton). */
export const ATHLETE_ID = bodyId('atleta');

/** Seme predefinito dell'estrazione dei destinatari dei passaggi (riproducibile, ri-inizializzato al reset). */
export const PASS_SEED = 20261219;
/** Seme delle estrazioni della schiacciata (alzata, bersaglio, colpo). */
export const SPIKE_SEED = 20261228;
/** Seme delle mani (destrorso o mancino), separato per non alterare le altre estrazioni. */
export const HAND_SEED = 75;
/** Dopo un impatto assistito il contatto con gli atleti resta sospeso per questi passi: la palla si stacca. */
const STRIKE_HOLD_TICKS = 60;
/** Sotto questo spostamento la rincorsa è un aggiustamento [m]; oltre questo scarto dallo sguardo non si corre [rad]. */
const ATTACK_ADJUST = 0.3;
const RUN_ANGLE = 0.6;
/** Modalità singola: posa di partenza della rincorsa. */
const SINGLE_ATTACK_HOME: PlanarPose = { x: -0.5, y: 0, yaw: 0 };
/** Un colpo di schiacciata effettivamente eseguito (contatto reale mano-pallone). */
export interface SpikeRecord {
  hitter: Handedness;
  tick: number;
  player: number;
  target: number | null;
  standing: boolean;
  /** Centro del pallone e della mano al contatto, e velocità della mano [m, m/s]. */
  ball: Vec3;
  hand: Vec3;
  handSpeed: number;
  /** Orientamento della testa/corpo (0° del tiro) [rad]. */
  yaw: number;
  /** Colpo estratto e uscita effettiva (angoli rispetto allo sguardo). */
  planned: SpikeShot;
  shot: SpikeShot;
  /** Errore dello sguardo rispetto al pallone all'impatto [rad]. */
  gazeError: number;
}
/**
 * Isteresi della scelta del ricevitore [m]: il ricevitore corrente resta tale finché un altro uomo non
 * è più vicino al punto di ricaduta di almeno questo margine.
 */
export const INTERCEPTOR_MARGIN = 0.5;
/** Scarto orizzontale assorbito dalla lunghezza del piano degli avambracci [m]. */
const PLATFORM_TOLERANCE = 0.06;
/** Il difensore unisce le mani quando è arrivato a questa distanza dal suo posto [m]. */
const DEFENCE_SETTLE = 0.35;
/** Di quanto il difensore può uscire dal cerchio della formazione per stare sulla traiettoria [m]. */
const DEFENCE_BACK = 2;
/** Entro questa distanza dal proprio posto un uomo può ricevere il pallone nuovo [m]. */
const AT_HOME = 0.4;
/** Tempo per tornare al posto quando non c'è un pallone in arrivo [s]. */
const RETURN_TIME = 2.5;
/** Inclinazione tipica di una schiacciata, per avvicinarsi prima che il colpo sia deciso [rad]. */
const NOMINAL_ELEVATION = (-35 * Math.PI) / 180;
/** Semilato del campo utile al bacino nella modalità singola (guide a ±5,5 m) [m]. */
const SINGLE_FIELD = 5.2;
/** Da soli si torna all'orientamento precedente una corsa solo se la rotazione è entro questo angolo [rad]. */
const HOME_YAW_RANGE = 0.6;
/** Distanza minima dagli altri uomini alla comparsa di un uomo aggiunto durante l'esecuzione [m]. */
const SPAWN_CLEARANCE = 1.2;

/**
 * Postura (politica di moto) richiesta dallo storyboard del fondamentale nella fase delle braccia/mani:
 * corsa libera a riposo/in discesa/a palla persa, ricezione in risalita/anticipazione, ferma in presa.
 */
export function postureFor(phase: JugglePhase, gesture: PalleggioDefinition = PALLEGGIO, bagher: BagherDefinition = BAGHER): MotionPosture {
  if (isBagherPhase(phase)) return bagher.phases[phase].body.locomotion;
  if (isSpikePhase(phase)) return SPIKE.phases[phase].body.locomotion;
  return palleggioPosture(gesture, phase);
}

export interface BodyStatus {
  x: number;
  y: number;
  /** Yaw misurato [rad]. */
  yaw: number;
  /** Velocità di riferimento [m/s] e di rotazione [rad/s]. */
  speed: number;
  yawRate: number;
  posture: MotionPosture;
  mode: LocomotionMode;
  /** Andatura realizzata dallo stato locomotorio (attesa, camminata, rotazione, corsa, frenata, salto). */
  gait: GaitMode;
  /** Velocità richiesta dopo la politica [m/s], corsa richiesta e corpo allineato alla direzione di viaggio. */
  requestedSpeed: number;
  runRequested: boolean;
  aligned: boolean;
}

/** Ruolo di un uomo nel tick corrente (per HUD, vista e diagnostica). */
export interface PlayerStatus {
  id: number;
  hand: Handedness;
  x: number;
  y: number;
  yaw: number;
  /** Posa bersaglio della formazione. */
  slot: PlanarPose;
  /** Distanza del bacino dalla posa di formazione [m]. */
  slotDistance: number;
  phase: JugglePhase | null;
  /** Stato della propria macchina a stati per regione (attori indipendenti). */
  arms: string | null;
  ball: string | null;
  intent: Player['intentKind'];
  intercept: InterceptStatus | null;
  selected: boolean;
  interceptor: boolean;
  destination: boolean;
  thrower: boolean;
  holder: boolean;
}

export interface SimulationStatus {
  state: TopState;
  phase: JugglePhase | null;
  ballPhase: BallPhase | null;
  locomotion: LocomotionPhase | null;
  /** Foglie attive della macchina a stati (percorsi completi). */
  activePaths: string[];
  /** In pausa: foglie conservate nella history profonda (riprese con «Riprendi»). */
  historyPaths: string[];
  /** Ultime transizioni registrate (più recenti in fondo). */
  recentTransitions: TransitionRecord[];
  /** Piedi al suolo secondo i contatti del solver. */
  feet: 'none' | 'sx' | 'dx' | 'both';
  /** Tempo balistico previsto fino alla quota di presa [s]. */
  timeToCatch: number;
  nominalTargetZ: number;
  tick: number;
  time: number;
  ballZ: number;
  targetZ: number;
  headReferenceZ: number;
  headZ: number;
  lastCycle: CycleMetrics | null;
  currentContactMs: number;
  gripActive: boolean;
  cycles: number;
  fault: string | null;
  error: string | null;
  /** Volontà di sguardo dell'IK generica: realizzabile, al limite del collo, o non richiesta. */
  gaze: 'ok' | 'limit' | 'off';
  /** Contatti tra segmenti del corpo nell'ultimo passo (gestiti dal solver, mai compenetrazioni libere). */
  selfContacts: number;
  /** Compenetrazione massima dei contatti morbidi tra segmenti nell'ultimo passo [m]. */
  selfPenetration: number;
  /** Corpo nel piano: posa misurata e moto di riferimento. */
  body: BodyStatus;
  /** Punto ideale di ricezione corrente (mondo). */
  idealPoint: PlanarVector;
  intercept: InterceptStatus | null;
  catchPoint: PlanarVector | null;
  bodyTarget: PlanarVector | null;
  /** Fase del recupero della palla persa (null se in gioco), identità e conteggi del ciclo di vita. */
  recovery: RecoveryPhase | null;
  ballGeneration: number;
  losses: number;
  respawns: number;
  /** Palloni persi ancora in moto libero nel mondo (deposito dei palloni a terra). */
  groundBalls: number;
  /** Deriva orizzontale dell'ultimo rilancio [m/s]. */
  lastDrift: PlanarVector | null;
  /** Rilanci ancora da eseguire con deriva imposta (scenario «palla irraggiungibile»). */
  forcedThrowsPending: number;
  // --- Squadra ---------------------------------------------------------------------------------
  /** Numero di uomini e raggio della formazione [m]. */
  playerCount: number;
  formationRadius: number;
  /** Uomo selezionato (i campi per uomo qui sopra descrivono lui). */
  selectedPlayer: number;
  /** Ricevitore della palla in volo (il più vicino al punto di ricaduta), destinatario e lanciatore dell'ultimo rilancio, uomo con la palla in mano. */
  interceptor: number | null;
  destination: number | null;
  thrower: number | null;
  holder: number | null;
  /** Punto di ricaduta stimato della palla in volo (quota di presa). */
  landingPoint: PlanarVector | null;
  /** Rilanci eseguiti, di cui verso un altro uomo, e ricezioni da parte del destinatario estratto. */
  passes: number;
  passesToOthers: number;
  receivedByDestination: number;
  /** Modalità di scelta del fondamentale, scelta della ricezione in corso e ricezioni eseguite per gesto. */
  techniqueMode: TechniqueMode;
  technique: (TechniqueChoice & { player: number }) | null;
  techniqueCounts: Record<Technique, number>;
  lastSpike: SpikeRecord | null;
  /** Mano dell'uomo selezionato. */
  hand: Handedness;
  players: PlayerStatus[];
}

const isBallBody = (name: string) => name === 'pallone' || name.startsWith('pallone_a_terra_');

/** Il contatto è tra due segmenti di corpi (non pavimento, non pallone attivo né palloni a terra). */
export function isSelfContact(c: ContactSample): boolean {
  return c.bodyA !== 'world' && c.bodyB !== 'world' && !isBallBody(c.bodyA) && !isBallBody(c.bodyB);
}

/** Fasi da cui si può partire per la rincorsa. */
const ATTACK_ENTRY: readonly (JugglePhase | null)[] = ['lowering', 'rest', 'raising', 'land'];

const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());
const HANDLING: readonly (JugglePhase | null)[] = ['contact', 'push', 'release', 'impact', 'hit'];

export interface SimulationOptions {
  /** Numero iniziale di uomini (normalizzato, default 1 = modalità singola). */
  players?: number;
  totalPlayers?: number;
  /** Seme con cui si estrae la mano di ogni uomo creato. */
  handSeed?: number;
  /** Mani imposte per identità (test e dimostrazioni). */
  hands?: readonly Handedness[];
  /** Generatore dei destinatari (test). Se assente: mulberry32(`passSeed`), ri-inizializzato al reset. */
  random?: Rng;
  passSeed?: number;
}

/** Distanza dal palmo entro cui il contatto dell'avambraccio è ancora un colpo [m]. */
const WRIST_REACH = 0.22;

/**
 * Nucleo della simulazione, indipendente dal renderer: usato dall'app e dai test/validazioni in Node
 * con lo stesso solver WASM. Un tick = un passo fisso del solver.
 *
 * Coordina una SQUADRA di N uomini (N = 1: modalità singola, identica al prototipo originale) che si
 * passano UN solo pallone fisico. Ogni uomo (`Player`) ha attore XState, controllore, IK e moto
 * propri; il coordinatore possiede l'unico solver, il ciclo di vita del pallone, la telemetria e le
 * regole di squadra:
 * - a ogni rilancio (primo contatto del ciclo) estrae il destinatario fra tutti, lanciatore incluso, e
 *   il controllore del lanciatore dirige il rilancio verso il suo punto di ricezione in formazione;
 * - con la palla in volo solo il ricevitore (il più vicino al punto di ricaduta stimato) la insegue,
 *   alza le braccia e può prenderla; gli altri mantengono o recuperano la formazione;
 * - la presa è esclusiva: un solo vincolo di presa attivo alla volta, solo per chi gestisce la palla.
 */
export class Simulation {
  protected engineRef!: PhysicsEngine;
  readonly telemetry: Telemetry;
  readonly headReferenceZ: number;
  readonly headReference: Vec3;
  readonly nominalTargetZ: number;
  /** Offset ideale di ricezione nel riferimento del corpo (bacino → verticale davanti alla fronte), uguale per tutti. */
  readonly idealOffset: PlanarVector;
  readonly lastContacts: ContactSample[] = [];
  /** Uomini in ordine d'identità (1…N). */
  protected team: Player[] = [];
  protected selected = 0;
  protected timeToCatch = Infinity;
  protected cycle: CycleInProgress | null = null;
  protected lastCycle: CycleMetrics | null = null;
  /** Tick in cui la presa o forze esterne risultano attive fuori da contact/push (deve restare 0). */
  flightAssistViolations = 0;
  /** Rilasci forzati per superamento del limite di forza di presa. */
  gripForceLimitHits = 0;
  /** Tick con presa o forza esterna sul pallone mentre la palla è persa (deve restare 0). */
  lostBallForceViolations = 0;
  /** Squadra: tick con più di un uomo in gestione della palla o richieste di presa rifiutate (devono restare 0). */
  exclusivityViolations = 0;
  gripRefusals = 0;
  protected suspendedTicks = 0;
  /** Tick residui di sospensione del contatto dopo un impatto assistito. */
  protected strikeHold = 0;
  /** Generazione (identità) della palla attiva: cresce a ogni nuova palla. */
  protected generation = 1;
  protected lostGeneration = 0;
  protected lastDrift: PlanarVector | null = null;
  /** Generazione per cui è già stato registrato l'arrivo a terra (un evento per palla persa). */
  protected regionsGroundedLogged = 0;
  protected rng: Rng;
  protected readonly fixedRng: boolean;
  protected readonly passSeed: number;
  protected interceptorId: number | null = null;
  protected destinationId: number | null = null;
  protected throwerId: number | null = null;
  protected landing: PlanarVector | null = null;
  passes = 0;
  passesToOthers = 0;
  receivedByDestination = 0;
  /** Ricezioni per coppia «lanciatore→ricevitore» (diagnostica dei passaggi fra uomini diversi). */
  readonly receptions: { thrower: number; destination: number | null; receiver: number; tick: number }[] = [];
  /** Scelta del fondamentale: modalità, generatore riproducibile e decisione della ricezione in corso. */
  techniqueMode: TechniqueMode;
  protected techniqueRng: Rng;
  protected setRng: Rng;
  protected flightSetDraw: number | null = null;
  /** Numero casuale del volo corrente (null = non ancora estratto): uno solo per ricezione. */
  protected flightDraw: number | null = null;
  protected choice: (TechniqueChoice & { player: number }) | null = null;
  /** Destinatario del rilancio in bagher, estratto alla scelta: il piano si orienta prima dell'impatto. */
  protected pendingDestination: number | null = null;
  /** Il pallone sale da un bagher ed è ancora sotto la quota minima del palleggio. */
  protected lowRise = false;
  protected readonly lowRiseEnd: number;
  readonly techniqueCounts: Record<Technique, number> = { palleggio: 0, bagher: 0, schiacciata: 0 };
  protected spikeRng: Rng = mulberry32(SPIKE_SEED);
  /** Estrazioni della variabilità del gesto, separate da quelle di alzata e colpo. */
  protected styleRng: Rng = mulberry32(SPIKE_SEED + 1);
  protected handRng: Rng = mulberry32(HAND_SEED);
  protected hands: readonly Handedness[] = [];
  /** Alzata in volo (o in esecuzione) destinata alla schiacciata di `spiker`. */
  protected setUp: { spiker: number; def: SpikeDefinition } | null = null;
  /** Alzata già decisa da chi sta per giocare in bagher: vale dal suo contatto. */
  protected nextSetUp: { spiker: number; def: SpikeDefinition } | null = null;
  /** Schiacciata in preparazione. */
  protected attack: { spiker: number; plan: SpikePlan } | null = null;
  /**
   * Difesa della schiacciata: i due uomini di fronte si avvicinano ai posti `spots`; `player` è il ricevitore
   * designato, `struck` dopo il colpo.
   */
  protected defence: { player: number; struck: boolean; spots: Map<number, PlanarPose> } | null = null;
  /** Avvicinamento dei due di fronte, dall'alzata fino a quando il colpo è deciso. */
  protected screen: { spiker: number; spots: Map<number, PlanarPose> } | null = null;
  protected throwerBeforeDig: number | null = null;
  readonly spikes: SpikeRecord[] = [];
  /** Impatti assistiti (colpi di schiacciata e difese) dall'ultimo reset. */
  assistedImpacts = 0;
  /** Numero di ricostruzioni del modello per cambio del numero di uomini. */
  rebuilds = 0;

  constructor(
    protected readonly mj: MainModule,
    /** Modello MJCF del singolo atleta (`athlete.xml`): quello di squadra è generato da qui. */
    protected readonly baseXml: string,
    readonly config: SimulationConfig = DEFAULT_CONFIG,
    actor?: Actor<typeof simMachine>,
    options: SimulationOptions = {},
  ) {
    // `totalPlayers`: numero esatto già validato dal chiamante (partita: due squadre).
    const n = options.totalPlayers ?? normalizePlayerCount(options.players ?? 1);
    this.handRng = mulberry32(options.handSeed ?? HAND_SEED);
    this.hands = options.hands ?? [];
    this.passSeed = options.passSeed ?? PASS_SEED;
    this.fixedRng = options.random !== undefined;
    this.rng = options.random ?? mulberry32(this.passSeed);
    this.techniqueMode = config.technique.mode;
    this.lowRiseEnd = palleggioMachineParams(config.palleggio, config.dt, config.gravity).missHeight + 0.05;
    this.techniqueRng = mulberry32(config.technique.seed);
    this.setRng = mulberry32(config.technique.seed + 1);
    const ids = Array.from({ length: n }, (_, i) => i + 1);
    const engine = new PhysicsEngine(mj, buildTeamXml(baseXml, ids), ids.map(athletePrefix));
    if (Math.abs(engine.timestep - config.dt) > 1e-12) {
      throw new Error(`Passo del modello ${engine.timestep} diverso da config.dt ${config.dt}`);
    }
    this.engineRef = engine;
    // Riferimenti geometrici dall'uomo 1 nella posa del modello (tutti gli uomini sono identici).
    this.headReference = engine.headTop(0);
    this.headReferenceZ = this.headReference.z;
    const pose0 = rootPose(engine, '');
    this.idealOffset = worldToLocal({ x: this.headReference.x - pose0.x, y: this.headReference.y - pose0.y }, pose0.yaw);
    this.idealOffset.x += config.palleggio.params.reception.contactForward;
    this.telemetry = new Telemetry(config.telemetry.capacity, config.telemetry.cycleCapacity);
    this.team = ids.map((id) => this.createPlayer(engine, id, id === 1 ? actor : undefined, pose0, n));
    this.team.forEach((p, i) => p.bind(engine, i));
    this.nominalTargetZ = this.team[0].controller.nominalTarget;
    this.resetPhysics();
    for (const p of this.team) p.send({ type: 'LOADED' });
  }

  protected createPlayer(
    engine: PhysicsEngine,
    id: number,
    actor: Actor<typeof simMachine> | undefined,
    pose: PlanarPose,
    n: number,
  ): Player {
    // Rapporti kv/kp dal modello che contiene l'uomo (al cambio di N è il NUOVO modello).
    const ff: FeedforwardRatios = athleteFeedforward(engine, athletePrefix(id));
    return new Player(
      id,
      actor ?? createSimActor(this.config),
      this.config,
      ff,
      this.headReference,
      this.idealOffset,
      pose,
      this.telemetry,
      n > 1 || id > 1,
      this.hands[id - 1] ?? drawHandedness(this.handRng),
    );
  }

  // --- Accesso compatibile con la modalità singola (uomo selezionato, default l'uomo 1) ----------

  /** Solver corrente (cambia quando cambia il numero di uomini). */
  get engine(): PhysicsEngine {
    return this.engineRef;
  }

  get players(): readonly Player[] {
    return this.team;
  }

  get playerCount(): number {
    return this.team.length;
  }

  protected get sel(): Player {
    return this.team[this.selected] ?? this.team[0];
  }

  /** Attore dell'uomo 1: stato dell'applicazione (tutti gli attori ricevono gli stessi comandi). */
  get actor(): Actor<typeof simMachine> {
    return this.team[0].actor;
  }

  get controller(): JuggleController {
    return this.sel.controller;
  }

  get root(): MujocoPlanarRoot {
    return this.sel.root;
  }

  get motion(): BodyMotionController {
    return this.sel.motion;
  }

  get ik(): BodyIK {
    return this.sel.ik;
  }

  get armSolver(): BodyIKArmSolver | null {
    return this.sel.armSolver;
  }

  get gaze(): BodyIKGaze | null {
    return this.sel.gaze;
  }

  /** Uomo selezionato (identità) per HUD, telecamera e comandi manuali. */
  get selectedPlayer(): number {
    return this.sel.id;
  }

  selectPlayer(id: number): void {
    const i = this.team.findIndex((p) => p.id === id);
    if (i >= 0) this.selected = i;
  }

  /** Quota target del rilancio corrente (del lanciatore; cambia al primo contatto di ogni ciclo). */
  get targetZ(): number {
    return (this.byId(this.throwerId) ?? this.team[0]).controller.zTarget;
  }

  /** Asse di palleggio dell'uomo selezionato: verticale del suo punto ideale di ricezione corrente. */
  get axis(): { x: number; y: number } {
    return this.sel.controller.axis;
  }

  get locomotionMode(): LocomotionMode {
    return this.sel.mode;
  }

  /** Modalità di locomozione dell'uomo selezionato: `auto` (ruolo di squadra) o `manual` (comandi dall'interfaccia). */
  setLocomotionMode(mode: LocomotionMode): void {
    const p = this.sel;
    p.mode = mode;
    if (mode === 'manual') p.manualIntent = { kind: 'stop', heading: { mode: 'hold' } };
  }

  /** Intenzione di moto manuale per l'uomo selezionato. */
  setManualIntent(intent: MotionIntent): void {
    this.sel.manualIntent = intent;
  }

  /**
   * Scenario verificabile: i prossimi `n` rilanci ricevono una deriva che rende la palla irraggiungibile.
   * Nella squadra vale per il prossimo lanciatore (chi ha la palla in mano, altrimenti il ricevitore).
   */
  forceUnreachable(n = 1): void {
    const h = this.handlerIndex();
    const who = h >= 0 ? this.team[h] : (this.byId(this.interceptorId) ?? this.team[0]);
    who.controller.forceUnreachable(n);
  }

  /** Ultimo piano d'inseguimento dell'uomo selezionato (null fuori dal volo libero o se non è il ricevitore). */
  get intercept(): InterceptPlan | null {
    return this.sel.interceptPlan;
  }

  get ballGeneration(): number {
    return this.generation;
  }

  get state(): TopState {
    return topState(this.actor.getSnapshot().value);
  }

  get phase(): JugglePhase | null {
    return jugglePhase(this.sel.actor.getSnapshot().value);
  }

  get interceptor(): number | null {
    return this.interceptorId;
  }

  get destination(): number | null {
    return this.destinationId;
  }

  get thrower(): number | null {
    return this.throwerId;
  }

  /** Pose bersaglio della formazione corrente (una per uomo, in ordine d'identità). */
  get formation(): PlanarPose[] {
    return formationSlots(this.team.length);
  }

  /** Quota nominale del centro del pallone all'impatto in bagher (piano orizzontale) [m]. */
  protected get bagherHeight(): number {
    return bagherContactHeight(this.config);
  }

  protected byId(id: number | null): Player | undefined {
    return id === null ? undefined : this.team.find((p) => p.id === id);
  }

  /** Verifica che il target più alto estraibile sia raggiungibile con la massima velocità di rilascio ammessa. */
  targetReachable(): boolean {
    const stroke = this.config.palleggio.params.stroke;
    const v = releaseSpeed(this.config.gravity, this.team[0].controller.sampler.max, stroke.releaseHeight);
    return v > 0 && v <= stroke.maxReleaseSpeed;
  }

  protected sendAll(e: Parameters<Player['send']>[0]): void {
    for (const p of this.team) p.send(e);
  }

  start(): void {
    if (this.state === 'ready' && !this.targetReachable()) {
      this.sendAll({ type: 'FAULT', reason: 'targetUnreachable' });
      return;
    }
    this.sendAll({ type: 'START' });
  }

  pause(): void {
    this.sendAll({ type: 'PAUSE' });
  }

  /** Reset esplicito: riporta solver, controllori, macchine e telemetria allo stato iniziale (stesso N). */
  reset(): void {
    this.sendAll({ type: 'RESET' });
    this.resetPhysics();
  }

  /** Giunti del root e braccia a riposo per collocare gli uomini nelle pose `poses` (modello di squadra). */
  protected placementJoints(players: readonly Player[], poses: readonly PlanarPose[]): Record<string, number> {
    const out: Record<string, number> = {};
    players.forEach((p, i) => {
      const pr = p.prefix;
      out[`${pr}root_x`] = poses[i].x;
      out[`${pr}root_y`] = poses[i].y;
      out[`${pr}root_yaw`] = poses[i].yaw;
      for (const [k, v] of Object.entries(restArmJoints(this.config))) out[pr + k] = v;
    });
    return out;
  }

  protected resetPhysics(): void {
    const e = this.engineRef;
    const n = this.team.length;
    this.rng = this.fixedRng ? this.rng : mulberry32(this.passSeed);
    this.techniqueRng = mulberry32(this.config.technique.seed);
    this.setRng = mulberry32(this.config.technique.seed + 1);
    this.flightSetDraw = null;
    this.techniqueCounts.palleggio = 0;
    this.techniqueCounts.bagher = 0;
    this.techniqueCounts.schiacciata = 0;
    this.spikeRng = mulberry32(SPIKE_SEED);
    this.styleRng = mulberry32(SPIKE_SEED + 1);
    this.spikes.length = 0;
    this.assistedImpacts = 0;
    this.lowRise = false;
    this.clearAttack();
    this.clearChoice();
    this.interceptorId = null;
    this.throwerId = null;
    this.landing = null;
    if (n === 1) {
      // Modalità singola: il pallone parte fermo sopra il punto ideale di ricezione della posa iniziale.
      this.destinationId = null;
      e.reset(this.config.ball.initialHeight, this.idealOffset.x, this.idealOffset.y);
      // Braccia nella posa di riposo: nella posa zero del modello le mani compenetrerebbero le cosce.
      e.setInitialPose(restArmJoints(this.config));
    } else {
      // Squadra: tutti in formazione; il primo pallone cade sopra il punto di ricezione di un uomo estratto.
      const slots = formationSlots(n);
      const dest = pickDestination(this.team.map((p) => p.id), this.rng);
      const k = this.team.findIndex((p) => p.id === dest);
      const at = slotIdealPoint(slots[k], this.idealOffset);
      this.destinationId = dest;
      e.reset(this.config.ball.initialHeight, at.x, at.y, this.placementJoints(this.team, slots));
    }
    for (const p of this.team) p.resetState();
    this.telemetry.clear();
    this.timeToCatch = Infinity;
    this.cycle = null;
    this.lastCycle = null;
    this.regionsGroundedLogged = 0;
    this.flightAssistViolations = 0;
    this.gripForceLimitHits = 0;
    this.lostBallForceViolations = 0;
    this.exclusivityViolations = 0;
    this.gripRefusals = 0;
    this.suspendedTicks = 0;
    this.strikeHold = 0;
    for (const k of Object.keys(this.lossCounts) as LossReason[]) this.lossCounts[k] = 0;
    this.generation = 1;
    this.lostGeneration = 0;
    this.lastDrift = null;
    this.passes = 0;
    this.passesToOthers = 0;
    this.receivedByDestination = 0;
    this.receptions.length = 0;
  }

  /**
   * Cambia il numero di uomini (valore qualsiasi dall'interfaccia, normalizzato in [1, MAX_PLAYERS]).
   * Le identità restano stabili: si aggiungono o tolgono gli uomini con identità più alta. Il modello del
   * solver è ricompilato con il nuovo numero di atleti; la formazione (cerchio di circonferenza ≈ 5 m × N)
   * è ricalcolata per tutti.
   * - Prima dell'avvio (o dopo un arresto) tutti sono collocati direttamente in formazione.
   * - Durante l'esecuzione o in pausa lo stato fisico di chi resta, del pallone e del deposito è
   *   trasferito nel nuovo modello; chi resta raggiunge il nuovo posto camminando; i nuovi uomini
   *   compaiono fuori dal cerchio, lontani dagli altri, e lo raggiungono a loro volta. Se chi aveva la
   *   palla in mano viene tolto la presa si scioglie e la palla cade libera (gli altri la inseguono come
   *   sempre); se viene tolto il destinatario o il ricevitore i ruoli vengono ricalcolati al tick seguente.
   * Restituisce il numero effettivo di uomini.
   */
  setPlayerCount(value: unknown): number {
    const n = normalizePlayerCount(value, this.team.length);
    if (n === this.team.length) return n;
    const old = this.engineRef;
    const state = this.state;
    const live = state === 'running' || state === 'paused';
    const ids = Array.from({ length: n }, (_, i) => i + 1);
    const engine = new PhysicsEngine(this.mj, buildTeamXml(this.baseXml, ids), ids.map(athletePrefix));
    const slots = formationSlots(n);
    const survivors = this.team.filter((p) => p.id <= n);
    const removed = this.team.filter((p) => p.id > n);
    const selectedId = this.sel.id;
    // Pose di comparsa dei nuovi uomini: fuori dal cerchio, lontani da chi c'è già.
    const occupied = survivors.map((p) => rootPose(old, p.prefix));
    const added: Player[] = [];
    const spawn: PlanarPose[] = [];
    for (let id = this.team.length + 1; id <= n; id++) {
      const slot = slots[id - 1];
      const pose = live ? spawnPose(slot, occupied) : slot;
      occupied.push(pose);
      spawn.push(pose);
      added.push(this.createPlayer(engine, id, undefined, pose, n));
    }
    if (live) {
      engine.reset(undefined, undefined, undefined, this.placementJoints(added, spawn));
      engine.adoptState(old);
    }
    for (const p of removed) p.dispose();
    this.team = [...survivors, ...added];
    for (const p of this.team) p.logPlayer = n > 1 || p.id > 1;
    this.engineRef = engine;
    this.team.forEach((p, i) => p.bind(engine, i));
    old.dispose();
    this.rebuilds++;
    this.selected = Math.max(0, this.team.findIndex((p) => p.id === selectedId));
    for (const p of added) {
      p.send({ type: 'LOADED' });
      // Gli uomini nuovi entrano nello stato della squadra (in pausa riprenderanno con gli altri).
      if (live) p.send({ type: 'START' });
      if (state === 'paused') p.send({ type: 'PAUSE' });
      p.resetState();
    }
    if (!live) {
      // Nessuna partita in corso: tutti direttamente in formazione, come dopo un reset.
      const top = state;
      this.resetPhysics();
      if (top === 'halted' || top === 'error') for (const p of added) p.send({ type: 'FAULT', reason: 'targetUnreachable' });
    } else {
      if (removed.some((p) => p.id === this.interceptorId)) this.interceptorId = null;
      if (removed.some((p) => p.id === this.destinationId)) this.destinationId = null;
      this.clearAttack();
      // Ricezione in preparazione: con un'altra formazione destinatario e bersaglio vanno estratti di nuovo.
      if (this.choice && !HANDLING.includes(this.byId(this.choice.player)?.phase ?? null)) this.releaseChoice();
      if (removed.some((p) => p.id === this.throwerId)) this.throwerId = null;
      // Chi resta mantiene il proprio piano di rilancio solo se il destinatario esiste ancora.
      for (const p of this.team) if (p.controller.throwTarget && this.destinationId === null) p.controller.throwTarget = null;
      if (this.cycle && this.cycle.thrower !== undefined && this.cycle.thrower > n) this.cycle.thrower = undefined;
    }
    this.telemetry.ballEvents.push({
      tick: engine.tick,
      time: engine.time,
      generation: this.generation,
      event: 'formation',
      players: n,
      position: engine.ballPosition(),
    });
    return n;
  }

  protected recordBallEvent(event: BallEvent['event'], reason?: string, extra: Partial<BallEvent> = {}): void {
    this.telemetry.ballEvents.push({
      tick: this.engineRef.tick,
      time: this.engineRef.time,
      generation: this.generation,
      event,
      reason,
      position: this.engineRef.ballPosition(),
      ...extra,
    });
  }

  /** Palla persa (una volta per generazione): presa e forze disattivate, ciclo in corso abbandonato. */
  protected onBallLost(reason: LossReason): void {
    const e = this.engineRef;
    e.setGrip(false);
    e.setBallExternalForce({ x: 0, y: 0, z: 0 });
    // Da qui il pallone è libero: rimbalzi e urti con i parametri di un pallone da pallavolo.
    e.setBallLoose(true);
    this.lowRise = false;
    this.clearAttack();
    this.clearChoice();
    const c = this.cycle;
    if (c) {
      if (c.inFlight) this.closeCycle(e.tick, true);
      this.cycle = null;
    }
    this.lossCounts[reason]++;
    this.recordBallEvent('lost', reason);
  }

  /** Palla persa per un uomo: il suo controllore abbandona piano di presa e riferimenti del ciclo. */
  protected onPlayerLost(p: Player): void {
    p.controller.abandonBall();
    if (p.armSolver) p.armSolver.gripLoad = { x: 0, y: 0, z: 0 };
    p.graspDisturbance = { x: 0, y: 0, z: 0 };
  }

  /** Palle perse per motivo dall'ultimo reset. */
  readonly lossCounts: Record<LossReason, number> = { missed: 0, floor: 0, contactTimeout: 0 };

  /**
   * Confine di respawn: la palla persa resta nel mondo e continua il suo moto (stato fisico passato a
   * un corpo del deposito dei palloni a terra); il corpo `pallone` diventa la nuova palla, nuova
   * generazione, ferma sopra un punto di ricezione, a una quota da cui la caduta fino alla quota di presa
   * dura `respawnFallTime`. Modalità singola: sopra il punto ideale corrente dell'atleta; squadra: sopra
   * il punto di ricezione in formazione di un destinatario estratto. Atleti, tempo globale e storico non cambiano.
   */
  protected respawnBall(): void {
    // Caduta di `respawnFallTime` fino alla quota di contatto (in salto: più alta della presa da fermi).
    const t = this.config.ball.respawnFallTime;
    const z = palleggioContactHeight(this.config.palleggio, this.config.gravity) + 0.5 * this.config.gravity * t * t;
    const retiredAs = this.engineRef.retireBall(this.generation);
    this.recordBallEvent('retired', retiredAs ?? undefined);
    let at: PlanarVector;
    if (this.team.length === 1) {
      at = this.team[0].controller.axis;
    } else {
      // Il pallone nuovo cade presto: va a chi è al proprio posto, non a chi sta ancora rientrando.
      const slots = formationSlots(this.team.length);
      const home = this.team.filter((p, i) => {
        const at = p.root.measuredPose();
        return Math.hypot(at.x - slots[i].x, at.y - slots[i].y) <= AT_HOME;
      });
      const dest = pickDestination((home.length ? home : this.team).map((p) => p.id), this.rng);
      this.destinationId = dest;
      at = slotIdealPoint(formationSlots(this.team.length)[this.team.findIndex((p) => p.id === dest)], this.idealOffset);
    }
    this.engineRef.respawnBall({ x: at.x, y: at.y, z });
    for (const p of this.team) p.controller.abandonBall();
    this.cycle = null;
    this.suspendedTicks = 0;
    this.clearAttack();
    this.clearChoice();
    this.generation++;
    this.interceptorId = null;
    this.throwerId = null;
    this.recordBallEvent('respawned');
    this.sendAll({ type: 'BALL_RESPAWNED', generation: this.generation });
  }

  /** Indice dell'uomo che gestisce la palla (fasi contact/push/release), -1 se nessuno. */
  protected handlerIndex(): number {
    const e = this.engineRef;
    const holder = e.gripHolder;
    if (holder >= 0) return holder;
    let found = -1;
    for (let i = 0; i < this.team.length; i++) {
      if (HANDLING.includes(this.team[i].phase)) {
        if (found >= 0) return found; // più di un uomo in gestione: vince il primo (violazione contata nel tick)
        found = i;
      }
    }
    return found;
  }

  /** Punto ideale di ricezione corrente di un uomo, dalla posa misurata (davanti al corpo se riceve in bagher). */
  idealPointOf(p: Player): PlanarVector {
    const plan = p.technique === 'bagher' ? p.controller.bagherPlan : null;
    return bodyPointToWorld(p.root.measuredPose(), plan?.offset ?? this.idealOffset);
  }

  /** Annulla la scelta in corso senza perdere il numero casuale del volo (es. cambio di ricevitore). */
  protected releaseChoice(): void {
    const pl = this.byId(this.choice?.player ?? null);
    if (pl) {
      pl.technique = 'palleggio';
      pl.controller.cancelBagher();
    }
    this.choice = null;
    this.pendingDestination = null;
  }

  /** Fine della ricezione (contatto, palla persa o nuova): il prossimo volo avrà una nuova estrazione. */
  protected clearChoice(): void {
    for (const p of this.team) p.technique = 'palleggio';
    this.choice = null;
    this.pendingDestination = null;
    this.flightDraw = null;
    this.flightSetDraw = null;
  }

  /** Annulla alzata, attacco e difesa in corso. */
  protected clearAttack(): void {
    const attacker = this.byId(this.attack?.spiker ?? null);
    if (attacker) {
      attacker.controller.spikePlan = null;
      attacker.technique = 'palleggio';
      if (this.choice?.player === attacker.id) this.choice = null;
    }
    this.releaseDefence();
    this.setUp = null;
    this.nextSetUp = null;
    this.attack = null;
  }

  /** Fine del tentativo di difesa (riuscito o no): chi si era avvicinato torna al proprio posto. */
  protected releaseDefence(): void {
    for (const id of (this.defence?.spots ?? this.screen?.spots)?.keys() ?? []) {
      const pl = this.byId(id);
      if (!pl) continue;
      pl.returning = true;
      if (HANDLING.includes(pl.phase)) continue;
      pl.controller.cancelBagher();
      pl.technique = 'palleggio';
    }
    this.defence = null;
    this.screen = null;
  }

  /**
   * L'alzata è partita: i due uomini di fronte a chi schiaccerà si avvicinano, ai due lati del suo sguardo,
   * senza aspettare il colpo.
   */
  protected approachSpiker(spiker: Player): void {
    const cfg = this.config;
    const home = this.attackHome(spiker);
    const others = this.team.filter((q) => q !== spiker).map((q) => ({ id: q.id, ...this.attackHome(q) }));
    const receivers = frontReceivers(home, home.yaw, others, SPIKE, this.spikeRng);
    if (!receivers.length) return;
    const contact = spikeContactPoint(this.setUp!.def, cfg.athlete.touchdownKnee, cfg.gravity, spiker.hand);
    const at = bodyPointToWorld(home, { x: contact.offset.x + this.attackAhead(), y: contact.offset.y });
    const side = Math.sign(relativeBearing(home, home.yaw, receivers[0])) || 1;
    const nominal = { azimuth: (side * SPIKE.params.defence.coverAngle) / 2, elevation: NOMINAL_ELEVATION, speed: spikeSpeed(NOMINAL_ELEVATION, SPIKE) };
    const spots = defenceSpots({ ...at, z: contact.height }, home.yaw, nominal, receivers, cfg.gravity, SPIKE);
    this.screen = { spiker: spiker.id, spots: new Map(receivers.map((r, i) => [r.id, spots[i]])) };
    for (const r of receivers) this.byId(r.id)!.returning = false;
  }

  /**
   * Posa da cui parte la rincorsa: il posto in formazione o, da soli, un punto fisso appena dietro il
   * centro del campo (senza, ogni schiacciata porterebbe il giocatore più avanti, fino al bordo).
   */
  protected attackHome(pl: Player): PlanarPose {
    if (this.team.length > 1) return formationSlots(this.team.length)[this.team.indexOf(pl)];
    return SINGLE_ATTACK_HOME;
  }

  /**
   * Alzata per la schiacciata, decisa al colpo precedente: colloca la palla avanti a chi schiaccerà (o,
   * di rado, sulla verticale di chi alza) con un apice che lascia il tempo di rincorsa e salto. Imposta
   * bersaglio e quota del rilancio del controllore di `setter`; restituisce il destinatario.
   */
  protected planSetUp(setter: Player, destination: number): number {
    setter.controller.throwSetUp = null;
    const cfg = this.config;
    if (this.techniqueMode === 'palleggio' || this.techniqueMode === 'bagher') return destination;
    const p = this.techniqueMode === 'schiacciata' ? 1 : setUpProbability(this.techniqueCounts, cfg.technique);
    if (this.spikeRng() >= p) return destination;
    const standing = this.spikeRng() < cfg.technique.mix.standingShare;
    const spiker = standing ? setter : (this.byId(destination) ?? setter);
    const def = varySpike(SPIKE, this.styleRng);
    const contact = spikeContactPoint(def, cfg.athlete.touchdownKnee, cfg.gravity, spiker.hand);
    const post = this.attackHome(spiker);
    const home = { ...post, yaw: post.yaw + def.params.style.bodyYaw };
    const ahead = standing ? 0 : this.attackAhead();
    setter.controller.throwTarget = bodyPointToWorld(home, { x: contact.offset.x + ahead, y: contact.offset.y });
    setter.controller.throwSetUp = { apex: def.params.setUp.apex, height: contact.height };
    this.nextSetUp = { spiker: spiker.id, def };
    return spiker.id;
  }

  /** Distanza a cui l'alzata colloca la palla: con due uomini il cerchio non lascia tutta la rincorsa. */
  protected attackAhead(): number {
    const full = SPIKE.params.approach.distance;
    return this.team.length > 1 ? Math.min(full, 2 * formationRadius(this.team.length) - 1.5) : full;
  }

  /** Punto di stacco: arretrato rispetto all'impatto di quanto si avanza in volo. */
  protected takeoffPoint(body: PlanarPose, standing: boolean, def: SpikeDefinition): PlanarVector {
    const back = standing ? 0 : def.params.approach.leapSpeed * (def.params.timing.airTime / 2);
    const course = body.yaw + def.params.style.approachAngle;
    return { x: body.x - back * Math.cos(course), y: body.y - back * Math.sin(course) };
  }

  /**
   * Limiti della rincorsa: si corre solo verso dove si guarda (o quasi); per arretrare o spostarsi di lato
   * si cammina senza voltarsi, altrimenti allo stacco il corpo sarebbe ancora girato.
   */
  protected attackLimits(from: PlanarPose, to: PlanarPose) {
    const { run, receive } = this.config.locomotion.policies;
    const d = Math.hypot(to.x - from.x, to.y - from.y);
    const off = Math.abs(wrapAngle(Math.atan2(to.y - from.y, to.x - from.x) - to.yaw));
    return d > ATTACK_ADJUST && off > RUN_ANGLE ? receive.limits : run.limits;
  }

  /**
   * Il destinatario dell'alzata prepara la schiacciata se la palla arriva alla quota d'impatto lasciando
   * il tempo di rincorsa, piegata e salita; altrimenti la ricezione torna ordinaria.
   */
  protected tryAttack(pl: Player, p: Vec3, v: Vec3): boolean {
    const built = this.buildAttack(pl, this.setUp!.def, p, v, 0);
    if (!built) {
      this.releaseDefence();
      this.setUp = null;
      return false;
    }
    const { plan, receivers, target } = built;
    this.commitAttack(pl, plan);
    if (target) this.prepareDefence(receivers, plan);
    return true;
  }

  protected commitAttack(pl: Player, plan: SpikePlan): void {
    this.attack = { spiker: pl.id, plan };
    pl.controller.spikePlan = plan;
    pl.controller.spike = plan.def;
    pl.technique = 'schiacciata';
    this.choice = { technique: 'schiacciata', reception: 'attack', probability: 1, draw: 0, player: pl.id };
    this.recordBallEvent('technique', 'attack', { player: pl.id, technique: 'schiacciata', probability: 1 });
  }

  /**
   * Piano di schiacciata sul pallone che fra `releaseIn` secondi sarà in `p` con velocità `v`; null se non
   * restano il tempo di rincorsa, piegata e salita.
   */
  protected buildAttack(pl: Player, def: SpikeDefinition, p: Vec3, v: Vec3, releaseIn: number) {
    const cfg = this.config;
    const g = cfg.gravity;
    const contact = spikeContactPoint(def, cfg.athlete.touchdownKnee, g, pl.hand);
    const t = descendingRootTime(p.z, v.z, contact.height, g);
    const post = this.attackHome(pl);
    const home = { ...post, yaw: wrapAngle(post.yaw + def.params.style.bodyYaw) };
    const pose = pl.root.measuredPose();
    const at = { x: p.x + v.x * t, y: p.y + v.y * t };
    const body = spikeBodyTarget(at, home.yaw, contact.offset);
    const distance = Math.hypot(body.x - pose.x, body.y - pose.y);
    const takeoff = this.takeoffPoint(body, isStandingSpike(distance, Math.hypot(v.x, v.y), def), def);
    // La rincorsa può sovrapporsi alla prima parte della piegata.
    const need = spikeContactDelay(def) - 0.3 + this.approachTime(pose, { ...takeoff, yaw: home.yaw }, def);
    const inside = this.team.length > 1 || Math.max(Math.abs(body.x), Math.abs(body.y)) < SINGLE_FIELD;
    if (!Number.isFinite(t) || releaseIn + t < need || !inside) return null;
    const standing = isStandingSpike(distance, Math.hypot(v.x, v.y), def);
    const from = { x: at.x, y: at.y, z: contact.height };
    const { shot, target, receivers } = this.chooseShot(pl, from, home.yaw, def);
    const planeYaw = home.yaw - shot.azimuth;
    const plan: SpikePlan = {
      time: this.engineRef.time + releaseIn + t,
      contact: from,
      yaw: home.yaw,
      standing,
      takeoff,
      shot,
      def,
      outgoing: this.spikeOutgoing(
        spikeImpact({ planeYaw, elevation: shot.elevation, speed: shot.speed }, 0, def),
        standing ? 0 : def.params.approach.leapSpeed,
        home.yaw + def.params.style.approachAngle,
      ),
      target: target?.id ?? null,
    };
    return { plan, receivers, target };
  }

  /** Tempo per arrivare da `from` al punto di stacco `to`. */
  protected approachTime(from: PlanarPose, to: PlanarPose, _def: SpikeDefinition): number {
    const d = Math.max(0, Math.hypot(to.x - from.x, to.y - from.y) - this.config.locomotion.arriveRadius);
    return minTravelTime(d, this.attackLimits(from, to));
  }

  /** Il pallone riceve anche la velocità orizzontale del corpo in volo. */
  protected spikeOutgoing(arm: Vec3, speed: number, course: number): Vec3 {
    return { x: arm.x + speed * Math.cos(course), y: arm.y + speed * Math.sin(course), z: arm.z };
  }

  protected chooseShot(pl: Player, from: Vec3, yaw: number, def: SpikeDefinition) {
    const others = this.team.filter((q) => q !== pl).map((q) => ({ id: q.id, ...this.attackHome(q) }));
    const receivers = [...(this.screen?.spots.keys() ?? [])].map((id) => others.find((o) => o.id === id)!);
    // La direzione verticale mira a dove il ricevitore aspetta ora (il suo piano), non al posto lasciato.
    const waiting = receivers.map(({ id }) => ({
      id,
      ...bodyPointToWorld(this.screen!.spots.get(id)!, { x: SPIKE.params.defence.platformReach, y: 0 }),
    }));
    return { ...drawShot(from, yaw, waiting, this.config.gravity, def, this.spikeRng), receivers };
  }

  /**
   * I due uomini di fronte vedono l'attacco: si avvicinano (il primo sulla direzione del colpo, l'altro a
   * coprire) e preparano il bagher sulla traiettoria attesa.
   */
  protected prepareDefence(receivers: readonly { id: number; x: number; y: number }[], plan: SpikePlan): void {
    // Riceve chi dei due ha meno strada fino al punto in cui il colpo è atteso; l'altro copre.
    const expected = defenceSpots(plan.contact, plan.yaw, plan.shot, receivers, this.config.gravity, SPIKE)[0];
    const way = (id: number) => {
      const at = this.byId(id)!.motion.reference;
      return Math.hypot(expected.x - at.x, expected.y - at.y);
    };
    receivers = [...receivers].sort((a, b) => way(a.id) - way(b.id));
    const spots = defenceSpots(plan.contact, plan.yaw, plan.shot, receivers, this.config.gravity, SPIKE);
    this.defence = { player: receivers[0].id, struck: false, spots: new Map(receivers.map((r, i) => [r.id, spots[i]])) };
    for (const [id, spot] of this.defence.spots) {
      const pl = this.byId(id)!;
      pl.receptionYaw = spot.yaw;
      pl.returning = false;
      pl.technique = 'bagher';
      pl.controller.throwSetUp = null;
      pl.controller.throwTarget = null;
      pl.controller.prepareBagher();
      pl.controller.planBagher(plan.time, plan.contact, plan.outgoing, pl.receptionYaw);
    }
    this.screen = null;
    this.aimDefender(plan);
  }

  /**
   * Il difensore atteso si posiziona con la geometria reale del suo piano: il pallone, dopo il colpo, vola
   * troppo poco per correggersi.
   */
  protected aimDefender(plan: SpikePlan): void {
    const d = this.defence!;
    const pl = this.byId(d.player)!;
    const platform = pl.controller.bagherPlan;
    if (!platform) return;
    const t = descendingRootTime(plan.contact.z, plan.outgoing.z, platform.height, this.config.gravity);
    if (!Number.isFinite(t)) return;
    const at = { x: plan.contact.x + plan.outgoing.x * t, y: plan.contact.y + plan.outgoing.y * t };
    const yaw = Math.atan2(plan.contact.y - at.y, plan.contact.x - at.x);
    const spot = spikeBodyTarget(at, yaw, platform.offset);
    // Un colpo lungo si aspetta più indietro, ma non fuori dall'area di gioco.
    if (Math.hypot(spot.x, spot.y) > formationRadius(this.team.length) + DEFENCE_BACK) return;
    pl.receptionYaw = yaw;
    d.spots.set(pl.id, spot);
  }

  /** A colpo partito riceve chi, dei due, è più vicino a dove il pallone scende davvero al piano del bagher. */
  protected closestDefender(p: Vec3, v: Vec3): number {
    const d = this.defence!;
    const t = descendingRootTime(p.z, v.z, this.bagherHeight, this.config.gravity);
    if (!Number.isFinite(t)) return d.player;
    const off = (id: number) => {
      const at = this.idealPointOf(this.byId(id)!);
      return Math.hypot(at.x - p.x - v.x * t, at.y - p.y - v.y * t);
    };
    return [...d.spots.keys()].reduce((best, id) => (off(id) < off(best) ? id : best), d.player);
  }

  /**
   * Spostamento verso `to` entro `time` secondi. Camminando ci si muove in ogni direzione mentre ci si gira
   * verso `to.yaw`; correndo bisogna prima voltarsi e poi riorientarsi. Si corre solo se camminando non si
   * arriva in tempo e la corsa, rotazioni comprese, è davvero più rapida.
   */
  protected travel(pl: Player, to: PlanarPose, time: number, arriveRadius = this.config.locomotion.arriveRadius): { intent: MotionIntent; run: boolean } {
    const { run, receive } = this.config.locomotion.policies;
    const ref = pl.motion.reference;
    const d = Math.hypot(to.x - ref.x, to.y - ref.y);
    const course = Math.atan2(to.y - ref.y, to.x - ref.x);
    const walkTime = Math.max(d / receive.limits.maxSpeed, Math.abs(wrapAngle(to.yaw - ref.yaw)) / run.limits.maxYawRate);
    const turns = this.runTurns(ref.yaw, course, to.yaw);
    const runTime = d / run.limits.maxSpeed + turns / run.limits.maxYawRate;
    const running = walkTime > time && runTime < walkTime;
    const speed = running ? run.limits.maxSpeed : receive.limits.maxSpeed;
    return {
      intent: { kind: 'goTo', target: { x: to.x, y: to.y }, arriveRadius, speed, heading: { mode: 'yaw', yaw: to.yaw } },
      run: running,
    };
  }

  /** Rotazione totale richiesta da una corsa: voltarsi verso la direzione di marcia e poi riorientarsi [rad]. */
  protected runTurns(from: number, course: number, to: number): number {
    return Math.abs(wrapAngle(course - from)) + Math.abs(wrapAngle(to - course));
  }

  /** Aggiorna istante e punto d'impatto dell'attacco dal pallone reale, fino all'inizio del colpo. */
  protected updateAttack(p: Vec3, v: Vec3): void {
    const a = this.attack;
    if (!a) return;
    const e = this.engineRef;
    const pl = this.byId(a.spiker);
    const phase = pl?.phase ?? null;
    if (!pl || e.time > a.plan.time + 0.3) {
      this.clearAttack();
      return;
    }
    const t = descendingRootTime(p.z, v.z, a.plan.contact.z, this.config.gravity);
    if (phase !== 'swing' && phase !== 'finish' && Number.isFinite(t)) {
      a.plan.time = e.time + t;
      a.plan.contact = { x: p.x + v.x * t, y: p.y + v.y * t, z: a.plan.contact.z };
      if (!pl.controller.airborne) {
        const contact = spikeContactPoint(a.plan.def, this.config.athlete.touchdownKnee, this.config.gravity, pl.hand);
        a.plan.takeoff = this.takeoffPoint(spikeBodyTarget(a.plan.contact, a.plan.yaw, contact.offset), a.plan.standing, a.plan.def);
      }
    }
    this.updateDefence(a.plan);
  }

  /** Chi difende segue il colpo atteso finché non parte. */
  protected updateDefence(plan: SpikePlan): void {
    if (!this.defence || this.defence.struck) return;
    for (const id of this.defence.spots.keys()) {
      const helper = this.byId(id)!;
      helper.controller.planBagher(plan.time, plan.contact, plan.outgoing, helper.receptionYaw);
    }
    this.aimDefender(plan);
  }

  /**
   * Tempo all'impatto per la statechart. A braccio caricato è aumentato della differenza fra il colpo più
   * lento e quello estratto: un braccio più veloce parte più tardi e arriva nello stesso istante.
   */
  protected timeToSpike(phase: JugglePhase): number {
    const { plan } = this.attack!;
    const t = plan.time - this.engineRef.time;
    // Le soglie della statechart sono quelle di riferimento: si compensano le differenze di questa esecuzione.
    const nominal = spikeLeads(SPIKE);
    const own = spikeLeads(plan.def);
    if (phase === 'approach') return t - (own.takeoff - nominal.takeoff);
    if (phase === 'takeoff') return t - (own.cock - nominal.cock);
    return phase === 'cock' ? t + SPIKE.params.timing.swingDurationSlow - swingDuration(plan.shot.speed, plan.def) : t;
  }

  /** Contatto reale della mano: la legge d'impatto assegna l'uscita (impatto assistito). */
  protected strikeSpike(pl: Player, p: Vec3): void {
    const a = this.attack;
    if (!a) return;
    const e = this.engineRef;
    const { plan } = a;
    const site = pl.palmSites[pl.hand === 'right' ? 1 : 0];
    const hand = e.sitePosition(site);
    const planeYaw = plan.yaw - plan.shot.azimuth;
    const raw = spikeImpact({ planeYaw, elevation: plan.shot.elevation, speed: plan.shot.speed }, offCentre(p, hand, planeYaw), SPIKE);
    // La traiettoria resta entro ±45° dallo sguardo anche con la palla molto decentrata.
    const max = SPIKE.params.shot.azimuthMax;
    const azimuth = Math.min(max, Math.max(-max, wrapAngle(plan.yaw - Math.atan2(raw.y, raw.x))));
    const h = Math.hypot(raw.x, raw.y);
    const body = pl.motion.velocity;
    const out = { x: h * Math.cos(plan.yaw - azimuth) + body.vx, y: h * Math.sin(plan.yaw - azimuth) + body.vy, z: raw.z };
    const eye = pl.headCenter();
    const R = e.bodyRotation(e.bodyId(`${pl.prefix}testa`));
    const to = [p.x - eye.x, p.y - eye.y, p.z - eye.z];
    const gazeError = Math.acos(Math.max(-1, Math.min(1, (R[0] * to[0] + R[3] * to[1] + R[6] * to[2]) / Math.hypot(...to))));
    const before = this.lastHand;
    const handSpeed = before && before.player === pl.id ? Math.hypot(hand.x - before.p.x, hand.y - before.p.y, hand.z - before.p.z) / (e.time - before.time) : 0;
    e.strikeBall(out, true);
    this.strikeHold = STRIKE_HOLD_TICKS;
    this.assistedImpacts++;
    this.spikes.push({
      tick: e.tick,
      player: pl.id,
      hitter: pl.hand,
      target: plan.target,
      standing: plan.standing,
      ball: p,
      hand,
      handSpeed,
      yaw: plan.yaw,
      planned: plan.shot,
      shot: {
        azimuth: wrapAngle(plan.yaw - Math.atan2(out.y, out.x)),
        elevation: Math.atan2(out.z, Math.hypot(out.x, out.y)),
        speed: Math.hypot(out.x, out.y, out.z),
      },
      gazeError,
    });
    this.recordBallEvent('spike', plan.standing ? 'standing' : 'approach', { player: pl.id, destination: plan.target ?? undefined });
  }

  protected lastHand: { player: number; time: number; p: Vec3 } | null = null;

  /** Imposta la modalità di scelta del fondamentale (dalla ricezione successiva). */
  setTechniqueMode(mode: TechniqueMode): void {
    this.techniqueMode = mode;
  }

  /**
   * Fondamentale della ricezione: deciso una sola volta per volo, appena il pallone è libero e il ricevitore
   * è noto. Se il ricevitore cambia prima di prepararsi si rivaluta la traiettoria per il nuovo uomo con lo
   * stesso numero casuale. Aggiorna poi il piano degli avambracci finché il colpo non è partito.
   */
  protected updateTechnique(p: Vec3, v: Vec3, poses: PlanarPose[], receiver: number, handler: number): void {
    const cfg = this.config;
    const e = this.engineRef;
    if (handler >= 0 || receiver < 0 || this.lostGeneration === this.generation) return;
    const pl = this.team[receiver];
    if (this.attack) return;
    if (this.choice && this.choice.player !== pl.id) this.releaseChoice();
    if (this.defence) {
      // Difesa della schiacciata: il piano segue il pallone reale dopo il colpo.
      if (this.defence.struck && pl.id === this.defence.player) pl.controller.planBagher(e.time, p, v, pl.receptionYaw);
      return;
    }
    if (!this.choice) {
      if (this.setUp?.spiker === pl.id) {
        // Chi ha appena alzato o sta ancora atterrando prepara l'attacco appena è libero.
        if (!ATTACK_ENTRY.includes(pl.phase) || pl.controller.airborne || pl.mode === 'manual') return;
        if (this.tryAttack(pl, p, v)) return;
      }
      // Chi ha appena giocato completa prima il gesto (accompagnamento del bagher, rilascio).
      if (!isFreePhase(pl.phase) || pl.phase === 'strike' || pl.phase === 'follow' || isSpikePhase(pl.phase)) return;
      this.flightDraw ??= this.techniqueRng();
      // Scelta annullata a mani già giunte (es. cambio di formazione): il gesto avviato resta il bagher.
      const mode = isBagherPhase(pl.phase) ? 'bagher' : pl.mode === 'manual' ? 'palleggio' : this.techniqueMode;
      // In squadra si riceve rivolti al centro del cerchio, da soli con l'orientamento tenuto finora.
      const yaw = poses[receiver].yaw;
      const home = this.team.length > 1 ? formationSlots(this.team.length)[receiver].yaw : pl.locomotion.homeYaw(yaw);
      pl.receptionYaw = this.team.length > 1 || Math.abs(wrapAngle(home - yaw)) < HOME_YAW_RANGE ? home : yaw;
      const features = this.receptionFeatures(pl, p, v, poses[receiver]);
      let choice = chooseTechnique(features, cfg.technique, mode === 'schiacciata' ? 'auto' : mode, this.flightDraw);
      if (mode === 'auto' && features.palleggioFeasible && features.bagherFeasible) {
        const probability = balancedBagherProbability(choice.probability, this.techniqueCounts, cfg.technique);
        choice = { ...choice, probability, technique: this.flightDraw < probability ? 'bagher' : 'palleggio' };
      }
      if (choice.technique === 'palleggio') {
        this.flightSetDraw ??= this.setRng();
        choice = { ...choice, grounded: this.flightSetDraw < cfg.technique.groundedSetShare };
        pl.controller.groundedSet = choice.grounded!;
      }
      this.choice = { ...choice, player: pl.id };
      pl.technique = choice.technique;
      if (choice.technique === 'bagher') {
        const n = this.team.length;
        if (n > 1) {
          this.pendingDestination = pickDestination(this.team.map((q) => q.id), this.rng);
          const k = this.team.findIndex((q) => q.id === this.pendingDestination);
          pl.controller.throwTarget = slotIdealPoint(formationSlots(n)[k], this.idealOffset);
        } else pl.controller.throwTarget = null;
        this.pendingDestination = this.planSetUp(pl, this.pendingDestination ?? pl.id);
        pl.controller.prepareBagher();
      }
      this.recordBallEvent('technique', choice.reception, { player: pl.id, technique: choice.technique, probability: choice.probability, ...(choice.grounded !== undefined ? { grounded: choice.grounded } : {}) });
    }
    if (pl.technique === 'bagher') pl.controller.planBagher(e.time, p, v, pl.receptionYaw);
  }

  /** Traiettoria ed eseguibilità dei due fondamentali per il ricevitore (con i limiti della corsa). */
  protected receptionFeatures(pl: Player, p: Vec3, v: Vec3, pose: PlanarPose) {
    const cfg = this.config;
    const g = cfg.gravity;
    const height = palleggioContactHeight(cfg.palleggio, g);
    const base = {
      ballPosition: p,
      ballVelocity: v,
      gravity: g,
      pose,
      limits: cfg.locomotion.policies.run.limits,
      arriveRadius: cfg.locomotion.arriveRadius,
    };
    const high = planIntercept({ ...base, catchHeight: height, idealOffset: this.idealOffset });
    const probe = pl.controller.probeBagher(this.engineRef.time, p, v, pl.receptionYaw);
    const low = probe ? planIntercept({ ...base, catchHeight: probe.height, idealOffset: probe.offset, receptionYaw: pl.receptionYaw }) : null;
    const t = Number.isFinite(high.timeToCatch) ? high.timeToCatch : (low?.timeToCatch ?? 0);
    // Modalità singola: le guide del bacino arrivano a ±5,5 m, chi arretra oltre non raggiunge il pallone.
    const inside = this.team.length > 1 || !low?.bodyTarget || Math.max(Math.abs(low.bodyTarget.x), Math.abs(low.bodyTarget.y)) < SINGLE_FIELD;
    const turn = Math.max(0, Math.abs(wrapAngle(pl.receptionYaw - pose.yaw)) - 0.3) / cfg.locomotion.policies.receive.limits.maxYawRate;
    const vz = v.z - g * t;
    const vh = Math.hypot(v.x, v.y);
    return {
      apex: v.z > 0 ? p.z + (v.z * v.z) / (2 * g) : p.z,
      palleggioHeight: height,
      speed: Math.hypot(vh, vz),
      descentAngle: Math.atan2(-vz, vh),
      distance: high.distance,
      palleggioFeasible: isFeasible(high, palleggioMachineParams(cfg.palleggio, cfg.dt, g).jumpLead),
      // In bagher il corpo deve anche essere girato verso la ricezione prima del colpo.
      bagherFeasible: low !== null && inside && isFeasible(low, bagherLeads(cfg.bagher).crouch + turn),
    };
  }

  /** Tempo all'impatto sul piano se il corpo può arrivarci camminando a braccia unite; altrimenti Infinity. */
  protected timeToPlatform(pl: Player): number {
    const plan = pl.technique === 'bagher' ? pl.controller.bagherPlan : null;
    if (!plan) return Infinity;
    const t = plan.time - this.engineRef.time;
    // Difesa di una schiacciata: ci si avvicina e poi le braccia si preparano sul posto.
    const spot = this.defence?.spots.get(pl.id);
    if (spot) {
      const ref = pl.motion.reference;
      const there = Math.hypot(spot.x - ref.x, spot.y - ref.y) < DEFENCE_SETTLE;
      return this.defence!.struck || there || isBagherPhase(pl.phase) || t <= bagherLeads(this.config.bagher).crouch ? t : Infinity;
    }
    // Bagher già in preparazione: si prosegue fino all'impatto.
    if (isBagherPhase(pl.phase)) return t;
    const ic = pl.interceptPlan;
    if (!ic || (ic.status === 'unreachable' && ic.distance > PLATFORM_TOLERANCE)) return Infinity;
    const walk = minTravelTime(Math.max(0, ic.distance - PLATFORM_TOLERANCE), this.config.locomotion.policies.receive.limits);
    // Finché serve correre si corre: le mani si uniscono al più tardi in tempo per la piegata.
    return walk <= t || t <= bagherLeads(this.config.bagher).crouch ? t : Infinity;
  }

  /**
   * Ricevitore della palla in volo (squadra): il più vicino al punto di ricaduta stimato, con
   * spareggio deterministico e isteresi; non cambia più quando il ricevitore corrente ha già le
   * braccia in ricezione. Con la palla in mano il ricevitore è chi la gestisce.
   */
  protected updateInterceptor(p: Vec3, v: Vec3, handler: number): void {
    const cfg = this.config;
    if (this.lostGeneration === this.generation) {
      this.interceptorId = null;
      this.landing = null;
      return;
    }
    let t = descendingRootTime(p.z, v.z, palleggioInterceptParams(cfg.palleggio, cfg.gravity).catchHeight, cfg.gravity);
    // Palla che non arriva alla quota del palleggio: ricaduta alla quota del bagher.
    if (!Number.isFinite(t)) t = descendingRootTime(p.z, v.z, this.bagherHeight, cfg.gravity);
    this.landing = Number.isFinite(t) ? { x: p.x + v.x * t, y: p.y + v.y * t } : null;
    if (handler >= 0) {
      this.interceptorId = this.team[handler].id;
      return;
    }
    // Alzata e attacco riservano il pallone allo schiacciatore, dopo il colpo al difensore designato.
    const forced = this.defence?.struck ? this.defence.player : (this.attack?.spiker ?? this.setUp?.spiker ?? null);
    if (forced !== null) {
      this.interceptorId = forced;
      return;
    }
    if (!this.landing) return;
    const cur = this.byId(this.interceptorId);
    const locked = cur && (cur.phase === 'raising' || cur.phase === 'load' || cur.phase === 'anticipate' || (BAGHER_PREP_PHASES as readonly (JugglePhase | null)[]).includes(cur.phase));
    if (locked) return;
    this.interceptorId = selectInterceptor(
      this.team.map((pl) => ({ id: pl.id, point: this.idealPointOf(pl) })),
      this.landing,
      cur ? cur.id : null,
      INTERCEPTOR_MARGIN,
    );
  }

  /**
   * Rincorsa: si attende (arretrando se serve) e poi si corre in modo da passare sul punto di stacco,
   * ancora in velocità, quando il salto deve partire.
   */
  protected runUp(pl: Player, plan: SpikePlan, phase: JugglePhase): MotionIntent {
    const cfg = this.config;
    const t = plan.def.params.timing;
    const at = plan.takeoff;
    const ref = pl.motion.reference;
    const heading = { mode: 'yaw', yaw: plan.yaw } as const;
    const d = Math.hypot(at.x - ref.x, at.y - ref.y);
    const left = plan.time - this.engineRef.time - spikeContactDelay(plan.def);
    const { leapSpeed, runUp, plantDistance } = plan.def.params.approach;
    const course = plan.yaw + plan.def.params.style.approachAngle;
    if (phase === 'takeoff' && !plan.standing) {
      // Ultimo passo: velocità che scende da quella di corsa a quella del volo, arrivando allo stacco in tempo.
      const remaining = Math.max(0.06, left + t.loadDuration);
      const speed = d < 0.03 ? 0 : Math.min(2.6, Math.max(0.6 * leapSpeed, (2 * d) / remaining - leapSpeed));
      return { kind: 'move', direction: Math.atan2(at.y - ref.y, at.x - ref.x), frame: 'world', speed, heading };
    }
    // Punto in cui deve trovarsi quando comincia la piegata.
    const back = (x: number): PlanarVector => ({ x: at.x - x * Math.cos(course), y: at.y - x * Math.sin(course) });
    const plant = back(plan.standing ? 0 : plantDistance);
    const along = (from: PlanarVector, to: PlanarVector) => (to.x - from.x) * Math.cos(course) + (to.y - from.y) * Math.sin(course);
    const toPlant = Math.hypot(plant.x - ref.x, plant.y - ref.y);
    const limits = this.attackLimits(ref, { ...plant, yaw: plan.yaw });
    // Si parte quando il tempo rimasto basta appena: la rincorsa arriva allo stacco in velocità.
    const need = minTravelTime(toPlant, limits);
    if (!plan.standing && Math.hypot(pl.motion.velocity.vx, pl.motion.velocity.vy) < 0.5 && left > need + 0.15) {
      const start = back(runUp);
      const walk = cfg.locomotion.policies.receive.limits;
      const retreat = Math.hypot(start.x - ref.x, start.y - ref.y);
      if (along(start, ref) > 0.3 && left > minTravelTime(retreat, walk) + minTravelTime(runUp - plantDistance, limits) + 0.2) {
        return { kind: 'goTo', target: start, arriveRadius: cfg.locomotion.arriveRadius, speed: walk.maxSpeed, heading };
      }
      return { kind: 'stop', heading };
    }
    // Passo regolato sul tempo: si arriva al punto di piegata quando serve, ancora in corsa verso lo stacco.
    const speed = plan.standing ? limits.maxSpeed : Math.min(limits.maxSpeed, Math.max(0.8, toPlant / Math.max(0.12, left)));
    return { kind: 'goTo', target: at, arriveRadius: cfg.locomotion.arriveRadius, speed, heading };
  }

  /**
   * Parabola del salto: in volo il bacino avanza a velocità costante verso il punto d'impatto e oltre, e
   * all'atterraggio frena. Resta valida anche se l'attacco viene annullato a mezz'aria.
   */
  protected leapMotion(pl: Player, phase: JugglePhase): { intent: MotionIntent; limits: MotionLimits } | null {
    const c = pl.controller;
    const stage = c.jumpStage;
    const attack = this.attack?.spiker === pl.id ? this.attack.plan : null;
    if (stage === 'air' && !pl.leap && attack && isSpikePhase(phase)) {
      const contact = spikeContactPoint(attack.def, this.config.athlete.touchdownKnee, this.config.gravity, pl.hand);
      const body = spikeBodyTarget(attack.contact, attack.yaw, contact.offset);
      const ref = pl.motion.reference;
      const left = Math.max(0.2, attack.time - this.engineRef.time);
      const speed = attack.standing ? 0 : Math.min(SPIKE.params.approach.leapSpeedMax, Math.hypot(body.x - ref.x, body.y - ref.y) / left);
      pl.leap = { direction: Math.atan2(body.y - ref.y, body.x - ref.x), speed };
    }
    if (!pl.leap) return null;
    const limits = { ...this.config.locomotion.policies.run.limits, maxSpeed: SPIKE.params.approach.leapSpeedMax, maxAcceleration: 14, maxDeceleration: 8 };
    const heading = { mode: 'hold' } as const;
    if (stage === 'air') return { intent: { kind: 'move', direction: pl.leap.direction, frame: 'world', speed: pl.leap.speed, heading }, limits };
    if (stage === 'land') return { intent: { kind: 'stop', heading }, limits };
    pl.leap = null;
    return null;
  }

  /** Esegue un passo fisso se lo stato è `running`. Restituisce false se non avanza. */
  tick(): boolean {
    if (this.state !== 'running') return false;
    const t0 = now();
    const e = this.engineRef;
    const cfg = this.config;
    const team = this.team;
    const n = team.length;
    const contacts = e.observeContacts(true);
    this.lastContacts.length = 0;
    this.lastContacts.push(...contacts.samples);
    let p = e.ballPosition();
    let v = e.ballVelocity();
    const environment = this.environmentForce(p, v);
    this.observePlay(contacts, p, v);
    this.timeToCatch = ballisticTimeTo(p.z, v.z, palleggioInterceptParams(cfg.palleggio, cfg.gravity).catchHeight, cfg.gravity);

    // Ruoli all'inizio del tick (dallo stato del tick precedente).
    const handlerBefore = n > 1 ? this.handlerIndex() : -1;
    if (n > 1) this.updateInterceptor(p, v, handlerBefore);
    const interceptorIdx = n > 1 ? team.findIndex((pl) => pl.id === this.interceptorId) : 0;
    // Contatto mani-pallone «valido» (che avvia la gestione): solo chi gestisce la palla o, con la palla
    // libera, il ricevitore. Gli urti degli altri restano urti fisici (il pallone rimbalza), senza presa.
    // Nelle fasi del bagher conta il piano degli avambracci: le mani giunte non prendono il pallone.
    const phaseBefore = team.map((pl) => pl.phase ?? 'raising');
    const onPlatform = (i: number) => isBagherPhase(phaseBefore[i]);
    const own = (i: number) => onPlatform(i) ? (contacts.platformBallBy?.[i] ?? 0) > 0 : (n === 1 ? contacts.handBall : (contacts.handBallBy?.[i] ?? 0) > 0);
    const allowed = (i: number) => n === 1 || (handlerBefore >= 0 ? i === handlerBefore : i === interceptorIdx);
    // Durante la schiacciata conta solo il contatto nel colpo: la mano non avvia mai una presa.
    const onSpike = (i: number) => isSpikePhase(phaseBefore[i]) && phaseBefore[i] !== 'swing' && phaseBefore[i] !== 'hit';
    // Una schiacciata si colpisce fra le quote valide: più in basso la mano non conta come colpo.
    const tooLow = (i: number) => phaseBefore[i] === 'swing' && p.z < SPIKE.params.setUp.minHeight;
    // Nella schiacciata vale anche il colpo di polso: l'avambraccio tocca il pallone accanto al palmo.
    const wrist = (i: number) => {
      const pl = team[i];
      if (phaseBefore[i] !== 'swing' || !(contacts.bodyBallBy?.[i] ?? 0)) return false;
      const palm = e.sitePosition(pl.palmSites[pl.hand === 'right' ? 1 : 0]);
      return Math.hypot(palm.x - p.x, palm.y - p.y, palm.z - p.z) < WRIST_REACH;
    };
    const handBall = team.map((_, i) => (own(i) || wrist(i)) && allowed(i) && !onSpike(i) && !tooLow(i));

    const poses = team.map((pl) => pl.root.measuredPose());
    if (this.handlerIndex() < 0) this.updateAttack(p, v);
    this.updateTechnique(p, v, poses, interceptorIdx, n > 1 ? handlerBefore : this.handlerIndex());
    if (this.lowRise && p.z > this.lowRiseEnd) this.lowRise = false;
    const lowPlay = this.lowRise || team.some((pl) => pl.technique === 'bagher');
    const attacker = this.attack?.spiker ?? null;
    // Stato locomotorio di ogni uomo: fase, appoggi e postura dal moto realizzato e dalla posa misurata.
    const frames = team.map((pl, i) => pl.advanceLocomotion(poses[i]));
    const pre = team.map((pl, i) => {
      pl.updateFeet(contacts);
      if (pl.armSolver) pl.armSolver.bodyYaw = poses[i].yaw;
      // Prima l'osservazione al controllore per la decisione di rilascio, poi la macchina.
      return pl.controller.compute(pl.input(phaseBefore[i], { p, v }, contacts, poses[i], frames[i]));
    });
    const heldByOther = (i: number) =>
      n > 1 && handlerBefore >= 0 && handlerBefore !== i && (own(handlerBefore) || e.gripActiveFor(handlerBefore));
    team.forEach((pl, i) =>
      pl.send({
        type: 'TICK',
        obs: {
          tick: e.tick,
          time: e.time,
          ballZ: p.z,
          ballVz: v.z,
          handBall: handBall[i],
          grip: n === 1 ? e.gripActive : e.gripActiveFor(i),
          ballFloor: contacts.ballFloor,
          releaseReady: pre[i].releaseReady,
          // Ognuno alla quota di contatto del proprio palleggio (in salto o a piedi a terra).
          timeToCatch: this.observedTimeToCatch(pl, ballisticTimeTo(p.z, v.z, palleggioInterceptParams(pl.controller.nextGesture, cfg.gravity).catchHeight, cfg.gravity)),
          // Piano d'inseguimento del tick precedente (1 passo di ritardo): con pallone destinato a essere
          // irraggiungibile le braccia non risalgono e restano nell'oscillazione della corsa.
          catchUnreachable: pl.interceptPlan?.status === 'unreachable',
          ballFar:
            pl.interceptPlan?.status === 'unreachable' &&
            pl.interceptPlan.distance > pl.controller.gesture.params.reception.trackRange,
          gait: pl.locomotion.observation(),
          ...(pl.technique === 'bagher' ? { bagher: true, timeToPlatform: this.timeToPlatform(pl) } : {}),
          ...(onPlatform(i) ? { platformBall: handBall[i] } : {}),
          lowPlay: this.lowPlayNow(lowPlay),
          ...(pl.id === attacker && this.attack ? { timeToSpike: this.timeToSpike(phaseBefore[i]) } : {}),
          ...(n > 1 ? { ballHeld: heldByOther(i), standDown: this.standsDown(pl, i, interceptorIdx, handlerBefore) } : {}),
        },
      }),
    );
    if (this.state !== 'running') {
      e.setGrip(false);
      e.setBallExternalForce({ x: 0, y: 0, z: 0 });
      this.finishTickTiming(t0);
      return false;
    }
    // Ciclo di vita della palla: perdita (presa e forze off) e, a terra dopo l'attesa, nuova palla.
    let lostReason: LossReason | null = null;
    team.forEach((pl, i) => {
      if (pl.phase === 'recover' && phaseBefore[i] !== 'recover') {
        this.onPlayerLost(pl);
        lostReason ??= pl.actor.getSnapshot().context.lossReason ?? 'missed';
      }
    });
    if (lostReason && this.lostGeneration !== this.generation) {
      this.lostGeneration = this.generation;
      this.onBallLost(lostReason);
    }
    const recoveries = team.map((pl) => pl.recovery);
    if (recoveries.includes('grounded') && this.regionsGroundedLogged !== this.generation) {
      this.regionsGroundedLogged = this.generation;
      this.recordBallEvent('grounded');
    }
    if (recoveries.includes('respawn') && !recoveries.includes('dropping') && !recoveries.includes('grounded') && this.respawnReady()) {
      this.respawnBall();
      p = e.ballPosition();
      v = e.ballVelocity();
      this.timeToCatch = ballisticTimeTo(p.z, v.z, palleggioInterceptParams(cfg.palleggio, cfg.gravity).catchHeight, cfg.gravity);
      if (n > 1) this.updateInterceptor(p, v, -1);
    }
    const phases = team.map((pl) => pl.phase ?? 'raising');
    // Assi prima del ricalcolo (errore orizzontale alla ricezione, come nella modalità singola).
    const axes = team.map((pl, i) => pl.controller.receptionPoint(phases[i], poses[i]));
    // Nuovo rilancio: al primo contatto del ciclo si estrae il destinatario (lanciatore incluso).
    team.forEach((pl, i) => {
      const entered = (phase: JugglePhase) => phases[i] === phase && phaseBefore[i] !== phase;
      const technique: Technique | null = entered('contact') ? 'palleggio' : entered('impact') ? 'bagher' : entered('hit') ? 'schiacciata' : null;
      if (technique) v = this.handleContact(pl, technique, p, v);
    });
    if (n > 1 && this.setUp && !this.screen && !this.attack && !this.defence) this.approachSpiker(this.byId(this.setUp.spiker)!);
    const hitter = this.attack ? this.byId(this.attack.spiker) : undefined;
    this.lastHand = hitter ? { player: hitter.id, time: e.time, p: e.sitePosition(hitter.palmSites[hitter.hand === 'right' ? 1 : 0]) } : null;
    const outs = team.map((pl, i) =>
      phases[i] === phaseBefore[i] ? pre[i] : pl.controller.compute(pl.input(phases[i], { p, v }, contacts, poses[i], frames[i]), true),
    );
    const handler = n > 1 ? this.handlerIndex() : 0;
    if (n > 1 && team.filter((pl) => HANDLING.includes(pl.phase)).length > 1) this.exclusivityViolations++;
    const lost = this.lostGeneration === this.generation;
    const interceptNow = n > 1 ? team.findIndex((pl) => pl.id === this.interceptorId) : 0;

    // --- Locomozione: politica dalla postura, intenzione (ruolo o manuale), un passo per tick per uomo.
    const slots = n > 1 ? this.formation : null;
    team.forEach((pl, i) => {
      const phase = phases[i];
      // In volo (dallo stacco all'atterraggio) il corpo non trasla né ruota, qualunque sia la fase (es.
      // palla persa in volo) e anche in modalità manuale: nessun moto del bacino senza appoggio.
      const phasePosture = postureFor(phase, pl.controller.gesture, pl.controller.bagher);
      pl.posture = pl.controller.airborne ? 'hold' : phasePosture;
      const free = isFreePhase(phase) && !handBall[i];
      const attack = this.attack?.spiker === pl.id ? this.attack.plan : null;
      const chasing = n === 1 || (i === interceptNow && !lost) || (pl.id === this.defence?.player && !lost);
      // Prima del colpo i due difensori raggiungono il proprio posto.
      const spot = this.attack && !this.defence?.struck ? this.defence?.spots.get(pl.id) : this.screen?.spots.get(pl.id);
      // Punto di ricezione del fondamentale scelto: sopra la fronte oppure sul piano davanti al corpo.
      const platform = pl.technique === 'bagher' ? pl.controller.bagherPlan : null;
      pl.interceptPlan =
        pl.mode === 'auto' && free && chasing && !attack && !spot
          ? planIntercept({
              ballPosition: p,
              ballVelocity: v,
              catchHeight: platform?.height ?? palleggioInterceptParams(pl.controller.nextGesture, cfg.gravity).catchHeight,
              gravity: cfg.gravity,
              pose: pl.motion.reference,
              idealOffset: platform?.offset ?? this.idealOffset,
              ...(platform ? { receptionYaw: pl.receptionYaw, walk: cfg.locomotion.policies.receive.limits } : {}),
              // Raggiungibilità con la politica della fase: il blocco del salto è temporaneo (fino all'appoggio).
              limits: this.policyFor(pl, cfg.locomotion.policies[phasePosture]).limits,
              arriveRadius: cfg.locomotion.arriveRadius,
            })
          : null;
      let intent: MotionIntent;
      let running = false;
      const role = pl.mode !== 'manual' && !(attack && isFreePhase(phase) && phase !== 'finish') ? this.roleMotion(pl, i, phase) : null;
      if (role) {
        ({ intent, run: running } = role);
        pl.intentKind = 'intercept';
      } else if (pl.mode === 'manual') {
        intent = pl.manualIntent;
        pl.intentKind = 'manual';
      } else if (attack && isFreePhase(phase) && phase !== 'finish') {
        intent = this.runUp(pl, attack, phase);
        pl.intentKind = 'intercept';
      } else if (spot && !isSpikePhase(phase)) {
        const impact = this.attack ? this.attack.plan.time - this.engineRef.time : Number.isFinite(this.timeToCatch) ? this.timeToCatch : RETURN_TIME;
        const left = impact - bagherLeads(cfg.bagher).strike;
        ({ intent, run: running } = this.travel(pl, spot, left, PLATFORM_TOLERANCE));
        pl.intentKind = 'intercept';
      } else if (pl.interceptPlan) {
        intent = pl.interceptPlan.intent;
        pl.intentKind = 'intercept';
      } else if (slots && !chasing) {
        // Formazione: raggiungi (o mantieni) il proprio posto guardando il centro.
        const s = slots[i];
        const ref = pl.motion.reference;
        if (pl.returning && Math.hypot(s.x - ref.x, s.y - ref.y) <= 2 * cfg.locomotion.arriveRadius) pl.returning = false;
        if (pl.returning) {
          // Di ritorno dalla difesa: il passo dipende da distanza e tempo prima del prossimo pallone.
          ({ intent, run: running } = this.travel(pl, s, Number.isFinite(this.timeToCatch) ? this.timeToCatch : RETURN_TIME));
        } else {
          intent = { kind: 'goTo', target: { x: s.x, y: s.y }, arriveRadius: cfg.locomotion.arriveRadius, heading: { mode: 'yaw', yaw: s.yaw } };
        }
        pl.intentKind = 'formation';
      } else {
        intent = { kind: 'stop', heading: { mode: 'hold' } };
        pl.intentKind = 'stop';
      }
      if (pl.mode !== 'manual') intent = this.orient(pl, intent);
      // Chi deve correre per la difesa (o per tornare) usa la politica della corsa, se è libero di farlo.
      if (running && !pl.controller.airborne && !isBagherPhase(phase) && !isSpikePhase(phase)) pl.posture = 'run';
      const base = cfg.locomotion.policies[pl.posture];
      // Chi difende si gira verso l'attaccante con la prontezza della corsa, anche camminando.
      const turning = spot && !isSpikePhase(phase) ? { ...base, limits: { ...base.limits, maxYawRate: cfg.locomotion.policies.run.limits.maxYawRate, maxYawAcceleration: cfg.locomotion.policies.run.limits.maxYawAcceleration } } : base;
      const policy: MotionPolicy = pl.mode === 'manual' ? { ...base, limits: cfg.locomotion.manual } : this.policyFor(pl, turning);
      // Stato locomotorio: andatura dalla velocità richiesta (camminata ≤ 4 km/h in ogni direzione, corsa
      // solo dopo il ri-orientamento), poi l'integratore generico con i limiti risultanti.
      const ref = pl.motion.reference;
      const vRef = pl.motion.velocity;
      const flight = this.leapMotion(pl, phase);
      // Nella piegata della schiacciata il bacino arriva con la velocità della rincorsa: niente andatura.
      const plant = !flight && phase === 'takeoff' && attack !== null;
      const shaped = flight ?? (plant ? { intent, limits: cfg.locomotion.policies.run.limits } : pl.locomotion.plan(intent, policy, ref, Math.hypot(vRef.vx, vRef.vy)));
      const motion: MotionOutput = pl.motion.update(e.tick, poses[i], shaped.intent, shaped.limits, cfg.dt);
      pl.actuate(outs[i].command.jointTargets);
      e.applyActuation({ tick: outs[i].command.tick, jointTargets: pl.root.commands(motion, frames[i].sway) });
    });

    // Il piano del bagher collide con il pallone solo mentre il ricevitore ha le mani giunte sotto la palla.
    team.forEach((_, i) => e.setPlatform(!lost && (phases[i] === 'crouch' || phases[i] === 'strike' || phases[i] === 'impact'), i));

    // La presa si attiva solo su contatto reale rilevato dal solver e resta solo in contact/push;
    // è esclusiva (un solo vincolo attivo, solo per chi gestisce la palla).
    team.forEach((_, i) => {
      const want = outs[i].grip && ((n === 1 ? e.gripActive : e.gripActiveFor(i)) || handBall[i]);
      if (!want) e.setGrip(false, i);
      else if (!e.setGrip(true, i)) this.gripRefusals++;
    });
    const holder = e.gripHolder;
    const holderPhase = holder >= 0 ? phases[holder] : handler >= 0 ? phases[handler] : null;
    // Assistenza orizzontale solo con presa attiva in contact/push; altrimenti forza esterna nulla.
    const assist =
      holder >= 0 && (phases[holder] === 'contact' || phases[holder] === 'push') ? outs[holder].horizontalAssist : { x: 0, y: 0, z: 0 };
    e.setBallExternalForce({ x: assist.x + environment.x, y: assist.y + environment.y, z: assist.z + environment.z });
    const assistMag = Math.hypot(assist.x, assist.y);
    if (this.cycle && !this.cycle.inFlight) this.cycle.assistImpulse += assistMag * cfg.dt;
    const external = e.ballExternalForce();
    if ((e.gripActive || external.x - environment.x || external.y - environment.y || external.z - environment.z) && !(holderPhase === 'contact' || holderPhase === 'push')) {
      this.flightAssistViolations++;
      if (lost || (n === 1 && holderPhase === 'recover')) this.lostBallForceViolations++;
    }
    // Dopo il rilascio il contatto mani-pallone torna attivo appena le superfici sono separate
    // (o al più dopo 20 ms), così la compenetrazione residua non aggiunge spinta.
    if (this.strikeHold > 0) this.strikeHold--;
    if (!e.gripActive && e.handContactSuspended && this.strikeHold === 0) {
      this.suspendedTicks++;
      if (e.handBallClearance() > 0.005 || this.suspendedTicks > 10) {
        e.restoreHandContact();
        this.suspendedTicks = 0;
      }
    }
    // Palloni persi già passati al deposito: moto libero con la sola resistenza dell'aria.
    e.applyGroundBallDrag(cfg.ball.airDensity, cfg.ball.dragCoefficient, cfg.ball.radius);
    const gripBy = e.gripHolder;
    const gripThisTick = gripBy >= 0;
    const preBad = e.findNonFinite();
    const warnBefore = e.instabilityWarnings().count;
    if (!preBad) e.step();

    // Limite di forza della presa, misurato dall'accelerazione calcolata dal solver.
    const fBall = e.ballNonGravityForce();
    const fMag = Math.hypot(fBall.x, fBall.y, fBall.z);
    team.forEach((pl, i) => {
      const mine = gripBy === i;
      // Disturbo orizzontale del vincolo di presa (forza non gravitazionale meno l'assistenza applicata).
      pl.graspDisturbance = mine ? { x: fBall.x - assist.x, y: fBall.y - assist.y, z: 0 } : { x: 0, y: 0, z: 0 };
      // Carico delle mani per il feedforward dell'IK: forza del vincolo di presa e dei contatti sul pallone.
      if (pl.armSolver) {
        pl.armSolver.gripLoad = mine || handBall[i] ? { x: fBall.x - assist.x, y: fBall.y - assist.y, z: fBall.z } : { x: 0, y: 0, z: 0 };
      }
    });
    if (gripThisTick && fMag > cfg.palleggio.params.interaction.gripForceLimit) {
      e.setGrip(false);
      e.setBallExternalForce({ x: 0, y: 0, z: 0 });
      this.gripForceLimitHits++;
      if (typeof process !== 'undefined' && process.env?.DEBUG_GRIP) console.log('gripLimit', e.tick, holderPhase, fMag.toFixed(0));
    }
    const catcher = handBall.findIndex(Boolean);
    this.trackCycle(phases, catcher, gripThisTick, fMag, p, v, axes, poses, handler, lost);
    for (const pl of team) this.telemetry.countStates(pl.paths);

    const warn = e.instabilityWarnings();
    const bad =
      preBad ??
      e.findNonFinite() ??
      (warn.count > warnBefore ? `avviso MuJoCo "${warn.text}" (stato azzerato dal solver)` : null);
    if (bad) {
      e.setGrip(false);
      e.setBallExternalForce({ x: 0, y: 0, z: 0 });
      this.sendAll({ type: 'DIVERGED', message: `Valore non finito nel solver: ${bad} (tick ${e.tick})` });
    }
    const c = this.cycle;
    const contactDuration =
      c && c.firstContactTick >= 0 && !c.inFlight ? (c.lastContactTick - c.firstContactTick + 1) * cfg.dt : 0;
    const s = this.sel;
    const si = this.selected;
    const axisRef = n === 1 ? axes[0] : (axes[interceptNow] ?? axes[si]);
    const out = s.motion.output;
    this.telemetry.record({
      tick: e.tick,
      time: e.time,
      ballZ: p.z,
      ballVz: v.z,
      horizontalError: Math.hypot(p.x - axisRef.x, p.y - axisRef.y),
      handBallContacts: contacts.handBallCount,
      contactDuration,
      phase: phases[si],
      state: this.state,
      locomotion: s.regionState.locomotion,
      gait: s.locomotion.mode,
      requestedSpeed: s.locomotion.lastPlan?.requestedSpeed ?? 0,
      stanceClamp: s.locomotion.frame?.stanceClamp ?? 0,
      ball: s.regionState.ball,
      feet: s.feet,
      targetZ: this.targetZ,
      grip: gripThisTick,
      assistForce: assistMag,
      handForce: gripThisTick || contacts.handBall ? fMag : 0,
      bodyX: poses[si].x,
      bodyY: poses[si].y,
      bodyYaw: poses[si].yaw,
      bodySpeed: out ? Math.hypot(out.twist.vx, out.twist.vy) : 0,
      posture: s.posture,
      intercept: s.interceptPlan?.status ?? null,
      ballGeneration: this.generation,
      ...(n > 1 ? { player: s.id, interceptor: this.interceptorId, thrower: this.throwerId } : {}),
    });
    this.finishTickTiming(t0);
    return this.state === 'running';
  }

  /** Primo contatto di un fondamentale: ruoli, bersaglio del rilancio e impatti assistiti. Restituisce la velocità del pallone. */
  protected handleContact(pl: Player, technique: Technique, p: Vec3, v: Vec3): Vec3 {
    const team = this.team;
    const n = team.length;
    const e = this.engineRef;
    this.techniqueCounts[technique]++;
    let pending = technique === 'bagher' ? this.pendingDestination : null;
    this.lowRise = technique !== 'palleggio';
    this.passes++;
    this.throwerBeforeDig = this.throwerId;
    this.throwerId = pl.id;
    if (technique === 'schiacciata') {
      const target = this.attack?.plan.target ?? null;
      this.strikeSpike(pl, p);
      v = e.ballVelocity();
      // Il colpo è partito: resta solo il difensore, che da qui segue il pallone reale.
      pl.technique = 'palleggio';
      pl.controller.spikePlan = null;
      this.attack = null;
      this.setUp = null;
      this.choice = null;
      this.flightDraw = null;
      this.flightSetDraw = null;
      const d = this.defence;
      if (d) {
        d.player = this.closestDefender(p, v);
        d.struck = true;
        this.choice = { technique: 'bagher', reception: 'spikeDefence', probability: 1, draw: 0, player: d.player };
        this.interceptorId = d.player;
        this.recordBallEvent('technique', 'spikeDefence', { player: d.player, technique: 'bagher', probability: 1 });
      }
      this.destinationId = target;
      if (target !== null) this.passesToOthers++;
      this.recordBallEvent('pass', undefined, { thrower: pl.id, destination: target ?? undefined });
      return v;
    }
    if (technique === 'bagher' && this.defence?.player === pl.id && this.defence.struck) {
      // La difesa smorza la schiacciata: stessa legge assistita, verso il posto del destinatario estratto,
      // così chi si era avvicinato torna al proprio.
      // A un compagno che non ha difeso (meglio se neppure ha schiacciato): i due difensori possono rientrare.
      const free = team.filter((q) => !this.defence!.spots.has(q.id));
      const others = free.filter((q) => q.id !== this.throwerBeforeDig);
      pending = n > 1 ? pickDestination((others.length ? others : free.length ? free : team).map((q) => q.id), this.rng) : pl.id;
      const k = team.findIndex((q) => q.id === pending);
      pl.controller.throwTarget =
        n > 1 ? slotIdealPoint(this.formation[k], this.idealOffset) : bodyPointToWorld(pl.root.measuredPose(), this.idealOffset);
      e.strikeBall(pl.controller.digVelocity(p));
      this.strikeHold = STRIKE_HOLD_TICKS;
      v = e.ballVelocity();
      this.assistedImpacts++;
      this.recordBallEvent('dig', undefined, { player: pl.id });
    }
    this.releaseDefence();
    this.setUp = technique === 'bagher' ? this.nextSetUp : null;
    this.nextSetUp = null;
    this.clearChoice();
    if (n > 1 || technique === 'palleggio') {
      // In bagher il destinatario (ed eventuale alzata) è già deciso: il piano è orientato verso di lui.
      let dest = pending ?? (n > 1 ? pickDestination(team.map((q) => q.id), this.rng) : pl.id);
      const k = () => team.findIndex((q) => q.id === dest);
      if (technique === 'palleggio') {
        pl.controller.throwTarget = n > 1 ? slotIdealPoint(this.formation[k()], this.idealOffset) : null;
        dest = this.planSetUp(pl, dest);
        this.setUp = this.nextSetUp;
        this.nextSetUp = null;
      }
      this.destinationId = dest;
      if (n > 1) {
        if (dest !== pl.id) this.passesToOthers++;
        this.recordBallEvent('pass', undefined, { thrower: pl.id, destination: dest });
      }
    }
    return v;
  }

  // --- Punti di estensione della partita: nell'allenamento non cambiano nulla ----------------------

  /** Regole e percezione, prima delle decisioni del tick. */
  protected observePlay(_contacts: ContactObservation, _p: Vec3, _v: Vec3): void {}

  /** Forza dell'ambiente sul pallone (rete) [N]. */
  protected environmentForce(_p: Vec3, _v: Vec3): Vec3 {
    return { x: 0, y: 0, z: 0 };
  }

  protected observedTimeToCatch(_pl: Player, time: number): number {
    return time;
  }

  protected lowPlayNow(lowPlay: boolean): boolean {
    return lowPlay;
  }

  protected standsDown(pl: Player, i: number, interceptor: number, handler: number): boolean {
    return i !== interceptor && i !== handler && !this.defence?.spots.has(pl.id);
  }

  protected respawnReady(): boolean {
    return true;
  }

  /** Moto imposto dal ruolo tattico, al posto di inseguimento e formazione. */
  protected orient(_pl: Player, intent: MotionIntent): MotionIntent {
    return intent;
  }

  protected roleMotion(_pl: Player, _i: number, _phase: JugglePhase): { intent: MotionIntent; run: boolean } | null {
    return null;
  }

  protected policyFor(_pl: Player, policy: MotionPolicy): MotionPolicy {
    return policy;
  }

  protected finishTickTiming(t0: number): void {
    this.telemetry.tickDurationsMs.push(now() - t0);
  }

  /**
   * Metriche del ciclo «contatto → volo → contatto successivo» (di chiunque). Nella modalità singola
   * lanciatore, ricevitore e uomo che gestisce la palla coincidono.
   */
  protected trackCycle(
    phases: JugglePhase[],
    catcher: number,
    grip: boolean,
    handForce: number,
    p: Vec3,
    v: Vec3,
    axes: { x: number; y: number }[],
    poses: PlanarPose[],
    handler: number,
    lost: boolean,
  ): void {
    const tick = this.engineRef.tick;
    const team = this.team;
    const n = team.length;
    if (lost || (n === 1 && phases[0] === 'recover')) return; // palla persa: ciclo già chiuso, nessuna metrica fino alla nuova palla
    const handBall = catcher >= 0;
    if (handBall && (!this.cycle || this.cycle.inFlight)) {
      // Nuovo contatto: chiude il volo precedente (con apice e precisione dell'inseguimento) e apre un nuovo ciclo.
      const ax = axes[catcher];
      if (this.cycle?.inFlight) this.closeCycle(tick, false, Math.hypot(p.x - ax.x, p.y - ax.y), poses[catcher], team[catcher].id);
      const who = team[catcher];
      this.cycle = {
        firstContactTick: tick,
        lastContactTick: tick,
        gripTicks: 0,
        peakHandForce: 0,
        assistImpulse: 0,
        releaseSpeed: 0,
        releaseHeight: 0,
        apex: -Infinity,
        flightAssistTicks: 0,
        inFlight: false,
        target: who.controller.zTarget,
        restReached: false,
        minPalmZ: Infinity,
        readyAt: NaN,
        drift: { x: 0, y: 0 },
        forcedDrift: false,
        technique: isBagherPhase(phases[catcher]) ? 'bagher' : isSpikePhase(phases[catcher]) ? 'schiacciata' : 'palleggio',
        recenter: { x: 0, y: 0 },
        releaseVelocityXY: { x: 0, y: 0 },
        bodyAtRelease: { x: poses[catcher].x, y: poses[catcher].y },
        generation: this.generation,
        ...(n > 1 ? { thrower: who.id, destination: this.destinationId } : {}),
      };
    }
    const c = this.cycle;
    if (!c) return;
    const throwerIdx = n === 1 ? 0 : team.findIndex((pl) => pl.id === c.thrower);
    const thrower = throwerIdx >= 0 ? team[throwerIdx] : null;
    // Lanciatore tolto durante la gestione: il pallone è libero, il ciclo prosegue come volo.
    const throwerPhase: JugglePhase = thrower ? phases[throwerIdx] : 'rest';
    if (!c.inFlight) {
      if (handBall || grip) {
        c.lastContactTick = tick;
        c.peakHandForce = Math.max(c.peakHandForce, handForce);
      }
      if (grip) c.gripTicks++;
      const plan = thrower?.controller.currentThrow;
      if (plan) {
        c.drift = { ...plan.drift };
        c.forcedDrift = plan.forced;
        c.recenter = { x: plan.vxr - plan.drift.x, y: plan.vyr - plan.drift.y };
      }
      if (isFreePhase(throwerPhase) && (n === 1 || handler < 0 || handler !== throwerIdx)) {
        c.inFlight = true;
        c.releaseSpeed = v.z;
        c.releaseHeight = p.z;
        c.releaseVelocityXY = { x: v.x, y: v.y };
        c.bodyAtRelease = thrower ? { x: poses[throwerIdx].x, y: poses[throwerIdx].y } : c.bodyAtRelease;
        if (n > 1) c.bodiesAtRelease = Object.fromEntries(team.map((pl, i) => [pl.id, { x: poses[i].x, y: poses[i].y }]));
        this.lastDrift = { ...c.drift };
      }
    } else {
      c.apex = Math.max(c.apex, p.z);
      if (grip) c.flightAssistTicks++;
      if (throwerPhase === 'rest') c.restReached = true;
      const ri = n === 1 ? 0 : team.findIndex((pl) => pl.id === this.interceptorId);
      // Preparazione al contatto avviata: caricamento del salto (mani in salita) o, senza salto, posa pronta.
      if (ri >= 0 && (phases[ri] === 'load' || phases[ri] === 'crouch' || phases[ri] === 'anticipate') && Number.isNaN(c.readyAt)) c.readyAt = this.engineRef.time;
      if (thrower) for (const s of thrower.palmSites) c.minPalmZ = Math.min(c.minPalmZ, this.engineRef.sitePosition(s).z);
    }
  }

  protected closeCycle(endTick: number, lost: boolean, horizontalError?: number, pose?: PlanarPose, receiver?: number): void {
    const c = this.cycle;
    if (!c || !Number.isFinite(c.apex)) return;
    const dt = this.config.dt;
    const e = this.engineRef;
    const n = this.team.length;
    const ref = n === 1 ? this.team[0] : (this.byId(this.interceptorId) ?? this.byId(c.thrower ?? null) ?? this.team[0]);
    const body = pose ?? ref.root.measuredPose();
    const ball = e.ballPosition();
    const axis = ref.controller.axis;
    const start = n > 1 && receiver !== undefined ? (c.bodiesAtRelease?.[receiver] ?? c.bodyAtRelease) : c.bodyAtRelease;
    if (n > 1 && !lost && receiver !== undefined && c.thrower !== undefined) {
      if (receiver === c.destination) this.receivedByDestination++;
      this.receptions.push({ thrower: c.thrower, destination: c.destination ?? null, receiver, tick: endTick });
    }
    this.lastCycle = this.telemetry.closeCycle({
      target: c.target,
      apex: c.apex,
      apexError: c.apex - c.target,
      contactDuration: (c.lastContactTick - c.firstContactTick + 1) * dt,
      gripDuration: c.gripTicks * dt,
      assistImpulse: c.assistImpulse,
      peakHandForce: c.peakHandForce,
      horizontalError: horizontalError ?? Math.hypot(ball.x - axis.x, ball.y - axis.y),
      assisted: c.gripTicks > 0,
      releaseSpeed: c.releaseSpeed,
      releaseHeight: c.releaseHeight,
      flightAssistTicks: c.flightAssistTicks,
      restReached: c.restReached,
      minPalmZ: c.minPalmZ,
      // Il contatto successivo avviene in questo tick: anticipo della posa di ricezione.
      readyLead: Number.isNaN(c.readyAt) ? 0 : this.engineRef.time - c.readyAt,
      drift: c.drift,
      forcedDrift: c.forcedDrift,
      technique: c.technique,
      releaseVelocityXY: c.releaseVelocityXY,
      effectiveDrift: { x: c.releaseVelocityXY.x - c.recenter.x, y: c.releaseVelocityXY.y - c.recenter.y },
      bodyTravel: Math.hypot(body.x - start.x, body.y - start.y),
      lost,
      generation: c.generation,
      startTick: c.firstContactTick,
      endTick,
      ...(n > 1 ? { thrower: c.thrower, destination: c.destination ?? null, receiver: lost ? null : (receiver ?? null) } : {}),
    });
  }

  status(): SimulationStatus {
    const s = this.sel;
    const snap = s.actor.getSnapshot();
    const app = this.actor.getSnapshot();
    const c = this.cycle;
    const e = this.engineRef;
    const n = this.team.length;
    // In pausa si mostrano le fasi conservate dalla history (riprese con «Riprendi»).
    const value = this.state === 'paused' ? pathsToValue(s.pausedPaths) : snap.value;
    const bodyOf = (name: string) => {
      try {
        return e.bodyAthlete[e.bodyId(name)];
      } catch {
        return -1;
      }
    };
    const self = this.lastContacts.filter((x) => isSelfContact(x) && (n === 1 || (bodyOf(x.bodyA) === s.index && bodyOf(x.bodyB) === s.index)));
    const slots = this.formation;
    const holder = e.gripHolder >= 0 ? e.gripHolder : this.handlerIndex();
    return {
      state: this.state,
      phase: jugglePhase(value),
      ballPhase: ballPhase(value),
      locomotion: locomotionPhase(value),
      activePaths: activePaths(snap.value),
      historyPaths: this.state === 'paused' ? [...s.pausedPaths] : [],
      recentTransitions: this.telemetry.transitions.lastN(10),
      feet: s.feet,
      timeToCatch: s.technique === 'bagher' && s.controller.bagherPlan ? s.controller.bagherPlan.time - e.time : this.timeToCatch,
      nominalTargetZ: this.nominalTargetZ,
      tick: e.tick,
      time: e.time,
      ballZ: e.ballPosition().z,
      targetZ: this.targetZ,
      headReferenceZ: this.headReferenceZ,
      headZ: e.headTop(s.index).z,
      lastCycle: this.lastCycle,
      currentContactMs: c && !c.inFlight ? (c.lastContactTick - c.firstContactTick + 1) * this.config.dt * 1000 : 0,
      gripActive: e.gripActive,
      cycles: this.telemetry.cycles.size,
      fault: app.context.fault,
      error: app.context.errorMessage,
      gaze: s.controller.gazeFeasible === null ? 'off' : s.controller.gazeFeasible ? 'ok' : 'limit',
      selfContacts: self.length,
      selfPenetration: self.reduce((w, x) => Math.max(w, -(x.distance ?? 0)), 0),
      body: {
        ...s.root.measuredPose(),
        speed: Math.hypot(s.motion.velocity.vx, s.motion.velocity.vy),
        yawRate: s.motion.velocity.wz,
        posture: s.posture,
        mode: s.mode,
        gait: s.locomotion.mode,
        requestedSpeed: s.locomotion.lastPlan?.requestedSpeed ?? 0,
        runRequested: s.locomotion.lastPlan?.run ?? false,
        aligned: s.locomotion.lastPlan?.aligned ?? false,
      },
      idealPoint: this.idealPointOf(s),
      intercept: s.interceptPlan?.status ?? null,
      catchPoint: s.interceptPlan?.catchPoint ?? null,
      bodyTarget: s.interceptPlan?.bodyTarget ?? null,
      recovery: recoveryPhase(value),
      ballGeneration: this.generation,
      losses: n === 1 ? app.context.losses : this.lossCounts.missed + this.lossCounts.floor + this.lossCounts.contactTimeout,
      respawns: n === 1 ? app.context.respawns : this.generation - 1,
      groundBalls: e.groundBalls().length,
      lastDrift: this.lastDrift,
      forcedThrowsPending: this.team.reduce((k, pl) => k + pl.controller.pendingForcedThrows, 0),
      playerCount: n,
      formationRadius: formationRadius(n),
      selectedPlayer: s.id,
      interceptor: n === 1 ? 1 : this.interceptorId,
      destination: n === 1 ? 1 : this.destinationId,
      thrower: this.throwerId,
      holder: holder >= 0 ? this.team[holder].id : null,
      landingPoint: this.landing,
      passes: this.passes,
      passesToOthers: this.passesToOthers,
      receivedByDestination: this.receivedByDestination,
      techniqueMode: this.techniqueMode,
      technique: this.choice ? { ...this.choice } : null,
      techniqueCounts: { ...this.techniqueCounts },
      lastSpike: this.spikes.at(-1) ?? null,
      hand: this.sel.hand,
      players: this.team.map((pl, i) => {
        const pose = pl.root.measuredPose();
        return {
          id: pl.id,
          hand: pl.hand,
          ...pose,
          slot: slots[i],
          slotDistance: Math.hypot(pose.x - slots[i].x, pose.y - slots[i].y),
          phase: pl.phase,
          arms: pl.regionState.arms,
          ball: pl.regionState.ball,
          intent: pl.intentKind,
          intercept: pl.interceptPlan?.status ?? null,
          selected: i === this.selected,
          interceptor: n === 1 || pl.id === this.interceptorId,
          destination: n === 1 || pl.id === this.destinationId,
          thrower: pl.id === this.throwerId,
          holder: i === holder,
        };
      }),
    };
  }

  /** Pose, posti e ruoli di tutti gli uomini (per la scena, a ogni frame: nessuna allocazione pesante). */
  teamOverlay(): {
    id: number;
    body: PlanarPose;
    slot: PlanarPose;
    selected: boolean;
    interceptor: boolean;
    destination: boolean;
    holder: boolean;
  }[] {
    const slots = this.formation;
    const holder = this.engineRef.gripHolder >= 0 ? this.engineRef.gripHolder : this.handlerIndex();
    return this.team.map((pl, i) => ({
      id: pl.id,
      body: pl.root.measuredPose(),
      slot: slots[i],
      selected: i === this.selected,
      interceptor: pl.id === this.interceptorId,
      destination: pl.id === this.destinationId,
      holder: i === holder,
    }));
  }

  /** Uomo il cui punto di ricezione guida le guide della scena: ricevitore (squadra) o selezionato. */
  get focusPlayer(): Player {
    return this.byId(this.interceptorId) ?? this.sel;
  }

  snapshot(): SimulationSnapshot {
    return this.engineRef.snapshot();
  }

  dispose(): void {
    for (const p of this.team) p.dispose();
    this.engineRef.dispose();
  }
}

/** Posa planare del root dell'atleta con prefisso `prefix` (posizione del bacino e yaw). */
function rootPose(engine: PhysicsEngine, prefix: string): PlanarPose {
  const q = engine.qpos();
  const m = engine.model;
  const adr = (n: string) => m.jnt_qposadr[engine.jointId(prefix + n)];
  const body = engine.bodyId(`${prefix}bacino`);
  const pos = m.body_pos as Float64Array;
  return { x: pos[body * 3] + q[adr('root_x')], y: pos[body * 3 + 1] + q[adr('root_y')], yaw: q[adr('root_yaw')] };
}

/**
 * Posa di comparsa di un uomo aggiunto durante l'esecuzione: sulla retta centro→posto, fuori dal
 * cerchio, alla prima distanza libera da tutti gli altri uomini; orientato verso il centro.
 */
function spawnPose(slot: PlanarPose, others: readonly PlanarPose[]): PlanarPose {
  const r = Math.hypot(slot.x, slot.y);
  const ux = r > 1e-9 ? slot.x / r : -1;
  const uy = r > 1e-9 ? slot.y / r : 0;
  let best: PlanarPose = slot;
  for (let k = 0; k < 12; k++) {
    const d = r + 1.5 + 0.75 * k;
    const cand = { x: ux * d, y: uy * d, yaw: slot.yaw };
    best = cand;
    if (others.every((o) => Math.hypot(o.x - cand.x, o.y - cand.y) >= SPAWN_CLEARANCE)) break;
  }
  return best;
}

/** Quota nominale del centro del pallone all'impatto in bagher con il piano orizzontale [m]. */
export function bagherContactHeight(config: SimulationConfig): number {
  return contactGeometry([0, 0, 1], 0, config.bagher, config.ball.radius, config.athlete.touchdownKnee).height;
}

/** Crea e avvia l'attore XState (stato iniziale `loading`), con guard espressi in tick e metri. */
export function createSimActor(config: SimulationConfig): Actor<typeof simMachine> {
  // Tempi e soglie dei guard dallo storyboard del fondamentale (adattatore verso la statechart).
  // Struttura (fase iniziale, avanzamenti nominali) dalle stesse definizioni: varianti non supportate rifiutate.
  const high = palleggioMachineParams(config.palleggio, config.dt, config.gravity);
  const low = bagherMachineParams(config.bagher, bagherContactHeight(config), config.dt);
  const actor = createActor(createSimMachine(config.palleggio, config.bagher), {
    input: {
      ...high,
      ...low,
      spikeLeads: spikeLeads(SPIKE),
      durationTicks: {
        ...high.durationTicks,
        ...low.durationTicks,
        ...Object.fromEntries(Object.entries(SPIKE.params.timing).map(([k, x]) => [`spike.${k}`, Math.round(x / config.dt)])),
      },
      groundTicks: Math.round(config.ball.groundDwell / config.dt),
    },
  });
  actor.start();
  return actor;
}

/** Angoli di riposo delle braccia (sinistro da configurazione, destro speculare) per nome del giunto. */
export function restArmJoints(config: SimulationConfig): Record<string, number> {
  const r = config.athlete.restArm;
  const out: Record<string, number> = {};
  for (const side of ['sx', 'dx']) {
    out[`spalla_abd_${side}`] = r.abd;
    out[`spalla_flex_${side}`] = r.flex;
    out[`spalla_rot_${side}`] = r.rot;
    out[`gomito_${side}`] = r.elbow;
    out[`polso_flex_${side}`] = r.wristFlex;
    out[`polso_dev_${side}`] = r.wristDev;
  }
  return out;
}

/** Ricostruisce un valore di stato annidato dai percorsi delle foglie. */
function pathsToValue(paths: string[]): unknown {
  const root: Record<string, unknown> = {};
  for (const p of paths) {
    const parts = p.split('.');
    let node = root;
    parts.slice(0, -2).forEach((k) => (node = (node[k] ??= {}) as Record<string, unknown>));
    if (parts.length >= 2) node[parts[parts.length - 2]] = parts[parts.length - 1];
  }
  return root;
}

/**
 * Tempo balistico (solo gravità) perché il centro del pallone scenda alla quota `zc`;
 * Infinity se non la raggiunge (es. già sotto e in discesa), 0 se è già lì.
 */
export function ballisticTimeTo(z: number, vz: number, zc: number, g: number): number {
  const disc = vz * vz + 2 * g * (z - zc);
  if (disc < 0) return Infinity;
  const t = (vz + Math.sqrt(disc)) / g;
  return t >= 0 ? t : Infinity;
}

/** kv/kp per attuatore, letti dal modello compilato (gainprm[0], biasprm[2]). */
export function feedforwardRatios(engine: PhysicsEngine): FeedforwardRatios {
  const m = engine.model;
  const gain = m.actuator_gainprm as Float64Array;
  const bias = m.actuator_biasprm as Float64Array;
  const stride = gain.length / m.nu;
  const out: FeedforwardRatios = {};
  engine.actuatorNames().forEach((name, i) => {
    const kp = gain[i * stride];
    const kv = -bias[i * stride + 2];
    out[name] = kp > 0 ? kv / kp : 0;
  });
  return out;
}
