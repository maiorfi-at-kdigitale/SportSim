import type { MainModule } from '@mujoco/mujoco';
import type { Actor } from 'xstate';
import { descendingRootTime } from '../controller/intercept';
import {
  gaussian,
  spikeBodyTarget,
  spikeContactDelay,
  spikeContactPoint,
  spikeSpeed,
  varySpike,
  type SpikePlan,
  type SpikeShot,
} from '../controller/spike';
import { bagherLeads, isBagherPhase } from '../fundamentals/bagher';
import { palleggioContactHeight } from '../fundamentals/adapters';
import { palleggioJump, type PalleggioDefinition } from '../fundamentals/palleggio';
import { SPIKE, isSpikePhase, type SpikeDefinition } from '../fundamentals/spike';
import { bodyPointToWorld, minTravelTime, wrapAngle, type MotionIntent, type MotionPolicy, type PlanarPose, type PlanarVector } from '../locomotion/planarMotion';
import type { simMachine, JugglePhase } from '../machine/simMachine';
import { DEFAULT_CONFIG, type SimulationConfig } from '../model/config';
import type { ContactObservation, Vec3 } from '../physics/engine';
import {
  BALL_RADIUS,
  COURT,
  NET,
  NET_HEIGHT_CM,
  NET_TENSION,
  SIDE_PLAYERS,
  chooseAttackTarget,
  clampValue,
  facingYaw,
  insideCourt,
  launchOverNet,
  launchToApex,
  normalizeSetting,
  otherSide,
  sideOfX,
  sideSign,
  sideSlots,
  touchesAntenna,
  type Side,
} from './court';
import { ElasticNet } from './net';
import { mulberry32, type Rng } from './passing';
import type { Player } from './player';
import { bagherContactHeight, Simulation, type SimulationStatus } from './simulation';
import type { Technique } from './technique';
import { ballAt, forecastBall, type GameState } from './volley/perception';
import {
  chooseReceiver,
  chooseSetter,
  coverSpots,
  drawSetCall,
  PIPE_TAKEOFF,
  passTarget,
  planSet,
  prepareSpot,
  rankAttackers,
  SET_SPEED,
  readAttack,
  receptionTechnique,
  teamPhase,
  type Action,
  type SetCall,
  type SetDecision,
} from './volley/tactics';

export const MATCH_SEED = 20261231;
const CALL_SEED_OFFSET = 7;

/** `body`: tocco involontario di una parte del corpo. */
export type HitKind = 'bagher' | 'palleggio' | 'spike' | 'body';
export type PointReason = 'in' | 'out' | 'antenna' | 'outsideAntennas' | 'underNet' | 'netTouch' | 'doubleTouch' | 'fourTouches';

export interface HitRecord {
  time: number;
  rally: number;
  player: number;
  side: Side;
  /** Numero del colpo nel possesso della squadra (1–3). */
  touch: number;
  kind: HitKind;
  /** Palleggio con i piedi a terra (assente o false: in salto). */
  grounded?: boolean;
  from: Vec3;
  /** Velocità del pallone alla fine del contatto: la produce l'urto nel solver. */
  velocity: Vec3;
}

export interface MatchStatus {
  players: [number, number];
  score: [number, number];
  rally: number;
  phase: 'play' | 'dead' | 'reposition';
  possession: Side | null;
  touches: number;
  lastPoint: { side: Side | null; reason: PointReason } | null;
  netHeightCm: number;
  netTension: number;
  netTouches: number;
  spikes: number;
  sets: number;
  /** Ultima chiamata fra alzatore e schiacciatore. */
  call: (SetCall & { side: Side }) | null;
}

export interface MatchOptions {
  sideA?: number;
  sideB?: number;
  seed?: number;
  netHeightCm?: number;
  netTension?: number;
  handSeed?: number;
}

/** Il pallone che l'uomo sta per giocare: quale azione, con quale fondamentale, quando e dove. */
interface Play {
  player: number;
  side: Side;
  touch: number;
  action: 'receive' | 'set' | 'attack' | 'freeBall';
  technique: Technique;
  time: number;
  spot: PlanarPose;
}

/** Azione di squadra in corso: chi alza, chi attacca e l'alzata decisa. */
interface Combination {
  side: Side;
  setter: number;
  attacker: number | null;
  set: SetDecision | null;
  call: SetCall | null;
  /** L'alzata ha lasciato le mani: l'attacco segue il pallone reale. */
  released: boolean;
}

/** Corsa per difendere, coprire e inseguire. La rincorsa della schiacciata resta quella dell'allenamento. */
const MATCH_RUN = { maxSpeed: 5.5, maxAcceleration: 11, maxDeceleration: 12, maxYawRate: 6, maxYawAcceleration: 25 };
/** Apice del passaggio all'alzatore, estratto in questo intervallo [m]. */
const PASS_APEX = { min: 5, max: 6 } as const;
/** Dal contatto del pallone con le mani al rilascio del palleggio [s]. */
const SET_HOLD = 0.12;
/** Sotto sforzo la mano resta un poco sotto la posa nominale: si mira al pallone un poco più in basso [m]. */
const HAND_SAG = 0.06;
/** Nelle alzate veloci il pallone è vicino all'apice e scende piano: lo si aspetta ancora più in basso [m]. */
const QUICK_SAG = 0.12;
const handSag = (call: SetCall | null | undefined) =>
  HAND_SAG + (call ? (QUICK_SAG * (call.speed - SET_SPEED.min)) / (SET_SPEED.max - SET_SPEED.min) : 0);
/** Oltre questo ritardo sull'istante previsto il colpo è mancato [s]. */
const MISS_WINDOW = 0.3;
/** Un contatto col corpo è un tocco involontario se entro questo tempo non diventa un fondamentale [s]. */
const BODY_GRACE = 0.05;
const DEAD_TIMEOUT = 6;
const REPOSITION_TIMEOUT = 4;
/** Il corpo non entra nel piano della rete. */
const NET_CLEARANCE = 0.45;
/** Entro questa distanza dalla rete ci si muove solo verso il posto, non verso il pallone [m]. */
const NET_GUARD = 1;
/** In volo il bacino frena avvicinandosi a questa distanza dalla rete [m], con questa costante di tempo [s]. */
const LANDING_CLEARANCE = 0.75;
const LANDING_TIME = 0.35;
/** Lo stacco non si fa più vicino di così alla rete [m]. */
const MIN_TAKEOFF = 1.15;
/** Sotto rete il bacino avanza in volo al più a questa velocità [m/s]. */
const NET_LEAP_SPEED = 0.8;
/** Posa del braccio che colpisce dopo un impatto sotto rete. */
const NET_FOLLOW = { abd: 0.25, flex: 0.9, rot: 0.2, elbow: 1.9, wristFlex: 0.3, add: 0.3 } as const;
/** Limite dello stacco di una pipe, poco dietro la linea d'attacco [m], e costante della frenata [s]. */
const PIPE_LINE = COURT.attackLine + 0.05;
const PIPE_BRAKE = 0.3;
/** Tiri cercati in schiacciata: profondità, margine laterale, angolo dalla fronte e franco sul nastro. */
const SPIKE_SHAPE = { minDepth: 3, sideMargin: 1.2, maxAngle: 0.7, margin: 0.25 } as const;
/** Quota dello scarto di esecuzione dell'allenamento applicata al colpo mirato. */
const AIM_SPREAD = 0.3;
/** Quote nominali di impatto e di rilascio per la stima di chi si prepara [m]. */
const NOMINAL_CONTACT = 3.15;
const NOMINAL_RELEASE = 2.3;
/** Oltre questo angolo dalla linea di rincorsa si dovrebbe camminare: prima ci si allinea di corsa [rad]. */
const OFF_LINE = 0.6;
/** Oltre questa distanza dall'inizio della rincorsa ci si va di corsa [m], se resta questo margine [s]. */
const POSITION_RADIUS = 0.8;
const POSITION_MARGIN = 0.3;
/** Segmenti controllati per il fallo di rete, con il loro ingombro [m]. */
const NET_PARTS: readonly (readonly [string, number])[] = [
  ['testa', 0.1],
  ['tronco', 0.12],
  ['bacino', 0.12],
  ['avambraccio_sx', 0.04],
  ['avambraccio_dx', 0.04],
  ['mano_sx', 0.05],
  ['mano_dx', 0.05],
];
const GESTURE: readonly (JugglePhase | null)[] = ['contact', 'push', 'impact', 'hit'];

const sizes = (o: MatchOptions) => ({
  a: normalizeSetting(o.sideA, SIDE_PLAYERS, SIDE_PLAYERS.default),
  b: normalizeSetting(o.sideB, SIDE_PLAYERS, SIDE_PLAYERS.default),
});

/**
 * Partita di pallavolo. Fondamentali, statechart, contatti e anticipi sono quelli di `Simulation`
 * (allenamento): qui ci sono solo le regole, la rete e le decisioni di gioco (`./volley`), cioè chi
 * gioca il pallone, con quale azione, verso dove, e dove stanno gli altri.
 */
export class MatchSimulation extends Simulation {
  readonly net = new ElasticNet();
  readonly hits: HitRecord[] = [];
  /** Colpi previsti e non riusciti (diagnostica). */
  readonly misses: { rally: number; player: number; action: Play['action']; distance: number; phase: JugglePhase | null }[] = [];
  readonly points: { rally: number; side: Side | null; reason: PointReason; at: Vec3 }[] = [];
  /** Alzate decise: apice, distanza davanti allo schiacciatore e contatto previsto (diagnostica). */
  readonly setPlans: (SetDecision & { rally: number; side: Side; attacker: number })[] = [];
  /** Uomini che hanno toccato la rete (diagnostica). */
  readonly netFaults: number[] = [];
  /** Azione corrente di ogni uomo, nei termini del gioco. */
  readonly actions = new Map<number, Action>();
  score: [number, number] = [0, 0];
  rally = 1;
  netTouches = 0;
  private sizeA = 0;
  private seed = MATCH_SEED;
  private ready = false;
  private matchRng!: Rng;
  private callRng!: Rng;
  private lastCall: MatchStatus['call'] = null;
  /** Dove si trova ogni compagno dello schiacciatore da quando non ha più da giocare il pallone: resta lì. */
  private readonly held = new Map<number, PlanarPose>();
  /** Lo schiacciatore sta raggiungendo l'inizio della rincorsa. */
  private positioning: number | null = null;
  private slots?: PlanarPose[];
  private matchPhase: MatchStatus['phase'] = 'play';
  private possession: Side | null = null;
  private touches = 0;
  private lastToucher: number | null = null;
  private lastSide: Side | null = null;
  private play: Play | null = null;
  private combo: Combination | null = null;
  /** Uomo che ha il pallone fra le mani (o sul piano) e colpo da completare al distacco. */
  private handling: { player: Player; hit: HitRecord } | null = null;
  private pendingBody: { player: Player; at: number; p: Vec3; v: Vec3 } | null = null;
  private wasInNet = false;
  /** Istante in cui lo schiacciatore corrente ha cominciato lo stacco. */
  private takeoffAt: { player: number; time: number } | null = null;
  private previousBall: Vec3 = { x: 0, y: 0, z: 0 };
  private phaseSince = 0;
  private lastEventTime = 0;
  private needsPlan = true;

  constructor(mj: MainModule, baseXml: string, config: SimulationConfig = DEFAULT_CONFIG, actor?: Actor<typeof simMachine>, options: MatchOptions = {}) {
    const n = sizes(options);
    super(mj, baseXml, config, actor, { totalPlayers: n.a + n.b, handSeed: options.handSeed });
    this.sizeA = n.a;
    this.seed = options.seed ?? MATCH_SEED;
    this.ready = true;
    this.setNet({ heightCm: options.netHeightCm, tension: options.netTension });
    this.resetMatch();
  }

  get sidePlayers(): [number, number] {
    return [this.sizeA, this.team.length - this.sizeA];
  }

  sideOf(id: number): Side {
    return id <= this.sizeA ? 0 : 1;
  }

  setNet(options: { heightCm?: unknown; tension?: unknown }): void {
    this.net.height = normalizeSetting(options.heightCm, NET_HEIGHT_CM, Math.round(this.net.height * 100)) / 100;
    this.net.tension = normalizeSetting(options.tension, NET_TENSION, this.net.tension);
  }

  /** Il numero di uomini di una partita è fisso: per cambiarlo si crea una nuova partita. */
  override setPlayerCount(): number {
    return this.team.length;
  }

  override get formation(): PlanarPose[] {
    return this.slots ?? super.formation;
  }

  protected override resetPhysics(): void {
    super.resetPhysics();
    if (this.ready) this.resetMatch();
  }

  private resetMatch(): void {
    this.matchRng = mulberry32(this.seed);
    this.callRng = mulberry32(this.seed + CALL_SEED_OFFSET);
    this.lastCall = null;
    this.drawFormation();
    this.net.reset();
    this.score = [0, 0];
    this.rally = 1;
    this.netTouches = 0;
    this.hits.length = 0;
    this.misses.length = 0;
    this.points.length = 0;
    this.setPlans.length = 0;
    this.netFaults.length = 0;
    const serve = this.drawServe();
    const e = this.engineRef;
    e.reset(serve.from.z, serve.from.x, serve.from.y, this.placementJoints(this.team, this.formation));
    for (const p of this.team) p.resetState();
    e.strikeBall(serve.velocity);
    this.startRally(serve.from);
  }

  private drawFormation(): void {
    const [a, b] = this.sidePlayers;
    this.slots = [...sideSlots(a, 0), ...sideSlots(b, 1)];
  }

  /** Lancio del sistema: pallone alto sopra il punto di ricezione di un uomo estratto. */
  private drawServe(): { from: Vec3; velocity: Vec3 } {
    // Prima la squadra, poi l'uomo: anche chi è in inferiorità numerica riceve la metà dei lanci.
    const side: Side = this.matchRng() < 0.5 ? 0 : 1;
    const mates = this.teamOf(side);
    const i = mates[Math.min(mates.length - 1, Math.floor(this.matchRng() * mates.length))].index;
    const at = bodyPointToWorld(this.formation[i], this.idealOffset);
    const s = sideSign(side);
    const g = this.config.gravity;
    const to = { x: s * Math.max(0.8, s * at.x + 0.3 * gaussian(this.matchRng)), y: at.y + 0.3 * gaussian(this.matchRng) };
    // Da quasi verticale a tesa: il pallone parte verso la rete rispetto a chi lo riceverà.
    const run = Math.min(s * to.x - 0.3, 7 * this.matchRng());
    const from = { x: to.x - s * run, y: to.y, z: 5 };
    const time = (3 + Math.sqrt(9 + 2 * g * (from.z - 1.5))) / g;
    return { from, velocity: { x: (s * run) / time, y: 0, z: 3 } };
  }

  private startRally(from: Vec3): void {
    this.matchPhase = 'play';
    this.possession = sideOfX(from.x);
    this.touches = 0;
    this.lastToucher = null;
    this.lastSide = null;
    this.play = null;
    this.combo = null;
    this.held.clear();
    this.handling = null;
    this.pendingBody = null;
    this.takeoffAt = null;
    this.needsPlan = true;
    this.previousBall = { ...from };
    this.lastEventTime = this.engineRef.time;
    this.interceptorId = null;
    this.destinationId = null;
    this.throwerId = null;
    this.actions.clear();
  }

  private byIndex(id: number): Player {
    return this.team[id - 1];
  }

  private teamOf(side: Side): Player[] {
    return this.team.filter((p) => this.sideOf(p.id) === side);
  }

  private clampSide(pose: PlanarPose, side: Side): PlanarPose {
    const s = sideSign(side);
    return { ...pose, x: s * Math.max(NET_CLEARANCE, s * pose.x) };
  }

  /** Lo stato di gioco come lo vede un giocatore. */
  gameState(p: Vec3 = this.engineRef.ballPosition(), v: Vec3 = this.engineRef.ballVelocity()): GameState {
    const ball = forecastBall(p, v, this.net.height, this.config.gravity);
    // Un'alzata sotto rete, se non colpita, cadrebbe di là: finché è chiamata resta di chi attacca.
    if (this.attack && this.sideOf(this.attack.spiker) === sideOfX(p.x)) ball.side = sideOfX(p.x);
    return {
      time: this.engineRef.time,
      ball,
      players: this.team.map((pl) => ({
        id: pl.id,
        side: this.sideOf(pl.id),
        x: pl.motion.reference.x,
        y: pl.motion.reference.y,
        vx: pl.motion.velocity.vx,
        vy: pl.motion.velocity.vy,
        airborne: pl.controller.airborne,
      })),
      possession: this.possession,
      touches: this.touches,
      lastToucher: this.lastToucher,
      netHeight: this.net.height,
    };
  }

  // --- Decisioni -----------------------------------------------------------------------------------

  /** Decide chi gioca il pallone in volo, come e verso dove. */
  private decide(p: Vec3, v: Vec3): void {
    const state = this.gameState(p, v);
    const { ball } = state;
    const side = ball.side;
    const touch = side === this.possession ? this.touches + 1 : 1;
    const previous = this.play;
    this.play = null;
    if (this.combo && this.combo.side !== side) this.combo = null;
    if (this.attack && this.sideOf(this.attack.spiker) !== side) this.clearAttack();
    if (this.defence?.struck) this.playDefence(p, v);
    else if (this.attack && touch === 3) {
      const a = this.attack;
      this.play = { player: a.spiker, side, touch, action: 'attack', technique: 'schiacciata', time: a.plan.time, spot: spikeBodyTarget(a.plan.contact, a.plan.yaw, this.spikeOffset(this.byIndex(a.spiker), a.plan.def)) };
    } else if (touch <= 3 && !this.leaveOut(state)) this.playBall(state, p, v, side, touch);
    const before = previous && previous.player !== this.play?.player ? this.byIndex(previous.player) : null;
    if (before && before.id !== this.attack?.spiker && !this.defence?.spots.has(before.id)) this.release(before);
  }

  /** «Fuori!»: il pallone avversario che cadrebbe oltre le linee si lascia cadere. */
  private leaveOut(state: GameState): boolean {
    const { landing, side } = state.ball;
    const theirs = this.lastSide !== null && this.lastSide !== side;
    return theirs && (Math.abs(landing.x) > COURT.halfLength + 0.4 || Math.abs(landing.y) > COURT.halfWidth + 0.4);
  }

  private spikeOffset(pl: Player, def: SpikeDefinition): PlanarVector {
    return spikeContactPoint(def, this.config.athlete.touchdownKnee, this.config.gravity, pl.hand).offset;
  }

  private playBall(state: GameState, p: Vec3, v: Vec3, side: Side, touch: number): void {
    const cfg = this.config;
    const g = cfg.gravity;
    const toNet = side === 0 ? 0 : Math.PI;
    const mates = this.teamOf(side);
    const combo = this.combo;
    const setting = touch === 2 && mates.length >= 2;
    const designated = setting ? combo?.setter : null;
    const high = state.ball.apex.z;
    let technique: 'bagher' | 'palleggio' = setting ? (high > 2.4 ? 'palleggio' : 'bagher') : receptionTechnique(state);
    const grounded = high < palleggioContactHeight(cfg.palleggio, g) + 0.5;
    const height = (kind: 'bagher' | 'palleggio', pl: Player) => {
      if (kind === 'bagher') return bagherContactHeight(cfg);
      pl.controller.groundedSet = grounded;
      return palleggioContactHeight(pl.controller.nextGesture, g);
    };
    const probeHeight = height(technique, mates[0]);
    let at = ballAt(p, v, probeHeight, g);
    if (!at || sideOfX(at.x) !== side) {
      technique = 'bagher';
      at = ballAt(p, v, bagherContactHeight(cfg), g);
    }
    if (!at) return;
    const view = chooseReceiver(state, side, at, at.time, MATCH_RUN, designated);
    if (!view) return;
    const pl = this.byIndex(view.id);
    const contactHeight = height(technique, pl);
    at = ballAt(p, v, contactHeight, g) ?? at;
    const from = Math.hypot(v.x, v.y) > 1.5 ? Math.atan2(-v.y, -v.x) : toNet;
    // L'alzatore di ruolo alza spalle alla rete; chiunque altro guarda da dove arriva il pallone.
    const yaw = setting && this.isSetter(pl) ? wrapAngle(toNet + Math.PI) : wrapAngle(toNet + clampValue(wrapAngle(from - toNet), -1.2, 1.2));
    pl.receptionYaw = yaw;
    let offset: PlanarVector = this.idealOffset;
    if (technique === 'bagher') {
      const probe = pl.controller.probeBagher(this.engineRef.time, p, v, yaw);
      offset = probe?.offset ?? { x: 0.4, y: 0 };
    }
    const spot = this.clampSide(spikeBodyTarget(at, yaw, offset), side);
    const action = setting ? 'set' : touch === 1 && mates.length >= 2 ? 'receive' : 'freeBall';
    const play: Play = { player: pl.id, side, touch, action, technique, time: this.engineRef.time + at.time, spot };
    this.play = play;
    const contact = { x: at.x, y: at.y, z: contactHeight };
    if (action === 'receive') this.aimPass(state, pl, side);
    else if (action === 'set') this.aimSet(state, pl, play, contact);
    else this.aimOver(pl, side, contact);
  }

  /** Ricezione: pallone alto verso l'alzatore. */
  private aimPass(state: GameState, receiver: Player, side: Side): void {
    const setter = chooseSetter(state, side, receiver.id)!;
    // Alla ricezione alzatore e schiacciatore si «dicono» che alzata fare.
    const call = (this.combo?.side === side ? this.combo.call : null) ?? this.callSet(side);
    const attacker = rankAttackers(state, side, setter, call).find((id) => id !== receiver.id) ?? null;
    this.combo = { side, setter, attacker, set: null, call, released: false };
    const view = state.players[setter - 1];
    const target = passTarget(side, view);
    const catchHeight = palleggioContactHeight(this.config.palleggio, this.config.gravity);
    receiver.controller.throwTarget = target;
    receiver.controller.throwSetUp = { apex: PASS_APEX.min + (PASS_APEX.max - PASS_APEX.min) * this.matchRng(), height: catchHeight, exact: true };
    this.destinationId = setter;
  }

  /** Alzata secondo la chiamata: lo schiacciatore si porta subito all'inizio della rincorsa. */
  private aimSet(state: GameState, setter: Player, play: Play, contact: Vec3): void {
    const side = play.side;
    const combo = (this.combo ??= { side, setter: setter.id, attacker: null, set: null, call: null, released: false });
    const call = (combo.call ??= this.callSet(side));
    combo.setter = setter.id;
    if (this.attack) return;
    const g = this.config.gravity;
    const release = { x: contact.x, y: contact.y, z: releaseHeight(setter.controller.nextGesture, g) };
    const ranked = rankAttackers(state, side, setter.id, call);
    // Chi si è preparato mentre il compagno riceveva ha la precedenza.
    if (combo.attacker !== null && ranked.includes(combo.attacker)) ranked.sort((a, b) => Number(b === combo.attacker) - Number(a === combo.attacker));
    for (const attacker of ranked) {
      const pl = this.byIndex(attacker);
      const def = this.fitLeap(pl, varySpike(SPIKE, this.styleRng), call);
      const spikeHeight = spikeContactPoint(def, this.config.athlete.touchdownKnee, g, pl.hand).height - handSag(call);
      const set = planSet(side, release, call, spikeHeight, g);
      // La rincorsa parte sull'alzata prevista, con gli stessi anticipi sull'impatto dell'allenamento.
      const built = this.buildAttack(pl, def, release, set.velocity, play.time - this.engineRef.time + SET_HOLD);
      if (!built) continue;
      built.plan.contact = set.contact;
      built.plan.time = play.time + SET_HOLD + (set.velocity.z + Math.sqrt(2 * g * (set.apex.z - spikeHeight))) / g;
      // Le mani spingono in verticale; la direzione verso la posizione chiamata si dà al distacco (`releaseSet`).
      setter.controller.throwTarget = { x: release.x, y: release.y };
      setter.controller.throwSetUp = { apex: set.apex.z, height: spikeHeight, exact: true };
      combo.attacker = attacker;
      combo.set = set;
      this.destinationId = attacker;
      this.setPlans.push({ ...set, rally: this.rally, side, attacker });
      this.commitAttack(pl, built.plan);
      this.held.clear();
      this.prepareRead(built.plan);
      return;
    }
    // Nessuno fa in tempo ad attaccare: l'alzatore manda direttamente il pallone di là.
    this.aimOver(setter, side, contact);
  }

  /**
   * Lunghezza del salto secondo la fila: la pipe stacca dietro la linea dei 3 m e vola fino al punto
   * d'impatto, sotto rete si salta quasi sul posto per non finire addosso alla rete.
   */
  private fitLeap(pl: Player, def: SpikeDefinition, call: SetCall): SpikeDefinition {
    const a = def.params.approach;
    const leaping = (leapSpeed: number): SpikeDefinition => ({ ...def, params: { ...def.params, approach: { ...a, leapSpeed } } });
    if (call.row === 'R') {
      // Sotto rete il braccio, dopo il colpo, si raccoglie al corpo invece di distendersi in avanti.
      const { through, finish } = def.params.poses;
      const tucked = leaping(Math.min(a.leapSpeed, NET_LEAP_SPEED));
      return {
        ...tucked,
        params: { ...tucked.params, poses: { ...def.params.poses, through: { ...through, hit: NET_FOLLOW }, finish: { ...finish, hit: NET_FOLLOW } } },
      };
    }
    const flight = (def.params.timing.airTime / 2) * Math.cos(def.params.style.bodyYaw + def.params.style.approachAngle);
    const travel = PIPE_TAKEOFF - call.depth - this.spikeOffset(pl, def).x;
    return leaping(clampValue(travel / flight, a.leapSpeed, a.leapSpeedMax));
  }

  private callSet(side: Side): SetCall {
    const call = drawSetCall(this.callRng);
    this.lastCall = { ...call, side };
    return call;
  }

  /** Ultimo tocco (o uomo solo): il pallone va di là, alto quanto basta per scavalcare la rete. */
  private aimOver(pl: Player, side: Side, from: Vec3): void {
    const other = otherSide(side);
    const defenders = this.teamOf(other).map((q) => q.motion.reference);
    const target = chooseAttackTarget(from, other, defenders, this.net.height, this.config.gravity, 6, this.matchRng, { minDepth: 2, sideMargin: 1.5 });
    const g = this.config.gravity;
    const clear = this.net.height + BALL_RADIUS + 0.4;
    let apex = Math.max(from.z, this.net.height) + 1.2;
    for (; apex < 7; apex += 0.25) {
      const up = Math.sqrt((2 * (apex - from.z)) / g);
      const time = up + Math.sqrt((2 * (apex - BALL_RADIUS)) / g);
      const t = (-from.x / (target.x - from.x)) * time;
      if (from.z + g * up * t - (g * t * t) / 2 > clear) break;
    }
    pl.controller.throwTarget = target;
    pl.controller.throwSetUp = { apex, height: BALL_RADIUS, exact: true };
    this.destinationId = null;
  }

  /** Il colpo è partito: riceve il difensore più vicino, che appoggia all'alzatore. */
  private playDefence(p: Vec3, v: Vec3): void {
    const d = this.defence!;
    const side = this.sideOf(d.player);
    const state = this.gameState(p, v);
    const t = descendingRootTime(p.z, v.z, this.bagherHeight, this.config.gravity);
    if (state.ball.side !== side || !Number.isFinite(t) || this.leaveOut(state)) return this.releaseDefence();
    const pl = this.byIndex(d.player);
    const spot = this.clampSide({ x: p.x + v.x * t, y: p.y + v.y * t, yaw: pl.receptionYaw }, side);
    this.play = { player: pl.id, side, touch: 1, action: 'receive', technique: 'bagher', time: this.engineRef.time + t, spot };
    if (this.teamOf(side).length >= 2) this.aimPass(state, pl, side);
    else this.aimOver(pl, side, { x: spot.x, y: spot.y, z: this.bagherHeight });
  }

  // --- Orientamento --------------------------------------------------------------------------------

  /** L'alzatore di ruolo: il primo di una squadra di almeno tre uomini. */
  private isSetter(pl: Player): boolean {
    const mates = this.teamOf(this.sideOf(pl.id));
    return mates.length >= 3 && mates[0] === pl;
  }

  private facing(pl: Player): number {
    return facingYaw(this.sideOf(pl.id), this.isSetter(pl), pl.motion.reference, this.engineRef.ballPosition());
  }

  /**
   * Tutti guardano il pallone, anche correndo. Fanno eccezione chi lo sta giocando (orientato come il
   * suo fondamentale) e lo schiacciatore in rincorsa.
   */
  protected override orient(pl: Player, intent: MotionIntent): MotionIntent {
    let yaw: number;
    if (this.attack?.spiker === pl.id && this.positioning !== pl.id) {
      if (intent.heading?.mode !== 'yaw') return intent;
      yaw = intent.heading.yaw;
    } else if (this.play?.player === pl.id && this.play.action !== 'attack') yaw = pl.receptionYaw;
    else if (this.defence?.struck && this.defence.player === pl.id) yaw = pl.receptionYaw;
    else yaw = this.facing(pl);
    return { ...intent, heading: { mode: 'yaw', yaw, keep: true } };
  }

  protected override runTurns(from: number, _course: number, to: number): number {
    return Math.abs(wrapAngle(to - from));
  }

  // --- Difesa: la lettura della rincorsa -------------------------------------------------------------

  private prepareRead(plan: SpikePlan): void {
    const attacking = this.sideOf(this.attack!.spiker);
    const mates = this.teamOf(otherSide(attacking));
    // Con almeno tre uomini l'alzatore resta a rete.
    const defenders = mates.length >= 3 ? mates.slice(1) : mates;
    this.defence = { player: defenders[0].id, struck: false, spots: new Map(defenders.map((q) => [q.id, this.formation[q.index]])) };
    for (const pl of defenders) {
      pl.receptionYaw = this.formation[pl.index].yaw;
      pl.returning = false;
      pl.technique = 'bagher';
      pl.controller.throwSetUp = null;
      pl.controller.throwTarget = null;
      pl.controller.prepareBagher();
    }
    this.updateDefence(plan);
  }

  /** I difensori non conoscono il bersaglio: usano il punto in cui scende l'alzata e il busto dell'attaccante. */
  protected override updateDefence(plan: SpikePlan): void {
    const d = this.defence;
    if (!d || d.struck || !this.attack) return;
    const spiker = this.byIndex(this.attack.spiker);
    const side = otherSide(this.sideOf(spiker.id));
    const ids = [...d.spots.keys()];
    const spots = readAttack(plan.contact, spiker.root.measuredPose().yaw, side, ids.map((id) => this.formation[id - 1]));
    ids.forEach((id, i) => {
      const pl = this.byIndex(id);
      const spot = { ...spots[i], yaw: this.facing(pl) };
      d.spots.set(id, spot);
      pl.receptionYaw = spot.yaw;
      pl.controller.planBagher(plan.time, plan.contact, launchOverNet(plan.contact, spot, this.net.height, this.config.gravity, 14).v, spot.yaw);
    });
  }

  // --- Attacco -------------------------------------------------------------------------------------

  /** Saltato l'attacco, il pallone può essere degli avversari: si decide di nuovo chi lo gioca. */
  protected override clearAttack(): void {
    if (this.attack) this.needsPlan = true;
    super.clearAttack();
  }

  /**
   * Lontano dall'inizio della rincorsa e con tempo prima dello stacco, ci si porta lì di corsa; la
   * rincorsa vera e propria resta quella dell'allenamento, e parte quando il tempo basta appena.
   */
  protected override runUp(pl: Player, plan: SpikePlan, phase: JugglePhase): MotionIntent {
    const intent = this.runUpPath(pl, plan, phase);
    if (this.combo?.call?.row !== 'P' || (intent.kind !== 'goTo' && intent.kind !== 'move')) return intent;
    // Nella pipe la linea dei 3 m non si supera prima di aver staccato.
    const s = sideSign(this.sideOf(pl.id));
    const ref = pl.motion.reference;
    const course = intent.kind === 'move' ? intent.direction : Math.atan2(intent.target.y - ref.y, intent.target.x - ref.x);
    const towards = -s * Math.cos(course);
    if (towards <= 0) return intent;
    const room = Math.max(0, s * ref.x - PIPE_LINE);
    return { ...intent, speed: Math.min(intent.speed!, room / (PIPE_BRAKE * towards)) };
  }

  private runUpPath(pl: Player, plan: SpikePlan, phase: JugglePhase): MotionIntent {
    this.positioning = null;
    const { runUp, plantDistance } = plan.def.params.approach;
    const course = plan.yaw + plan.def.params.style.approachAngle;
    const start = { x: plan.takeoff.x - runUp * Math.cos(course), y: plan.takeoff.y - runUp * Math.sin(course) };
    const ref = pl.motion.reference;
    const away = Math.hypot(start.x - ref.x, start.y - ref.y);
    const left = plan.time - this.engineRef.time - spikeContactDelay(plan.def);
    const run = minTravelTime(runUp - plantDistance, this.config.locomotion.policies.run.limits);
    const toTakeoff = Math.hypot(plan.takeoff.x - ref.x, plan.takeoff.y - ref.y);
    const offLine = toTakeoff > POSITION_RADIUS && Math.abs(wrapAngle(Math.atan2(plan.takeoff.y - ref.y, plan.takeoff.x - ref.x) - plan.yaw)) > OFF_LINE;
    const late = left < run + POSITION_MARGIN;
    if (phase === 'takeoff' || plan.standing || (!offLine && (late || away < POSITION_RADIUS))) return super.runUp(pl, plan, phase);
    this.positioning = pl.id;
    return { kind: 'goTo', target: late ? plan.takeoff : start, arriveRadius: this.config.locomotion.arriveRadius, speed: MATCH_RUN.maxSpeed, heading: { mode: 'yaw', yaw: plan.yaw } };
  }

  /** Fino all'inizio della rincorsa ci si sposta con la corsa di partita. */
  protected override approachTime(from: PlanarPose, to: PlanarPose, def: SpikeDefinition): number {
    const d = Math.max(0, Math.hypot(to.x - from.x, to.y - from.y) - this.config.locomotion.arriveRadius);
    const { runUp } = def.params.approach;
    return minTravelTime(Math.max(0, d - runUp), MATCH_RUN) + minTravelTime(Math.min(d, runUp), this.config.locomotion.policies.run.limits);
  }

  protected override attackHome(pl: Player): PlanarPose {
    const at = this.formation[pl.index];
    return { x: at.x, y: at.y, yaw: this.sideOf(pl.id) === 0 ? 0 : Math.PI };
  }

  /** Tiro lontano dai difensori; il braccio dà la velocità voluta meno quella del corpo in volo. */
  protected override chooseShot(pl: Player, from: Vec3, yaw: number, def: SpikeDefinition) {
    const g = this.config.gravity;
    const other = otherSide(this.sideOf(pl.id));
    const rng = this.spikeRng;
    const speed = 9 + 5 * rng();
    const target = chooseAttackTarget(from, other, this.teamOf(other).map((q) => q.motion.reference), this.net.height, g, speed, rng, SPIKE_SHAPE);
    const want = launchOverNet(from, target, this.net.height, g, speed, 0, SPIKE_SHAPE.margin).v;
    const course = yaw + def.params.style.approachAngle;
    const arm = { x: want.x - def.params.approach.leapSpeed * Math.cos(course), y: want.y - def.params.approach.leapSpeed * Math.sin(course), z: want.z };
    const s = def.params.shot;
    const shot: SpikeShot = {
      azimuth: clampValue(wrapAngle(yaw - Math.atan2(arm.y, arm.x)), -s.azimuthMax, s.azimuthMax),
      elevation: clampValue(Math.atan2(arm.z, Math.hypot(arm.x, arm.y)) + AIM_SPREAD * s.elevationSigma * gaussian(rng), s.elevationMin, 0.3),
      speed: clampValue(Math.hypot(arm.x, arm.y, arm.z) + AIM_SPREAD * s.speedSigma * gaussian(rng), s.speedFlat, spikeSpeed(s.elevationMin, def)),
    };
    return { shot, target: null, receivers: [] };
  }

  /** Finché l'alzata non è partita vale il piano previsto; poi si segue il pallone reale. */
  protected override updateAttack(p: Vec3, v: Vec3): void {
    const a = this.attack;
    if (!a) return;
    if (this.combo?.released) {
      super.updateAttack(p, v);
      if (this.attack) this.fitContactToJump(this.attack.plan, p, v);
      return;
    }
    if (this.engineRef.time > a.plan.time + 0.3) return this.clearAttack();
    this.updateDefence(a.plan);
  }

  /**
   * Staccato il salto, l'apice del corpo è fissato: se l'alzata è più lunga o più corta del previsto si
   * colpisce un poco più in basso, dove pallone e mano si incontrano mentre il corpo scende.
   */
  private fitContactToJump(plan: SpikePlan, p: Vec3, v: Vec3): void {
    const pl = this.byIndex(this.attack!.spiker);
    if (this.takeoffAt?.player !== pl.id || pl.phase === 'swing' || pl.phase === 'finish') return;
    const g = this.config.gravity;
    const now = this.engineRef.time;
    const top = spikeContactPoint(plan.def, this.config.athlete.touchdownKnee, g, pl.hand).height - handSag(this.combo?.call);
    const peak = this.takeoffAt.time + spikeContactDelay(plan.def) - now;
    let height = top;
    let t = descendingRootTime(p.z, v.z, height, g);
    for (let i = 0; i < 4 && Number.isFinite(t); i++) {
      height = top - (g * (t - peak) ** 2) / 2;
      t = descendingRootTime(p.z, v.z, height, g);
    }
    if (!Number.isFinite(t)) return;
    plan.time = now + t;
    plan.contact = { x: p.x + v.x * t, y: p.y + v.y * t, z: height };
  }

  protected override takeoffPoint(body: PlanarPose, standing: boolean, def: SpikeDefinition): PlanarVector {
    const at = super.takeoffPoint(body, standing, def);
    // La pipe stacca sempre dietro la linea dei 3 m, anche se l'alzata è uscita più vicina alla rete.
    const least = this.combo?.call?.row === 'P' ? PIPE_TAKEOFF - 0.15 : MIN_TAKEOFF;
    return { x: (Math.sign(at.x) || Math.sign(body.x)) * Math.max(least, Math.abs(at.x)), y: at.y };
  }

  /** La rincorsa porta il corpo in volo, ma mai contro la rete. */
  protected override leapMotion(pl: Player, phase: JugglePhase) {
    const out = super.leapMotion(pl, phase);
    if (!out || out.intent.kind !== 'move') return out;
    const s = sideSign(this.sideOf(pl.id));
    const towards = -s * Math.cos(out.intent.direction);
    if (towards <= 0) return out;
    const room = Math.max(0, s * pl.motion.reference.x - LANDING_CLEARANCE);
    return { ...out, intent: { ...out.intent, speed: Math.min(out.intent.speed!, room / (LANDING_TIME * towards)) } };
  }

  // --- Agganci nel ciclo dell'allenamento ------------------------------------------------------------

  protected override environmentForce(p: Vec3, v: Vec3): Vec3 {
    return this.net.step(p, v, this.config.dt);
  }

  protected override observePlay(contacts: ContactObservation, p: Vec3, v: Vec3): void {
    const now = this.engineRef.time;
    const inNet = this.net.touching;
    if (inNet && !this.wasInNet) this.netTouches++;
    const leftNet = this.wasInNet && !inNet;
    this.wasInNet = inNet;
    if (!this.attack) this.positioning = null;
    if (!this.attack) this.takeoffAt = null;
    else if (this.takeoffAt?.player !== this.attack.spiker && this.byIndex(this.attack.spiker).phase === 'takeoff') this.takeoffAt = { player: this.attack.spiker, time: now };
    this.referee(p, contacts.ballFloor);
    this.observeBody(contacts, p, v);
    const h = this.handling;
    if (h && !GESTURE.includes(h.player.phase) && now > h.hit.time) {
      if (this.combo && h.hit.player === this.combo.setter && h.hit.touch === 2) {
        v = this.releaseSet(p, v);
        this.combo.released = true;
      }
      h.hit.velocity = v;
      this.handling = null;
      this.previousBall = p;
      this.needsPlan = true;
    }
    if (this.matchPhase === 'play') {
      if ((this.needsPlan || leftNet) && !this.handling) {
        this.needsPlan = false;
        this.decide(p, v);
      }
      const play = this.play;
      if (play && now > play.time + MISS_WINDOW && !this.handling) {
        const pl = this.byIndex(play.player);
        const at = bodyPointToWorld(pl.root.measuredPose(), this.idealOffset);
        this.misses.push({ rally: this.rally, player: play.player, action: play.action, distance: Math.hypot(p.x - at.x, p.y - at.y), phase: pl.phase });
        this.play = null;
        if (play.action === 'attack' || play.action === 'set') this.clearAttack();
      }
      if (now - this.lastEventTime > DEAD_TIMEOUT) this.endRally(insideCourt(p) ? 'in' : 'out', p);
    }
    this.previousBall = p;
    this.advanceRally(p);
    this.assignActions(p, v);
  }

  /** Il pallone lascia le mani dell'alzatore sulla parabola chiamata: la presa da sola non la regge di lato. */
  private releaseSet(p: Vec3, v: Vec3): Vec3 {
    const set = this.combo?.set;
    if (!set || !this.attack || this.matchPhase !== 'play') return v;
    const g = this.config.gravity;
    // Dal punto di rilascio reale si mira il punto d'impatto: un errore sull'apice si amplificherebbe scendendo.
    const up = Math.sqrt((2 * Math.max(0.05, set.apex.z - p.z)) / g);
    const share = up / (up + Math.sqrt((2 * (set.apex.z - set.contact.z)) / g));
    const apex = { x: p.x + (set.contact.x - p.x) * share, y: p.y + (set.contact.y - p.y) * share };
    const out = launchToApex(p, apex, set.apex.z, g);
    this.engineRef.strikeBall(out);
    return out;
  }

  /** Tocchi involontari (il pallone contro il corpo) e fallo di rete. */
  private observeBody(contacts: ContactObservation, p: Vec3, v: Vec3): void {
    if (this.matchPhase !== 'play') return;
    const now = this.engineRef.time;
    this.team.forEach((pl, i) => {
      if ((contacts.bodyBallBy?.[i] ?? 0) > 0 && this.handling?.player !== pl && !this.pendingBody && this.lastToucher !== pl.id) {
        this.pendingBody = { player: pl, at: now, p, v };
      }
    });
    const body = this.pendingBody;
    if (body && now - body.at > BODY_GRACE) {
      this.pendingBody = null;
      this.count(body.player, 'body', body.p, body.v);
      this.needsPlan = true;
    }
    const e = this.engineRef;
    for (const pl of this.team) {
      const s = sideSign(this.sideOf(pl.id));
      const touched = NET_PARTS.some(([name, r]) => {
        const at = e.bodyPosition(e.bodyId(`${pl.prefix}${name}`));
        return s * at.x < r && Math.abs(at.y) < NET.width / 2 && at.z < this.net.height && at.z > this.net.height - NET.depth;
      });
      if (touched) {
        this.lastSide = this.sideOf(pl.id);
        this.netFaults.push(pl.id);
        return this.endRally('netTouch', p);
      }
    }
  }

  /** Conta un tocco e controlla doppio e quarto tocco. */
  private count(pl: Player, kind: HitKind, p: Vec3, v: Vec3): HitRecord {
    const side = this.sideOf(pl.id);
    const double = this.lastToucher === pl.id;
    this.touches = side === this.possession ? this.touches + 1 : 1;
    this.possession = side;
    this.lastToucher = pl.id;
    this.lastSide = side;
    this.lastEventTime = this.engineRef.time;
    this.throwerId = pl.id;
    this.passes++;
    const hit: HitRecord = { time: this.engineRef.time, rally: this.rally, player: pl.id, side, touch: this.touches, kind, grounded: kind === 'palleggio' && pl.controller.groundedSet, from: p, velocity: v };
    this.hits.push(hit);
    this.recordBallEvent('pass', kind === 'body' ? undefined : kind, { thrower: pl.id });
    if (double) this.endRally('doubleTouch', p);
    else if (this.touches > 3) this.endRally('fourTouches', p);
    return hit;
  }

  /** Il fondamentale dell'allenamento tocca il pallone: conta il colpo e applica gli stessi impatti. */
  protected override handleContact(pl: Player, technique: Technique, p: Vec3, v: Vec3): Vec3 {
    if (this.matchPhase !== 'play') return v;
    const e = this.engineRef;
    this.pendingBody = null;
    this.techniqueCounts[technique]++;
    const dig = technique === 'bagher' && this.defence?.struck === true && this.defence.player === pl.id;
    const hit = this.count(pl, technique === 'schiacciata' ? 'spike' : technique, p, v);
    this.handling = { player: pl, hit };
    this.play = null;
    if (technique === 'schiacciata' && this.attack) {
      this.strikeSpike(pl, p);
      pl.technique = 'palleggio';
      pl.controller.spikePlan = null;
      this.attack = null;
      this.combo = null;
      const d = this.defence;
      if (d) {
        d.player = this.closestDefender(p, e.ballVelocity());
        d.struck = true;
      }
    } else if (dig) {
      e.strikeBall(pl.controller.digVelocity(p));
      this.strikeHold = 60;
      this.assistedImpacts++;
      this.recordBallEvent('dig', undefined, { player: pl.id });
      this.releaseDefence();
    }
    if (this.touches >= 3) this.combo = null;
    return e.ballVelocity();
  }

  protected override updateInterceptor(p: Vec3, v: Vec3, handler: number): void {
    const at = ballAt(p, v, this.bagherHeight, this.config.gravity);
    this.landing = at ? { x: at.x, y: at.y } : null;
    this.interceptorId = handler >= 0 ? this.team[handler].id : (this.play?.player ?? null);
  }

  protected override updateTechnique(p: Vec3, v: Vec3, _poses: PlanarPose[], receiver: number, handler: number): void {
    const play = this.play;
    const pl = this.team[receiver];
    if (handler >= 0 || !pl || !play || play.player !== pl.id || play.action === 'attack') return;
    if (this.attack?.spiker === pl.id || pl.phase === 'strike' || pl.phase === 'follow' || isSpikePhase(pl.phase)) return;
    if (play.technique === 'bagher') {
      if (pl.technique !== 'bagher') {
        pl.technique = 'bagher';
        pl.controller.prepareBagher();
      }
      pl.controller.planBagher(this.engineRef.time, p, v, pl.receptionYaw);
    } else if (!isBagherPhase(pl.phase)) pl.technique = 'palleggio';
  }

  /** Chi non gioca il pallone torna al gesto a riposo. */
  private release(pl: Player): void {
    if (pl.technique === 'bagher') pl.controller.cancelBagher();
    pl.controller.spikePlan = null;
    pl.controller.throwTarget = null;
    pl.controller.throwSetUp = null;
    pl.technique = 'palleggio';
  }

  protected override standsDown(pl: Player, i: number, interceptor: number, handler: number): boolean {
    return this.attack?.spiker !== pl.id && super.standsDown(pl, i, interceptor, handler);
  }

  protected override observedTimeToCatch(pl: Player, time: number): number {
    return this.matchPhase !== 'play' || this.attack?.spiker === pl.id ? Infinity : time;
  }

  /** La palla si perde a terra (arbitro), non quando scende sotto la quota di un singolo uomo. */
  protected override lowPlayNow(): boolean {
    return true;
  }

  protected override policyFor(pl: Player, policy: MotionPolicy): MotionPolicy {
    // Lo schiacciatore di una pipe frena come in partita: con la frenata dell'allenamento supera la linea.
    if (this.attack?.spiker === pl.id && this.positioning !== pl.id && this.combo?.call?.row === 'P') {
      return { ...policy, limits: { ...policy.limits, maxDeceleration: MATCH_RUN.maxDeceleration } };
    }
    return this.positioning === pl.id || (pl.posture === 'run' && this.attack?.spiker !== pl.id) ? { ...policy, limits: MATCH_RUN } : policy;
  }

  /** Azione di ogni uomo nei termini del gioco: giocare, attaccare, difendere, coprire o tornare al posto. */
  private assignActions(p: Vec3, v: Vec3): void {
    const state = this.gameState(p, v);
    const play = this.matchPhase === 'play' ? this.play : null;
    const combo = this.matchPhase === 'play' ? this.combo : null;
    this.actions.clear();
    for (const side of [0, 1] as const) {
      const phase = teamPhase(state, side);
      const mates = this.teamOf(side);
      const focus = phase === 'cover' ? state.ball.landing : null;
      const free = mates.filter((q) => q.id !== play?.player && q.id !== this.attack?.spiker);
      const attacking = this.attack !== null && this.sideOf(this.attack.spiker) === side;
      const covers = !attacking && focus && this.matchPhase === 'play' ? coverSpots(focus, side, free.length) : null;
      free.forEach((q, i) => {
        const defend = !this.defence?.struck ? this.defence?.spots.get(q.id) : undefined;
        if (defend) return this.actions.set(q.id, { kind: 'defend', spot: defend });
        if (attacking) {
          const ref = q.motion.reference;
          const stay = this.held.get(q.id) ?? { x: sideSign(side) * Math.max(NET_CLEARANCE, sideSign(side) * ref.x), y: ref.y, yaw: side === 0 ? 0 : Math.PI };
          this.held.set(q.id, stay);
          return this.actions.set(q.id, { kind: 'cover', spot: stay });
        }
        // L'alzatore aspetta il passaggio al suo posto, a un metro dalla rete.
        if (combo?.side === side && combo.setter === q.id && !combo.set) {
          return this.actions.set(q.id, { kind: 'base', spot: { ...passTarget(side, state.players[q.index]), yaw: side === 0 ? Math.PI : 0 } });
        }
        if (combo?.side === side && combo.attacker === q.id && !combo.set && combo.call) {
          const setter = passTarget(side, state.players[combo.setter - 1]);
          return this.actions.set(q.id, { kind: 'prepare', spot: prepareSpot(side, combo.call, setter, NOMINAL_CONTACT, NOMINAL_RELEASE, this.config.gravity) });
        }
        return this.actions.set(q.id, covers ? { kind: 'cover', spot: covers[i] } : { kind: 'base', spot: this.formation[q.index] });
      });
    }
    if (play) {
      const q = play.player;
      if (play.action === 'attack') this.actions.set(q, { kind: 'attack' });
      else this.actions.set(q, { kind: play.action, technique: play.technique as 'bagher' | 'palleggio' });
    }
    if (this.attack) this.actions.set(this.attack.spiker, { kind: 'attack' });
  }

  protected override roleMotion(pl: Player, _i: number, phase: JugglePhase): { intent: MotionIntent; run: boolean } | null {
    if (this.attack?.spiker === pl.id || pl.controller.airborne || isSpikePhase(phase)) return null;
    const action = this.actions.get(pl.id);
    if (!action || action.kind === 'attack' || action.kind === 'defend') return null;
    const now = this.engineRef.time;
    if (action.kind === 'prepare') return this.travel(pl, action.spot, 0, 0.1);
    if (action.kind === 'cover' || action.kind === 'base') {
      const ref = pl.motion.reference;
      const d = Math.hypot(action.spot.x - ref.x, action.spot.y - ref.y);
      return this.travel(pl, action.spot, d > 1 ? 1 : d, 0.1);
    }
    const play = this.play;
    if (!play) return null;
    const ref = pl.motion.reference;
    // Lontano dal punto di gioco si corre; vicino, l'inseguimento dell'allenamento rifinisce.
    // Vicino alla rete no: l'inseguimento non sa che c'è, il posto invece resta nella propria metà campo.
    if (Math.abs(play.spot.x) > NET_GUARD && Math.hypot(play.spot.x - ref.x, play.spot.y - ref.y) <= 0.5) return null;
    const left = play.time - now - (play.technique === 'bagher' ? bagherLeads(this.config.bagher).crouch : 0.6);
    return this.travel(pl, play.spot, Math.max(0, left), 0.05);
  }

  // --- Scambi --------------------------------------------------------------------------------------

  private endRally(reason: PointReason, p: Vec3): void {
    if (this.matchPhase !== 'play') return;
    let winner: Side | null = null;
    if (reason === 'in') winner = otherSide(sideOfX(p.x));
    else if (this.lastSide !== null) winner = otherSide(this.lastSide);
    if (winner !== null) this.score[winner]++;
    this.points.push({ rally: this.rally, side: winner, reason, at: p });
    this.matchPhase = 'dead';
    this.phaseSince = this.engineRef.time;
    this.play = null;
    this.combo = null;
    this.clearAttack();
    this.interceptorId = null;
    this.destinationId = null;
    for (const q of this.team) if (!isSpikePhase(q.phase)) this.release(q);
    this.recordBallEvent('lost', reason);
  }

  /** Falli di traiettoria: antenne, passaggio fuori dalle antenne o sotto la rete. */
  private fault(p: Vec3): PointReason | null {
    if (touchesAntenna(p, this.net.height)) return 'antenna';
    const prev = this.previousBall;
    if (prev.x < 0 === p.x < 0) return null;
    const k = prev.x / (prev.x - p.x);
    const y = prev.y + (p.y - prev.y) * k;
    const z = prev.z + (p.z - prev.z) * k;
    if (Math.abs(y) > COURT.halfWidth - BALL_RADIUS) return 'outsideAntennas';
    return z < this.net.height - NET.depth ? 'underNet' : null;
  }

  private referee(p: Vec3, floor: boolean): void {
    if (this.matchPhase !== 'play') return;
    const fault = this.fault(p);
    if (fault) return this.endRally(fault, p);
    if (floor) return this.endRally(insideCourt(p) ? 'in' : 'out', p);
    if (this.previousBall.x < 0 !== p.x < 0 && sideOfX(p.x) !== this.possession) {
      this.possession = sideOfX(p.x);
      this.touches = 0;
      this.lastToucher = null;
    }
  }

  /** A palla morta: schieramento ai posti prima del nuovo lancio. */
  private advanceRally(p: Vec3): void {
    const now = this.engineRef.time;
    if (this.matchPhase === 'dead') {
      if (this.team.some((pl) => pl.recovery === 'respawn')) {
        this.drawFormation();
        this.matchPhase = 'reposition';
        this.phaseSince = now;
      } else if (now - this.phaseSince > DEAD_TIMEOUT && p.z > 0.5) {
        // Pallone fermo in alto (sul cavo o sui pali): si spinge giù per passare al lancio successivo.
        this.engineRef.strikeBall({ x: p.x < 0 ? -1 : 1, y: 0, z: 0 });
        this.phaseSince = now;
      }
    }
  }

  protected override respawnReady(): boolean {
    if (this.matchPhase !== 'reposition') return false;
    const placed = this.team.every((pl, i) => Math.hypot(pl.motion.reference.x - this.formation[i].x, pl.motion.reference.y - this.formation[i].y) < 0.5);
    return placed || this.engineRef.time - this.phaseSince > REPOSITION_TIMEOUT;
  }

  /** Nuovo lancio del sistema al posto del pallone perso. */
  protected override respawnBall(): void {
    const e = this.engineRef;
    const serve = this.drawServe();
    this.recordBallEvent('retired', e.retireBall(this.generation) ?? undefined);
    e.respawnBall(serve.from);
    e.strikeBall(serve.velocity);
    for (const p of this.team) p.controller.abandonBall();
    this.cycle = null;
    this.clearAttack();
    this.clearChoice();
    this.generation++;
    this.rally++;
    this.net.reset();
    this.recordBallEvent('respawned');
    this.sendAll({ type: 'BALL_RESPAWNED', generation: this.generation });
    this.startRally(serve.from);
  }

  get matchStatus(): MatchStatus {
    return {
      players: this.sidePlayers,
      score: [...this.score],
      rally: this.rally,
      phase: this.matchPhase,
      possession: this.possession,
      touches: this.touches,
      lastPoint: this.points.at(-1) ?? null,
      netHeightCm: Math.round(this.net.height * 100),
      netTension: this.net.tension,
      netTouches: this.netTouches,
      spikes: this.techniqueCounts.schiacciata,
      sets: this.hits.filter((h) => h.touch === 2).length,
      call: this.lastCall,
    };
  }

  override status(): SimulationStatus & { match: MatchStatus } {
    const s = super.status();
    return {
      ...s,
      // Ampiezza da inquadrare: la seconda linea, non un cerchio.
      formationRadius: 6,
      interceptor: this.play?.player ?? null,
      players: s.players.map((pl, i) => ({ ...pl, slot: this.formation[i], slotDistance: Math.hypot(pl.x - this.formation[i].x, pl.y - this.formation[i].y) })),
      match: this.matchStatus,
    };
  }

  override teamOverlay() {
    return super.teamOverlay().map((o, i) => ({ ...o, slot: this.formation[i] }));
  }
}

/** Quota a cui il palleggio lascia il pallone [m]. */
function releaseHeight(gesture: PalleggioDefinition, g: number): number {
  const { reception, stroke } = gesture.params;
  return reception.catchHeight + palleggioJump(gesture, g).contactLift - stroke.cushionDepth + stroke.pushStroke;
}
