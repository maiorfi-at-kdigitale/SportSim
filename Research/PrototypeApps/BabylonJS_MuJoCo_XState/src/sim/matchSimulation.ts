import type { MainModule } from '@mujoco/mujoco';
import type { Actor } from 'xstate';
import { PALM_JOINTS, PALM_RELEASE, PalmStroke, solvePalmImpact, spikeOffsetShift, type PalmArm, type PalmStrike } from '../controller/palmStrike';
import { descendingRootTime } from '../controller/intercept';
import { gaussian, spikeBodyTarget, spikeContactDelay, spikeContactLift, spikeContactPoint, spikeHandSpeed, isStandingSpike, varySpike, type SpikePlan } from '../controller/spike';
import { bagherLeads, isBagherPhase } from '../fundamentals/bagher';
import { SPIKE, isSpikePhase, type SpikeDefinition } from '../fundamentals/spike';
import {
  bodyPointToWorld,
  minTravelTime,
  wrapAngle,
  type MotionIntent,
  type MotionOutput,
  type MotionPolicy,
  type PlanarPose,
  type PlanarVector,
} from '../locomotion/planarMotion';
import type { simMachine, JugglePhase } from '../machine/simMachine';
import { DEFAULT_CONFIG, type SimulationConfig } from '../model/config';
import type { Vec3 } from '../physics/engine';
import {
  BALL_RADIUS,
  COURT,
  NET,
  NET_HEIGHT_CM,
  NET_TENSION,
  SETTER_DEPTH,
  SIDE_PLAYERS,
  SPIKE_CONTACT_HEIGHT,
  chooseAttackTarget,
  clampValue,
  drawSet,
  insideCourt,
  launchOverNet,
  launchToApex,
  launchToCatch,
  normalizeSetting,
  otherSide,
  readAttack,
  sideOfX,
  sideSign,
  sideSlots,
  touchesAntenna,
  type SetPlan,
  type Side,
} from './court';
import { ElasticNet } from './net';
import { mulberry32, type Rng } from './passing';
import { athleteFeedforward, type Player } from './player';
import { bagherContactHeight, postureFor, Simulation, type SimulationStatus } from './simulation';

export const MATCH_SEED = 20261231;

/** `body`: tocco involontario di una parte del corpo. */
export type HitKind = 'bagher' | 'palleggio' | 'spike' | 'body';
export type PointReason = 'in' | 'out' | 'antenna' | 'outsideAntennas' | 'underNet' | 'doubleTouch' | 'fourTouches';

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
}

export interface MatchOptions {
  sideA?: number;
  sideB?: number;
  seed?: number;
  netHeightCm?: number;
  netTension?: number;
  handSeed?: number;
}

/** Colpo atteso: chi, con quale fondamentale, quando e dove. */
interface Play {
  player: number;
  side: Side;
  touch: number;
  kind: HitKind;
  time: number;
  offset: PlanarVector;
  yaw: number;
  spot: PlanarPose;
}

/** Colpo di palmo in esecuzione e salto che lo accompagna. */
interface Stroke {
  strike: PalmStrike;
  arms: PalmStroke;
  jump: number;
}

/** Azione a due e tre tocchi decisa alla ricezione: chi alza, dove, e chi attacca. */
interface Combination {
  side: Side;
  setter: number;
  attacker: number;
  pass: PlanarVector;
  set: SetPlan;
}

/** Apice del passaggio all'alzatore, estratto in questo intervallo [m]. */
const PASS_APEX = { min: 4.4, max: 6 } as const;
/** Sotto questo apice del passaggio l'alzatore palleggia con i piedi a terra, sopra in salto [m]. */
const JUMP_SET_APEX = 5.2;
/** Spostamento massimo chiesto a chi alza quando non è l'alzatore di ruolo [m]. */
const PASS_RUN = 2.5;
/** In partita si corre più forte che nell'allenamento in cerchio. */
const MATCH_RUN = { maxSpeed: 5.5, maxAcceleration: 11, maxDeceleration: 12, maxYawRate: 6, maxYawAcceleration: 25 };
/** Il gesto parte solo da fermi sul posto (entro questa distanza) [m]. */
const ON_SPOT = 0.45;
/** Oltre questo ritardo sull'istante previsto il colpo è mancato [s]. */
const MISS_WINDOW = 0.15;
const DEAD_TIMEOUT = 6;
const REPOSITION_TIMEOUT = 4;
/** Quota del pallone nel palleggio con i piedi a terra ed elevazione del palleggio in salto [m]. */
const VOLLEY_HEIGHT = 2.0;
const VOLLEY_JUMP = 0.4;
/** Il pallone del palleggio è colpito davanti alla fronte: scostamento dal bacino [m]. */
const VOLLEY_OFFSET = { x: 0.38, y: 0 } as const;
const JUMP_HALF = 0.32;
/** Contatti dello stesso uomo entro questo intervallo sono un solo tocco [s]. */
const SAME_TOUCH = 0.25;
/** Senza contatto per questo tempo l'urto è concluso [s]. */
const CONTACT_END = 0.02;
/** Il terzo tocco e i rinvii scavalcano la rete con questa velocità orizzontale massima [m/s]. */
const SPIKE_SPEED = { min: 9, max: 15 } as const;
const SPIKE_SAG = 0.04;
/** Tiri che il braccio sa eseguire: profondi, entro un angolo dalla fronte e con franco sul nastro. */
const SPIKE_SHAPE = { minDepth: 3.5, sideMargin: 1.5, maxAngle: 0.65, margin: 0.3 } as const;
/** Rotazione massima del busto verso la spinta, rispetto alla fronte alla rete [rad]. */
const SPIKE_TURN = 0.4;
/** Il palmo rende meno velocità di quella calcolata: si chiede di più al braccio. */
const SPIKE_DRIVE = 1.2;
/** Volo tipico della schiacciata fino al bagher [s]. */
const DIG_DELAY = 0.4;
/** Scarto massimo dal punto di stacco (a terra) o d'impatto (in volo) per tentare la schiacciata [m]. */
const SPIKE_REACH = 0.8;
/** Margini dell'alzata mirata da rete e linee laterali: l'urto reale non è mai esatto [m]. */
const SET_CLEAR = 0.9;
const SET_WIDE = 3.5;
/** Il corpo non entra nel piano della rete. */
const NET_CLEARANCE = 0.4;

const sizes = (o: MatchOptions) => ({
  a: normalizeSetting(o.sideA, SIDE_PLAYERS, SIDE_PLAYERS.default),
  b: normalizeSetting(o.sideB, SIDE_PLAYERS, SIDE_PLAYERS.default),
});

/**
 * Partita di pallavolo: due squadre, rete elastica, massimo tre tocchi e mai due consecutivi dello
 * stesso uomo. Riusa uomini, macchine a stati, gesti e solver di `Simulation`. Il pallone non è mai
 * comandato (salvo il lancio del sistema): l'uscita di ogni colpo è quella dell'urto, nel solver, con
 * avambracci, palmi o qualunque altra parte del corpo.
 */
export class MatchSimulation extends Simulation {
  readonly net = new ElasticNet();
  readonly hits: HitRecord[] = [];
  /** Colpi previsti e non riusciti (diagnostica). */
  readonly misses: { rally: number; player: number; kind: HitKind; touch: number; distance: number; airborne: boolean; phase: JugglePhase | null }[] = [];
  readonly points: { rally: number; side: Side | null; reason: PointReason; at: Vec3 }[] = [];
  score: [number, number] = [0, 0];
  rally = 1;
  netTouches = 0;
  private readonly sizeA: number;
  private readonly seed: number;
  private matchRng!: Rng;
  private readonly strokes = new Map<number, Stroke>();
  /** Contatti in corso: uomo → colpo registrato e ultimo istante di contatto. */
  private readonly touching = new Map<number, { hit: HitRecord; last: number }>();
  private lastContact = { player: 0, time: -1 };
  private shoulders = new Map<number, [Vec3, Vec3]>();
  private feedforward: Record<string, number> | null = null;
  private slots: PlanarPose[] = [];
  private matchPhase: MatchStatus['phase'] = 'play';
  private possession: Side | null = null;
  private touches = 0;
  private lastToucher: number | null = null;
  private lastSide: Side | null = null;
  private play: Play | null = null;
  private combo: Combination | null = null;
  /** Posti di difesa letti dalla rincorsa avversaria; restano mentre la schiacciata è in volo. */
  private readonly reads = new Map<number, PlanarPose>();
  private digging = false;
  private previousBall: Vec3 = { x: 0, y: 0, z: 0 };
  private phaseSince = 0;
  private lastEventTime = 0;
  private needsPlan = true;

  constructor(mj: MainModule, baseXml: string, config: SimulationConfig = DEFAULT_CONFIG, actor?: Actor<typeof simMachine>, options: MatchOptions = {}) {
    const n = sizes(options);
    const policies = { ...config.locomotion.policies, run: { ...config.locomotion.policies.run, limits: MATCH_RUN } };
    super(mj, baseXml, { ...config, locomotion: { ...config.locomotion, policies } }, actor, { totalPlayers: n.a + n.b, handSeed: options.handSeed });
    this.sizeA = n.a;
    this.seed = options.seed ?? MATCH_SEED;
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

  override reset(): void {
    super.reset();
    this.resetMatch();
  }

  override get formation(): PlanarPose[] {
    return this.slots;
  }

  private drawFormation(): void {
    const [a, b] = this.sidePlayers;
    this.slots = [...sideSlots(a, 0), ...sideSlots(b, 1)];
  }

  private resetMatch(): void {
    this.matchRng = mulberry32(this.seed);
    this.drawFormation();
    this.net.reset();
    this.score = [0, 0];
    this.rally = 1;
    this.netTouches = 0;
    this.hits.length = 0;
    this.misses.length = 0;
    this.points.length = 0;
    const serve = this.drawServe();
    const e = this.engineRef;
    e.reset(serve.from.z, serve.from.x, serve.from.y, this.placementJoints(this.team, this.slots));
    for (const p of this.team) p.resetState();
    e.strikeBall(serve.velocity);
    this.startRally(serve.from);
  }

  /** Lancio del sistema: pallone alto sopra il punto di ricezione di un uomo estratto. */
  private drawServe(): { from: Vec3; velocity: Vec3 } {
    // Prima la squadra, poi l'uomo: anche chi è in inferiorità numerica riceve la metà dei lanci.
    const side: Side = this.matchRng() < 0.5 ? 0 : 1;
    const mates = this.teamOf(side);
    const i = mates[Math.min(mates.length - 1, Math.floor(this.matchRng() * mates.length))].index;
    const at = bodyPointToWorld(this.slots[i], this.idealOffset);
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
    this.needsPlan = true;
    this.combo = null;
    this.attack = null;
    this.reads.clear();
    this.digging = false;
    this.previousBall = { ...from };
    this.lastEventTime = this.engineRef.time;
    this.touching.clear();
    this.strokes.clear();
    this.shoulders.clear();
    this.lastContact = { player: 0, time: -1 };
    this.throwerId = null;
    this.destinationId = null;
    this.interceptorId = null;
    for (const p of this.team) this.release(p);
  }

  private release(p: Player): void {
    if (p.technique === 'bagher') p.controller.cancelBagher();
    p.controller.spikePlan = null;
    p.controller.throwTarget = null;
    p.controller.throwSetUp = null;
    p.technique = 'palleggio';
  }

  private byIndex(id: number): Player {
    return this.team[id - 1];
  }

  private teamOf(side: Side): Player[] {
    return this.team.filter((p) => this.sideOf(p.id) === side);
  }

  private distanceTo(p: Player, to: PlanarVector): number {
    const at = p.motion.reference;
    return Math.hypot(at.x - to.x, at.y - to.y);
  }

  private clampSide(pose: PlanarPose, side: Side): PlanarPose {
    const s = sideSign(side);
    return { ...pose, x: s * Math.max(NET_CLEARANCE, s * pose.x) };
  }

  /** Lato su cui finirà il pallone e istante in cui attraversa il piano della rete (Infinity se non passa). */
  private flight(p: Vec3, v: Vec3): { side: Side; crossing: number } {
    const g = this.config.gravity;
    const side = sideOfX(p.x);
    const crossing = v.x !== 0 ? -p.x / v.x : -1;
    const floor = descendingRootTime(p.z, v.z, BALL_RADIUS, g);
    if (crossing <= 0 || crossing >= floor) return { side, crossing: Infinity };
    const z = p.z + v.z * crossing - (g * crossing * crossing) / 2;
    return z > this.net.height + BALL_RADIUS / 2 ? { side: otherSide(side), crossing } : { side, crossing: Infinity };
  }

  private contactAt(p: Vec3, v: Vec3, height: number, side: Side, after: number): { time: number; x: number; y: number } | null {
    const t = descendingRootTime(p.z, v.z, height, this.config.gravity);
    if (!Number.isFinite(t)) return null;
    const x = p.x + v.x * t;
    if (Number.isFinite(after) && t < after) return null;
    return sideSign(side) * x > 0 ? { time: t, x, y: p.y + v.y * t } : null;
  }

  private candidate(pl: Player, p: Vec3, v: Vec3, side: Side, touch: number, kind: 'bagher' | 'palleggio', after: number): Play | null {
    const cfg = this.config;
    const speed = Math.hypot(v.x, v.y);
    // Si guarda da dove arriva il pallone (o la rete se cade quasi in verticale); l'alzatore guarda i compagni.
    const toNet = side === 0 ? 0 : Math.PI;
    const from = speed > 1.5 ? Math.atan2(-v.y, -v.x) : toNet;
    const setting = touch === 2 && this.combo?.setter === pl.id;
    const yaw = setting ? wrapAngle(toNet + Math.PI) : wrapAngle(toNet + clampValue(wrapAngle(from - toNet), -1.2, 1.2));
    let height: number;
    let offset: PlanarVector;
    if (kind === 'palleggio') {
      height = VOLLEY_HEIGHT + (pl.controller.groundedSet ? 0 : VOLLEY_JUMP);
      offset = VOLLEY_OFFSET;
    } else {
      const probe = pl.controller.probeBagher(this.engineRef.time, p, v, yaw);
      height = probe?.height ?? bagherContactHeight(cfg);
      offset = probe?.offset ?? { x: 0.4, y: 0 };
    }
    const at = this.contactAt(p, v, height, side, after);
    if (!at) return null;
    const body = spikeBodyTarget(at, yaw, offset);
    return { player: pl.id, side, touch, kind, time: this.engineRef.time + at.time, offset, yaw, spot: this.clampSide(body, side) };
  }

  /** Decide il prossimo colpo dalla traiettoria corrente del pallone. */
  private plan(p: Vec3, v: Vec3): void {
    const { side, crossing } = this.flight(p, v);
    const own = side === this.possession;
    const touch = own ? this.touches + 1 : 1;
    const mates = this.teamOf(side);
    if (touch > 3) {
      this.play = null;
      return;
    }
    // Il pallone è andato altrove: azione e schiacciata preparate non valgono più.
    if (this.combo && this.combo.side !== side) this.combo = null;
    if (this.attack && this.sideOf(this.attack.spiker) !== side) this.clearAttack();
    const after = Number.isFinite(crossing) ? crossing : Infinity;
    if (this.attack && this.combo && touch === 3 && this.combo.side === side && this.planSpikeContact(p, v)) return;

    const g = this.config.gravity;
    const apex = v.z > 0 ? p.z + (v.z * v.z) / (2 * g) : p.z;
    const vertical = Math.hypot(v.x, v.y) < 0.22 * Math.sqrt(2 * g * Math.max(0, apex - 2));
    const high = VOLLEY_HEIGHT;
    let candidates = own ? mates.filter((q) => q.id !== this.lastToucher) : mates;
    const designated = own && this.combo?.side === side ? (touch === 2 ? this.combo.setter : this.combo.attacker) : null;
    const preferred = candidates.find((q) => q.id === designated);
    if (preferred) candidates = [preferred, ...candidates.filter((q) => q !== preferred)];
    let best: Play | null = null;
    let bestCost = Infinity;
    for (const pl of candidates) {
      const setting = touch === 2;
      pl.controller.groundedSet = apex < (setting ? JUMP_SET_APEX : high + 0.7);
      const overhead = setting ? apex > high + 0.1 : apex > high + 1 && vertical;
      const play =
        (overhead ? this.candidate(pl, p, v, side, touch, 'palleggio', after) : null) ??
        this.candidate(pl, p, v, side, touch, 'bagher', after);
      if (!play) continue;
      const need = minTravelTime(this.distanceTo(pl, play.spot), this.config.locomotion.policies.run.limits);
      const cost = need + (designated !== null && pl.id !== designated ? 0.6 : 0);
      if (cost < bestCost) {
        best = play;
        bestCost = cost;
      }
      if (pl === preferred && need <= play.time - this.engineRef.time) break;
    }
    for (const q of mates)
      if (this.play && q.id === this.play.player && q.id !== best?.player) {
        this.release(q);
        this.strokes.delete(q.id);
      }
    this.play = best;
    if (!best) return;
    const pl = this.byIndex(best.player);
    if (best.kind === 'bagher' && pl.technique !== 'bagher') {
      pl.technique = 'bagher';
      pl.controller.prepareBagher();
    } else if (best.kind === 'palleggio') pl.technique = 'palleggio';
    this.interceptorId = best.player;
    if (touch === 1 && mates.length > 1 && !this.combo) this.combo = this.drawCombination(side, best.player);
    else if (this.combo && this.combo.side === side && touch === 2) this.adaptCombination(best.player);
    const c = this.combo?.side === side ? this.combo : null;
    this.destinationId = c && touch === 1 ? c.setter : c && touch === 2 ? c.attacker : null;
    const height = best.kind === 'bagher' ? bagherContactHeight(this.config) : VOLLEY_HEIGHT + (pl.controller.groundedSet ? 0 : VOLLEY_JUMP);
    const at = bodyPointToWorld(best.spot, best.offset);
    const from = { x: at.x, y: at.y, z: height };
    if (c && touch === 2) this.keepOnSide(c.set, from, side);
    this.aim(best, from, p, v);
    if (c && touch === 2 && !this.attack) this.prepareAttack(c, best, from);
  }

  /** Uscita che il colpo cerca di dare al pallone secondo il suo scopo (l'urto reale può differire). */
  private desired(play: Play, from: Vec3): { v: Vec3; apex: number; aim: PlanarVector; height: number } {
    const g = this.config.gravity;
    const rng = this.matchRng;
    const c = this.combo?.side === play.side ? this.combo : null;
    const apexOf = (v: Vec3) => from.z + (v.z > 0 ? (v.z * v.z) / (2 * g) : 0);
    if (c && play.touch === 1) {
      const apex = PASS_APEX.min + (PASS_APEX.max - PASS_APEX.min) * rng();
      return { v: launchToCatch(from, c.pass, apex, VOLLEY_HEIGHT, g).v, apex, aim: c.pass, height: VOLLEY_HEIGHT };
    }
    if (c && play.touch === 2) {
      return { v: launchToApex(from, c.set, c.set.apex, g), apex: c.set.apex, aim: c.set, height: c.set.apex - 0.1 };
    }
    const side = otherSide(play.side);
    const defenders = this.teamOf(side).map((q) => q.motion.reference);
    const speed = play.kind === 'spike' ? SPIKE_SPEED.min + (SPIKE_SPEED.max - SPIKE_SPEED.min) * rng() : 7;
    const spike = play.kind === 'spike';
    const shape = spike ? SPIKE_SHAPE : {};
    const target = chooseAttackTarget(from, side, defenders, this.net.height, g, speed, rng, shape);
    const v = launchOverNet(from, target, this.net.height, g, speed, spike ? 0 : 1.5, spike ? SPIKE_SHAPE.margin : undefined).v;
    return { v, apex: apexOf(v), aim: target, height: BALL_RADIUS };
  }

  /** Predispone il colpo: piano degli avambracci (bagher) o dei palmi (palleggio). */
  private aim(play: Play, from: Vec3, p: Vec3, v: Vec3): void {
    const pl = this.byIndex(play.player);
    const d = this.desired(play, from);
    pl.controller.throwTarget = { x: d.aim.x, y: d.aim.y };
    if (play.kind === 'bagher') {
      this.strokes.delete(pl.id);
      pl.controller.throwSetUp = { apex: d.apex, height: d.height };
      return;
    }
    const g = this.config.gravity;
    const t = play.time - this.engineRef.time;
    const incoming = { x: v.x, y: v.y, z: v.z - g * t };
    const ball = { x: p.x + v.x * t, y: p.y + v.y * t, z: from.z };
    // Fronte alla spinta: i palmi si inclinano solo in avanti, nel piano in cui le braccia sono precise.
    const dx = d.v.x - incoming.x;
    const dy = d.v.y - incoming.y;
    if (Math.hypot(dx, dy) > 1) {
      play.yaw = Math.atan2(dy, dx);
      play.spot = this.clampSide(spikeBodyTarget(ball, play.yaw, play.offset), play.side);
    }
    this.strokes.set(pl.id, {
      strike: { time: play.time, ball, ...solvePalmImpact(incoming, d.v), hands: ['sx', 'dx'], accel: 0.14, lead: 0.5 },
      arms: this.strokes.get(pl.id)?.arms ?? new PalmStroke(),
      jump: pl.controller.groundedSet ? 0 : VOLLEY_JUMP,
    });
  }

  private drawCombination(side: Side, receiver: number): Combination {
    const mates = this.teamOf(side);
    const s = sideSign(side);
    const designated = mates.length >= 3 ? mates[0].id : null;
    const others = mates.filter((q) => q.id !== receiver);
    const near = [...others].sort((a, b) => Math.abs(a.motion.reference.x) - Math.abs(b.motion.reference.x));
    const setter = designated !== null && designated !== receiver ? designated : near[0].id;
    const attackers = mates.filter((q) => q.id !== setter);
    const set = drawSet(side, this.matchRng);
    // Attacca chi è più vicino al punto di alzata: è quello che può arrivare in tempo.
    const attacker = [...attackers].sort((a, b) => this.distanceTo(a, set) - this.distanceTo(b, set))[0].id;
    const pass = { x: s * (SETTER_DEPTH + 0.3 * gaussian(this.matchRng)), y: 0.5 * gaussian(this.matchRng) };
    const at = this.byIndex(setter).motion.reference;
    const d = Math.hypot(pass.x - at.x, pass.y - at.y);
    if (d > PASS_RUN) {
      pass.x = at.x + ((pass.x - at.x) * PASS_RUN) / d;
      pass.y = at.y + ((pass.y - at.y) * PASS_RUN) / d;
    }
    return { side, setter, attacker, pass, set };
  }

  /** Se all'alzata va un altro uomo, l'attaccante non può essere lui. */
  private adaptCombination(setter: number): void {
    const c = this.combo!;
    if (c.setter === setter) return;
    c.setter = setter;
    if (c.attacker === setter) c.attacker = this.teamOf(c.side).find((q) => q.id !== setter)!.id;
  }

  /**
   * Il pallone prosegue dopo l'apice: il punto di alzata si allontana dalla rete (restando nel
   * rettangolo) quanto basta perché resti nella propria metà campo fino alla quota di un colpo in piedi.
   */
  private keepOnSide(set: SetPlan, from: Vec3, side: Side): void {
    const s = sideSign(side);
    const k = Math.sqrt((set.apex - 2.2) / Math.max(0.05, set.apex - from.z));
    const least = (0.3 + s * from.x * k) / (1 + k);
    set.x = s * clampValue(Math.max(s * set.x, least), SET_CLEAR, 4);
    set.y = clampValue(set.y, -SET_WIDE, SET_WIDE);
    const wide = (5.5 + Math.sign(set.y - from.y) * from.y * k) / (1 + k);
    if (Math.sign(set.y - from.y) * set.y > wide) set.y = Math.sign(set.y - from.y) * wide;
  }

  /** La schiacciata si prepara già mentre l'alzatore aspetta il pallone: la rincorsa richiede tempo. */
  private prepareAttack(c: Combination, set: Play, from: Vec3): void {
    const cfg = this.config;
    const g = cfg.gravity;
    const pl = this.byIndex(c.attacker);
    const def = varySpike(this.matchSpike(pl), this.styleRng);
    const contact = spikeContactPoint(def, cfg.athlete.touchdownKnee, g, pl.hand);
    const velocity = launchToApex(from, c.set, c.set.apex, g);
    const up = velocity.z / g;
    const s = sideSign(c.side);
    let height = Math.min(contact.height, c.set.apex - 0.02);
    const beyond = () => c.set.x + velocity.x * Math.sqrt((2 * (c.set.apex - height)) / g);
    // Il pallone non deve passare la rete prima del colpo: in quel caso si colpisce all'apice.
    if (s * beyond() < 0.35) height = c.set.apex - 0.02;
    const down = Math.sqrt((2 * (c.set.apex - height)) / g);
    const at = { x: beyond(), y: c.set.y + velocity.y * down, z: height };
    const time = set.time + up + down;
    const toNet = c.side === 0 ? 0 : Math.PI;
    const yaw = wrapAngle(toNet + clampValue(wrapAngle(Math.atan2(-at.y, -at.x * 3) - toNet), -0.4, 0.4));
    const body = this.clampSide(spikeBodyTarget(at, yaw, contact.offset), c.side);
    const distance = this.distanceTo(pl, body);
    const standing = isStandingSpike(distance, Math.hypot(velocity.x, velocity.y), def);
    const takeoff = this.takeoffPoint(body, standing, def);
    const need = spikeContactDelay(def) - 0.3 + minTravelTime(this.distanceTo(pl, takeoff), cfg.locomotion.policies.run.limits);
    if (time - this.engineRef.time < need) return;
    const plan: SpikePlan = {
      time,
      contact: at,
      yaw,
      standing,
      takeoff,
      shot: { azimuth: 0, elevation: -0.5, speed: 18 },
      def,
      outgoing: { x: s * -16, y: 0, z: -4 },
      target: null,
    };
    this.attack = { spiker: pl.id, plan };
    pl.controller.spikePlan = plan;
    pl.controller.spike = def;
  }

  /** Schiacciata con il salto che porta il contatto alla quota `SPIKE_CONTACT_HEIGHT`. */
  private matchSpike(pl: Player): SpikeDefinition {
    const g = this.config.gravity;
    const base = spikeContactPoint(SPIKE, this.config.athlete.touchdownKnee, g, pl.hand).height;
    // Il braccio sotto carico resta un poco sotto la posa nominale: il salto compensa.
    const lift = spikeContactLift(SPIKE, g) + SPIKE_CONTACT_HEIGHT + SPIKE_SAG - base;
    return { ...SPIKE, params: { ...SPIKE.params, timing: { ...SPIKE.params.timing, loadDuration: 0.4, airTime: Math.sqrt((8 * lift) / g) } } };
  }

  /**
   * I difensori leggono la rincorsa: punto in cui scende l'alzata e busto dello schiacciatore, non il
   * bersaglio che ha scelto. L'alzatore di ruolo resta a rete.
   */
  private readRunUp(yaws: readonly number[]): void {
    if (this.matchPhase !== 'play' || (!this.attack && !this.digging)) return this.reads.clear();
    if (!this.attack) return;
    const { plan, spiker } = this.attack;
    const attacking = this.sideOf(spiker);
    const mates = this.teamOf(otherSide(attacking));
    const defenders = mates.length >= 3 ? mates.slice(1) : mates;
    const turn = clampValue(wrapAngle(yaws[spiker - 1] - (attacking === 0 ? 0 : Math.PI)), -SPIKE_TURN, SPIKE_TURN);
    const spots = readAttack(plan.contact, turn, otherSide(attacking), defenders.map((q) => this.slots[q.index]));
    this.reads.clear();
    defenders.forEach((q, i) => this.reads.set(q.id, spots[i]));
  }

  /** Terzo tocco in schiacciata: istante e punto d'impatto dal pallone reale. */
  private planSpikeContact(p: Vec3, v: Vec3): boolean {
    const a = this.attack!;
    const c = this.combo!;
    const g = this.config.gravity;
    const apex = v.z > 0 ? p.z + (v.z * v.z) / (2 * g) : p.z;
    const height = Math.min(a.plan.contact.z, apex - 0.01);
    const at = height > 2.5 ? this.contactAt(p, v, height, c.side, Infinity) : null;
    // Il designato, poi i compagni dal più vicino: l'alzata reale può essere lontana da quella voluta.
    const designated = this.byIndex(a.spiker);
    const others = this.teamOf(c.side).filter((q) => q !== designated);
    if (at) others.sort((x, y) => this.distanceTo(x, at) - this.distanceTo(y, at));
    const found = at ? [designated, ...others].map((pl) => this.reachSpike(pl, at)).find((r) => r !== null) : undefined;
    if (!at || !found) {
      this.strokes.delete(designated.id);
      this.clearAttack();
      return false;
    }
    const { pl, contact, body } = found;
    if (pl !== designated) {
      this.release(designated);
      this.strokes.delete(designated.id);
      a.spiker = c.attacker = pl.id;
      pl.controller.spikePlan = a.plan;
      pl.controller.spike = a.plan.def;
    }
    a.plan.time = this.engineRef.time + at.time;
    a.plan.contact = { x: at.x, y: at.y, z: height };
    if (!pl.controller.airborne) a.plan.takeoff = this.takeoffPoint(body, a.plan.standing, a.plan.def);
    pl.technique = 'schiacciata';
    this.play = { player: pl.id, side: c.side, touch: 3, kind: 'spike', time: a.plan.time, offset: contact.offset, yaw: a.plan.yaw, spot: body };
    this.interceptorId = pl.id;
    this.destinationId = null;
    const d = this.desired(this.play, a.plan.contact);
    const incoming = { x: v.x, y: v.y, z: v.z - g * at.time };
    const impact = solvePalmImpact(incoming, d.v);
    // Busto rivolto verso la spinta e corpo dove il braccio arriva al pallone con quel palmo.
    const toNet = c.side === 0 ? 0 : Math.PI;
    const turn = clampValue(wrapAngle(Math.atan2(impact.normal[1], impact.normal[0]) - toNet), -SPIKE_TURN, SPIKE_TURN);
    const yaw = pl.controller.airborne ? a.plan.yaw : wrapAngle(toNet + turn);
    const shift = spikeOffsetShift(impact.normal, yaw, pl.hand === 'right' ? 'dx' : 'sx');
    const offset = { x: contact.offset.x + shift.x, y: contact.offset.y + shift.y };
    const spot = this.clampSide(spikeBodyTarget(at, yaw, offset), c.side);
    a.plan.yaw = this.play.yaw = yaw;
    a.plan.offset = this.play.offset = offset;
    this.play.spot = spot;
    if (!pl.controller.airborne) a.plan.takeoff = this.takeoffPoint(spot, a.plan.standing, a.plan.def);
    a.plan.outgoing = d.v;
    a.plan.shot = {
      azimuth: wrapAngle(a.plan.yaw - Math.atan2(d.v.y, d.v.x)),
      elevation: Math.atan2(d.v.z, Math.hypot(d.v.x, d.v.y)),
      speed: Math.hypot(d.v.x, d.v.y, d.v.z),
    };
    this.strokes.set(pl.id, {
      strike: { time: a.plan.time, ball: a.plan.contact, normal: impact.normal, speed: impact.speed * SPIKE_DRIVE, hands: [pl.hand === 'right' ? 'dx' : 'sx'], accel: 0.12, lead: 0.3 },
      arms: this.strokes.get(pl.id)?.arms ?? new PalmStroke(),
      jump: 0,
    });
    return true;
  }

  /** L'uomo può arrivare a schiacciare il pallone in `at`? Restituisce anche dove deve portare il corpo. */
  private reachSpike(pl: Player, at: { time: number; x: number; y: number }) {
    const { plan, spiker } = this.attack!;
    const c = this.combo!;
    if (pl.id === this.lastToucher || (pl.controller.airborne && pl.id !== spiker)) return null;
    const contact = spikeContactPoint(plan.def, this.config.athlete.touchdownKnee, this.config.gravity, pl.hand);
    const body = this.clampSide(spikeBodyTarget(at, plan.yaw, contact.offset), c.side);
    const run = this.config.locomotion.policies.run.limits;
    const late = pl.controller.airborne
      ? this.distanceTo(pl, body) > SPIKE_REACH + run.maxSpeed * at.time * 0.5
      : minTravelTime(Math.max(0, this.distanceTo(pl, this.takeoffPoint(body, plan.standing, plan.def)) - SPIKE_REACH), run) >
        Math.max(0, at.time - spikeContactDelay(plan.def));
    return late ? null : { pl, contact, body };
  }

  /** Primo contatto di un uomo col pallone: conta il tocco e controlla i falli. */
  private touch(pl: Player, p: Vec3, v: Vec3, platform: boolean): void {
    const e = this.engineRef;
    const side = this.sideOf(pl.id);
    const play = this.play?.player === pl.id ? this.play : null;
    const spiking = this.attack?.spiker === pl.id && pl.controller.airborne;
    // `platform`: il pallone ha toccato avambracci uniti o palmi; altrimenti è un tocco col corpo.
    const kind: HitKind = !platform ? 'body' : spiking ? 'spike' : (play?.kind ?? 'bagher');
    const double = this.lastContact.player === pl.id;
    this.digging = false;
    this.touches = side === this.possession ? this.touches + 1 : 1;
    this.possession = side;
    this.lastToucher = pl.id;
    this.lastSide = side;
    this.lastEventTime = e.time;
    this.throwerId = pl.id;
    this.passes++;
    if (kind !== 'body') this.techniqueCounts[kind === 'spike' ? 'schiacciata' : kind]++;
    const hit: HitRecord = { time: e.time, rally: this.rally, player: pl.id, side, touch: this.touches, kind, grounded: kind === 'palleggio' && !pl.controller.airborne && this.strokes.get(pl.id)?.jump === 0, from: p, velocity: v };
    this.hits.push(hit);
    this.touching.set(pl.id, { hit, last: e.time });
    if (play || spiking) this.play = null;
    this.recordBallEvent('pass', kind === 'body' ? undefined : kind, { thrower: pl.id });
    if (double) this.endRally('doubleTouch', p);
    else if (this.touches > 3) this.endRally('fourTouches', p);
  }

  /** Fine dell'urto: l'uscita è quella lasciata dal solver. */
  private leave(pl: Player, hit: HitRecord, p: Vec3, v: Vec3): void {
    hit.velocity = v;
    const e = this.engineRef;
    if (hit.kind === 'spike' && this.attack) {
      const { plan } = this.attack;
      const speed = Math.hypot(v.x, v.y, v.z);
      this.spikes.push({
        tick: e.tick,
        player: pl.id,
        hitter: pl.hand,
        target: null,
        standing: plan.standing,
        ball: hit.from,
        hand: e.sitePosition(pl.palmSites[pl.hand === 'right' ? 1 : 0]),
        handSpeed: spikeHandSpeed(speed, plan.def),
        yaw: plan.yaw,
        planned: plan.shot,
        shot: { azimuth: wrapAngle(plan.yaw - Math.atan2(v.y, v.x)), elevation: Math.atan2(v.z, Math.hypot(v.x, v.y)), speed },
        gazeError: 0,
      });
      this.attack = null;
      pl.controller.spikePlan = null;
      this.digging = true;
    }
    if (hit.kind === 'spike' || this.touches >= 3) this.combo = null;
    this.previousBall = p;
    this.needsPlan = true;
  }

  /** Contatti reali uomo–pallone del passo precedente. */
  private observeTouches(by: number[], platforms: number[], p: Vec3, v: Vec3): void {
    const now = this.engineRef.time;
    this.team.forEach((pl, i) => {
      const current = this.touching.get(pl.id);
      if (by[i] > 0 && this.matchPhase === 'play') {
        if (current) current.last = now;
        else if (this.lastContact.player === pl.id && now - this.lastContact.time < SAME_TOUCH) {
          const hit = this.hits.at(-1)!;
          this.touching.set(pl.id, { hit, last: now });
        } else this.touch(pl, p, v, platforms[i] > 0);
        this.lastContact = { player: pl.id, time: now };
      } else if (current && now - current.last > CONTACT_END) {
        this.touching.delete(pl.id);
        if (this.matchPhase === 'play') this.leave(pl, current.hit, p, v);
      }
    });
  }

  /** Braccia del colpo di palmo e salto del palleggio, sopra i riferimenti del gesto di base. */
  private stroke(pl: Player, targets: Record<string, number>, shoulderL: Vec3, shoulderR: Vec3, rotation: ArrayLike<number>, yaw: number): void {
    const now = this.engineRef.time;
    const before = this.shoulders.get(pl.id) ?? [shoulderL, shoulderR];
    this.shoulders.set(pl.id, [shoulderL, shoulderR]);
    const st = this.strokes.get(pl.id);
    const t = st ? now - st.strike.time : Infinity;
    this.engineRef.setPalm(!!st && st.strike.hands.includes('sx') && Math.abs(t) < 0.2, !!st && st.strike.hands.includes('dx') && Math.abs(t) < 0.2, pl.index);
    if (!st) return;
    if (t > PALM_RELEASE) {
      this.strokes.delete(pl.id);
      return;
    }
    const ff = (this.feedforward ??= athleteFeedforward(this.engineRef, ''));
    const dt = this.config.dt;
    const rate = (a: Vec3, b: Vec3): Vec3 => ({ x: (a.x - b.x) / dt, y: (a.y - b.y) / dt, z: (a.z - b.z) / dt });
    if (st.jump > 0 && Math.abs(t) < JUMP_HALF) {
      const u = t / JUMP_HALF;
      targets.a_root_z = (targets.a_root_z ?? 0) + st.jump * (1 - u * u) + (ff.a_root_z ?? 0) * ((-2 * st.jump * u) / JUMP_HALF);
    }
    st.arms.apply(targets, ff, st.strike, now, {
      yaw,
      rotation,
      shoulders: { sx: shoulderL, dx: shoulderR },
      shoulderVelocity: { sx: rate(shoulderL, before[0]), dx: rate(shoulderR, before[1]) },
      palms: { sx: this.engineRef.palmNormal(pl.index, 0), dx: this.engineRef.palmNormal(pl.index, 1) },
      joints: st.strike.hands.length > 1 ? undefined : { sx: this.armAngles(pl, 'sx'), dx: this.armAngles(pl, 'dx') },
    }, dt);
  }

  private armAngles(pl: Player, hand: 'sx' | 'dx'): PalmArm {
    return this.engineRef.jointAngles(pl.index, PALM_JOINTS.map((n) => `${n}_${hand}`)) as PalmArm;
  }

  private endRally(reason: PointReason, p: Vec3): void {
    let winner: Side | null = null;
    if (reason === 'in') winner = otherSide(sideOfX(p.x));
    else if (this.lastSide !== null) winner = otherSide(this.lastSide);
    if (winner !== null) this.score[winner]++;
    this.points.push({ rally: this.rally, side: winner, reason, at: p });
    this.matchPhase = 'dead';
    this.phaseSince = this.engineRef.time;
    this.lossCounts.floor++;
    this.play = null;
    this.combo = null;
    this.clearAttack();
    this.digging = false;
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
    }
  }

  private nextRally(): void {
    const e = this.engineRef;
    const serve = this.drawServe();
    this.recordBallEvent('retired', e.retireBall(this.generation) ?? undefined);
    e.respawnBall(serve.from);
    e.strikeBall(serve.velocity);
    this.generation++;
    this.rally++;
    this.net.reset();
    this.recordBallEvent('respawned');
    this.sendAll({ type: 'BALL_RESPAWNED', generation: this.generation });
    this.startRally(serve.from);
  }

  private move(pl: Player, phase: JugglePhase): { intent: MotionIntent; run: boolean } {
    const now = this.engineRef.time;
    const read = this.play?.player === pl.id ? undefined : this.reads.get(pl.id);
    if (read) return this.travel(pl, read, Math.max(0, (this.attack?.plan.time ?? now) - now), 0.1);
    const attack = this.attack?.spiker === pl.id ? this.attack.plan : null;
    if (attack && (isSpikePhase(phase) || attack.time - now <= spikeContactDelay(attack.def) + 0.6)) {
      return { intent: this.runUp(pl, attack, phase), run: false };
    }
    if (attack && this.play?.player !== pl.id) {
      return this.travel(pl, { ...attack.takeoff, yaw: attack.yaw }, Math.max(0, attack.time - now - spikeContactDelay(attack.def) - 0.2), 0.1);
    }
    const play = this.play?.player === pl.id ? this.play : null;
    if (play && play.kind !== 'spike') {
      const left = play.time - now - (play.kind === 'bagher' ? bagherLeads(this.config.bagher).crouch : 0.6);
      return this.travel(pl, play.spot, Math.max(0, left), 0.05);
    }
    const i = pl.index;
    let to = this.slots[i];
    const c = this.matchPhase === 'play' && this.combo?.side === this.sideOf(pl.id) ? this.combo : null;
    if (c && c.setter === pl.id && this.touches === (this.possession === c.side ? 1 : 0)) to = { ...c.pass, yaw: wrapAngle(c.side === 0 ? Math.PI : 0) };
    const d = this.distanceTo(pl, to);
    return this.travel(pl, to, d > 1 ? 1 : d / this.config.locomotion.policies.receive.limits.maxSpeed + 0.1, 0.1);
  }

  override tick(): boolean {
    if (this.state !== 'running') return false;
    const t0 = performance.now();
    const e = this.engineRef;
    const cfg = this.config;
    const team = this.team;
    const contacts = e.observeContacts(true);
    this.lastContacts.length = 0;
    this.lastContacts.push(...contacts.samples);
    e.restoreHandContact();
    let p = e.ballPosition();
    let v = e.ballVelocity();
    const poses = team.map((pl) => pl.root.measuredPose());
    const frames = team.map((pl, i) => pl.advanceLocomotion(poses[i]));

    const touching = this.net.touching;
    const force = this.net.step(p, v, cfg.dt);
    e.setBallExternalForce(force);
    if (this.net.touching && !touching) this.netTouches++;
    this.referee(p, contacts.ballFloor);
    const netLeft = touching && !this.net.touching;

    this.observeTouches(contacts.bodyBallBy!, contacts.platformBallBy!, p, v);
    if (this.matchPhase === 'play') {
      // A contatto in corso la traiettoria non è ancora definita: si pianifica alla fine dell'urto.
      if ((this.needsPlan || netLeft) && !this.touching.size) {
        this.needsPlan = false;
        this.plan(p, v);
      }
      const play = this.play;
      if (play && e.time > play.time + MISS_WINDOW && !this.touching.size) {
        const pl = this.byIndex(play.player);
        const at = bodyPointToWorld(pl.root.measuredPose(), play.offset);
        this.misses.push({ rally: this.rally, player: play.player, kind: play.kind, touch: play.touch, distance: Math.hypot(p.x - at.x, p.y - at.y), airborne: pl.controller.airborne, phase: pl.phase });
        this.play = null;
        this.clearAttack();
      }
      if (this.attack && e.time > this.attack.plan.time + 0.3) this.clearAttack();
      if (e.time - this.lastEventTime > DEAD_TIMEOUT) this.endRally(insideCourt(p) ? 'in' : 'out', p);
    }
    this.previousBall = p;

    const play = this.play;
    const attack = this.attack;
    this.readRunUp(poses.map((pose) => pose.yaw));
    const timeToCatch = play ? play.time - e.time : Infinity;
    this.timeToCatch = timeToCatch;
    const phaseBefore = team.map((pl) => pl.phase ?? 'raising');
    const pre = team.map((pl, i) => {
      pl.updateFeet(contacts);
      const mine = this.touching.has(pl.id);
      if (pl.armSolver) pl.armSolver.bodyYaw = poses[i].yaw;
      return pl.controller.compute(pl.input(phaseBefore[i], { p, v }, mine ? { ...contacts, handBall: true } : contacts, poses[i], frames[i]));
    });
    team.forEach((pl) => {
      const mine = this.touching.get(pl.id)?.hit ?? null;
      const role = play?.player === pl.id ? play : null;
      const spiking = attack?.spiker === pl.id;
      // Chi difende unisce le mani in anticipo, al posto che ha letto.
      const read = this.reads.get(pl.id);
      const defending = !!read;
      if (defending && !role) {
        if (pl.technique !== 'bagher') {
          pl.technique = 'bagher';
          pl.receptionYaw = read.yaw;
          pl.controller.prepareBagher();
        }
      } else if (!role && !spiking && !mine && pl.technique !== 'palleggio') this.release(pl);
      let timeToPlatform = Infinity;
      if (pl.technique === 'bagher') {
        if (role) {
          pl.receptionYaw = role.yaw;
          pl.controller.planBagher(e.time, p, v, role.yaw);
          const left = role.time - e.time;
          if (this.distanceTo(pl, role.spot) <= ON_SPOT || isBagherPhase(pl.phase) || left <= bagherLeads(cfg.bagher).strike + 0.15) timeToPlatform = left;
        } else if (read && attack) {
          const a = attack.plan;
          pl.receptionYaw = read.yaw;
          const shot = launchOverNet(a.contact, read, this.net.height, cfg.gravity, 14).v;
          pl.controller.throwTarget = { x: sideSign(this.sideOf(pl.id)) * 2, y: 0 };
          pl.controller.throwSetUp = { apex: 5, height: VOLLEY_HEIGHT };
          pl.controller.planBagher(a.time, a.contact, shot, read.yaw);
          const left = a.time + DIG_DELAY - e.time;
          if (this.distanceTo(pl, read) <= ON_SPOT || isBagherPhase(pl.phase) || left <= bagherLeads(cfg.bagher).strike + 0.15) timeToPlatform = left;
        } else if (read) timeToPlatform = 0.2;
      }
      const active = !!role || !!mine || spiking || defending;
      const bagher = pl.technique === 'bagher' || mine?.kind === 'bagher';
      pl.send({
        type: 'TICK',
        obs: {
          tick: e.tick,
          time: e.time,
          ballZ: p.z,
          ballVz: v.z,
          handBall: !!mine,
          grip: false,
          ballFloor: contacts.ballFloor,
          releaseReady: false,
          timeToCatch: Infinity,
          catchUnreachable: false,
          ballFar: false,
          gait: pl.locomotion.observation(),
          lowPlay: true,
          standDown: !active,
          ...(bagher ? { bagher: true, timeToPlatform: mine ? 0 : timeToPlatform, platformBall: mine?.kind === 'bagher' } : {}),
          ...(spiking ? { timeToSpike: this.timeToSpike(pl.phase ?? 'raising') } : {}),
        },
      });
    });

    team.forEach((pl, i) => {
      const phase = pl.phase ?? 'raising';
      const changed = phase !== phaseBefore[i];
      pl.posture = pl.controller.airborne ? 'hold' : postureFor(phase, pl.controller.gesture, pl.controller.bagher);
      let { intent, run } = this.move(pl, phase);
      if (pl.mode === 'manual') intent = pl.manualIntent;
      pl.intentKind = pl.mode === 'manual' ? 'manual' : play?.player === pl.id || attack?.spiker === pl.id ? 'intercept' : 'formation';
      if (run && !pl.controller.airborne && !isBagherPhase(phase) && !isSpikePhase(phase)) pl.posture = 'run';
      let policy: MotionPolicy = pl.mode === 'manual' ? { ...cfg.locomotion.policies[pl.posture], limits: cfg.locomotion.manual } : cfg.locomotion.policies[pl.posture];
      // Con la schiacciata in volo ci si allunga sul pallone anche a braccia già unite.
      if (this.digging && play?.player === pl.id && pl.mode !== 'manual') policy = { ...policy, limits: MATCH_RUN };
      const ref = pl.motion.reference;
      const vRef = pl.motion.velocity;
      const flight = this.leapMotion(pl, phase);
      const plant = !flight && phase === 'takeoff' && attack?.spiker === pl.id;
      const shaped = flight ?? (plant ? { intent, limits: cfg.locomotion.policies.run.limits } : pl.locomotion.plan(intent, policy, ref, Math.hypot(vRef.vx, vRef.vy)));
      const motion: MotionOutput = pl.motion.update(e.tick, poses[i], shaped.intent, shaped.limits, cfg.dt);
      const out = changed ? pl.controller.compute(pl.input(phase, { p, v }, contacts, poses[i], frames[i]), true) : pre[i];
      const targets = { ...out.command.jointTargets };
      const input = pl.input(phase, { p, v }, contacts, poses[i], frames[i]);
      this.stroke(pl, targets, input.shoulderLeft, input.shoulderRight, input.torsoRotation!, poses[i].yaw);
      pl.actuate(targets);
      e.setPlatform(this.matchPhase === 'play' && (phase === 'platform' || phase === 'crouch' || phase === 'strike' || phase === 'impact'), pl.index);
      e.applyActuation({ tick: out.command.tick, jointTargets: pl.root.commands(motion, frames[i].sway) });
    });

    this.advanceRally(p);
    e.applyGroundBallDrag(cfg.ball.airDensity, cfg.ball.dragCoefficient, cfg.ball.radius);
    const bad0 = e.findNonFinite();
    const warnBefore = e.instabilityWarnings().count;
    if (!bad0) e.step();
    const warn = e.instabilityWarnings();
    const bad = bad0 ?? e.findNonFinite() ?? (warn.count > warnBefore ? `avviso MuJoCo "${warn.text}"` : null);
    if (bad) this.sendAll({ type: 'DIVERGED', message: `Valore non finito nel solver: ${bad} (tick ${e.tick})` });
    for (const pl of team) this.telemetry.countStates(pl.paths);
    this.telemetry.tickDurationsMs.push(performance.now() - t0);
    return this.state === 'running';
  }

  /** A palla morta: attesa a terra, schieramento sul nuovo cerchio e nuovo lancio. */
  private advanceRally(p: Vec3): void {
    const now = this.engineRef.time;
    const recoveries = this.team.map((pl) => pl.recovery);
    const ready = recoveries.includes('respawn') && !recoveries.includes('dropping') && !recoveries.includes('grounded');
    if (this.matchPhase === 'dead') {
      if (ready) {
        this.drawFormation();
        this.matchPhase = 'reposition';
        this.phaseSince = now;
      } else if (now - this.phaseSince > DEAD_TIMEOUT && p.z > 0.5) {
        // Pallone fermo in alto (sul cavo o sui pali): si passa comunque al lancio successivo.
        this.engineRef.strikeBall({ x: p.x < 0 ? -1 : 1, y: 0, z: 0 });
        this.phaseSince = now;
      }
    } else if (this.matchPhase === 'reposition') {
      const placed = this.team.every((pl, i) => this.distanceTo(pl, this.slots[i]) < 0.5);
      if (ready && (placed || now - this.phaseSince > REPOSITION_TIMEOUT)) this.nextRally();
    }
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
    };
  }

  override status(): SimulationStatus & { match: MatchStatus } {
    const s = super.status();
    return {
      ...s,
      // Ampiezza da inquadrare: la seconda linea, non un cerchio.
      formationRadius: 6,
      interceptor: this.play?.player ?? null,
      players: s.players.map((pl, i) => ({ ...pl, slot: this.slots[i], slotDistance: Math.hypot(pl.x - this.slots[i].x, pl.y - this.slots[i].y) })),
      match: this.matchStatus,
    };
  }

  override teamOverlay() {
    return super.teamOverlay().map((o, i) => ({ ...o, slot: this.slots[i] }));
  }
}
