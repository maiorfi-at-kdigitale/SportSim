/**
 * Stato locomotorio di UN atleta (livello applicativo, sopra l'integratore generico `planarMotion.ts`).
 *
 * Orchestra, per tick fisso:
 *  1. intenzione → andatura (`plan`): la velocità RICHIESTA (dopo la politica) sceglie camminata
 *     (≤ soglia, 4 km/h: direzione libera a 360°, orientamento dell'intenzione) o corsa (> soglia:
 *     prima il ri-orientamento verso la direzione di viaggio con traslazione limitata, poi la corsa);
 *  2. fase e appoggi (`advance`): fase integrata persistente φ (cadenza dal moto REALIZZATO, cioè dal
 *     riferimento integrato con i limiti che il root insegue), piedi ancorati nel mondo in appoggio e
 *     oscillazione verso il punto d'atterraggio previsto; miscela continua tra attesa, camminata e corsa;
 *  3. postura (`frame.posture`): bacino abbassato e indietro, busto in avanti, braccia davanti e
 *     leggermente flesse, che il controllore compone con l'autorità del fondamentale.
 *
 * Nessuno stato condiviso fra atleti: ogni `Player` ha la propria istanza. Pausa: se `advance` non viene
 * chiamato nulla cambia. `reset` riporta l'attesa con i piedi dove sono.
 */
import type { SimulationConfig } from '../model/config';
import {
  applyPolicy,
  localToWorld,
  worldToLocal,
  wrapAngle,
  type Heading,
  type MotionIntent,
  type MotionLimits,
  type MotionOutput,
  type MotionPolicy,
  type PlanarPose,
} from '../locomotion/planarMotion';
import { ANKLE_HEIGHT, type GaitTargets } from './gait';
import {
  extrapolatePelvis,
  footPsi,
  gaitArms,
  gaitTargetsFrom,
  landingTarget,
  nominalFoot,
  pelvisSway,
  SIDES,
  STANCE_PRELOAD,
  stepParams,
  swingFoot,
  type ArmReference,
  type FootPose,
  type FootSide,
  type FootState,
  type Foothold,
  type GaitWeights,
  type PelvisMotion,
  type StepParams,
} from './stepping';

/** Andatura realizzata (regione `locomotion` della statechart, HUD e telemetria). */
export type LocomotionMode = 'ready' | 'walking' | 'turning' | 'running' | 'braking' | 'jumping';
export const LOCOMOTION_MODES: readonly LocomotionMode[] = ['ready', 'walking', 'turning', 'running', 'braking', 'jumping'];

/** Osservazione per la statechart: andatura e appoggio del generatore di passo di questo atleta. */
export interface LocomotionObservation {
  mode: LocomotionMode;
  /** 'both' = doppio appoggio, null = volo. */
  support: 'sx' | 'dx' | 'both' | null;
  stanceProgress: number | null;
}

/** Postura dell'andatura da comporre con il fondamentale. */
export interface LocomotionPosture {
  /** Inclinazione in avanti del busto [rad]. */
  trunkLean: number;
  /** Braccia (sinistro, destro) quando il fondamentale non le comanda. */
  arms: [ArmReference, ArmReference];
  /**
   * Peso [0, 1] con cui la testa torna neutra (sguardo avanti, come nel video di corsa) invece della
   * leggera estensione di riposo del fondamentale; vale solo quando lo sguardo non segue il pallone.
   */
  headLevel: number;
}

/** Riferimenti del tick: gambe/bacino ora e dopo `h` (feedforward), postura, oscillazione laterale del bacino. */
export interface LocomotionFrame {
  /** `clamped`: scarto imposto dai limiti d'escursione per piede [m]. */
  now: GaitTargets & { clamped: Record<FootSide, number> };
  ahead: GaitTargets;
  h: number;
  posture: LocomotionPosture;
  /** Spostamento laterale del bacino (trasferimento del peso) nel mondo, da sommare al riferimento del root. */
  sway: { x: number; y: number; vx: number; vy: number };
  /** Scarto imposto dai limiti d'escursione alle caviglie in appoggio [m] (0 = nessuno). */
  stanceClamp: number;
  params: StepParams;
}

/** Esito della pianificazione: intenzione e limiti da passare all'integratore generico. */
export interface LocomotionPlan {
  intent: MotionIntent;
  limits: MotionLimits;
  /** Velocità richiesta (dopo la politica) [m/s] e direzione di viaggio nel mondo [rad] (null se ferma). */
  requestedSpeed: number;
  travelDirection: number | null;
  /** Corsa richiesta (velocità > soglia) e corpo già allineato alla direzione di viaggio. */
  run: boolean;
  aligned: boolean;
}

/** Scarto d'escursione del piede d'appoggio oltre cui si stacca in anticipo (con l'altro piede a terra) [m]. */
const EARLY_LIFT_CLAMP = 0.01;
/** Velocità massima di spostamento del punto d'atterraggio di un piede in volo [m/s, rad/s]. */
const TARGET_RATE = 2.0;
const TARGET_YAW_RATE = 4.0;
/** Velocità laterale desiderata oltre cui, all'avvio, si sceglie il piede guida [m/s]. */
const LEAD_LATERAL_SPEED = 0.15;
/** Velocità realizzata fino a cui vale la scelta del piede guida (avvio) [m/s]. */
const LEAD_MAX_SPEED = 0.35;
/** Scarto del piede d'appoggio che raddoppia la cadenza (vedi `advance`) [m]. */
const BOOST_CLAMP = 0.02;
/** Variazione massima dell'accelerazione della fase [1/s]. */
const BOOST_RATE = 15;
/** Variazione massima della velocità che regola cadenza e postura [m/s²]. */
const PLAN_ACCEL = 6;
/** Anticipo della velocità usata per la cadenza [s]. */
const CADENCE_LEAD = 0.3;
const ZERO_MOTION: PelvisMotion = { vx: 0, vy: 0, wantX: 0, wantY: 0, accel: 0, wz: 0 };
const H = 0.004;

const approach = (x: number, goal: number, step: number) => (x < goal ? Math.min(goal, x + step) : Math.max(goal, x - step));

export class AthleteLocomotion {
  private phi = 0;
  private feet!: Record<FootSide, FootState>;
  private prevPsi: Record<FootSide, number> = { sx: 0, dx: 0.5 };
  /** Velocità (mondo) che regola cadenza, larghezza dei passi e postura: anticipata e a variazione limitata. */
  private vPlan = { x: 0, y: 0 };
  /** Accelerazione corrente della fase (≥ 1). */
  private boost = 1;
  private weights: GaitWeights = { ready: 1, run: 0 };
  private runCycle = false;
  private lastTick = -1;
  private frameRef: LocomotionFrame | null = null;
  // Pianificazione.
  private runRequested = false;
  private alignedRef = false;
  private latch: { key: string; dir: number } | null = null;
  private restoreYaw: number | null = null;
  /** Andatura realizzata nell'ultimo tick. */
  mode: LocomotionMode = 'ready';
  /** Ultimo piano calcolato (diagnostica e HUD). */
  lastPlan: LocomotionPlan | null = null;

  constructor(
    private readonly config: SimulationConfig,
    pose: PlanarPose,
    feet?: Record<FootSide, Foothold>,
  ) {
    this.reset(pose, feet);
  }

  private get gc() {
    return this.config.locomotion.gait;
  }

  /** Attesa, fase azzerata, piedi in appoggio dove sono (o nella posa nominale). */
  reset(pose: PlanarPose, feet?: Record<FootSide, Foothold>): void {
    this.phi = 0;
    this.vPlan = { x: 0, y: 0 };
    this.boost = 1;
    this.weights = { ready: 1, run: 0 };
    this.runCycle = false;
    this.lastTick = -1;
    this.frameRef = null;
    this.runRequested = false;
    this.alignedRef = false;
    this.latch = null;
    this.restoreYaw = null;
    this.mode = 'ready';
    this.lastPlan = null;
    const p = stepParams(this.gc, this.weights, { x: 0, y: 0 }, 0);
    const hold = (side: FootSide): Foothold => {
      if (feet) return { ...feet[side] };
      const off = localToWorld(nominalFoot(this.gc, side, p, 0), pose.yaw);
      return { x: pose.x + off.x, y: pose.y + off.y, yaw: pose.yaw };
    };
    this.feet = {
      sx: { phase: 'stance', anchor: hold('sx'), target: hold('sx'), liftPsi: 0 },
      dx: { phase: 'stance', anchor: hold('dx'), target: hold('dx'), liftPsi: 0 },
    };
    this.prevPsi = { sx: footPsi(0, 'sx'), dx: footPsi(0, 'dx') };
  }

  get frame(): LocomotionFrame | null {
    return this.frameRef;
  }

  /** Orientamento a cui il corpo torna dopo una corsa (o quello corrente se non ne sta recuperando uno). */
  homeYaw(current: number): number {
    return this.restoreYaw ?? current;
  }

  get aligned(): boolean {
    return this.alignedRef;
  }

  /** Fase di passo integrata [passi] (diagnostica e test). */
  get stepPhase(): number {
    return this.phi;
  }

  get gaitWeights(): Readonly<GaitWeights> {
    return this.weights;
  }

  /** Stato dei piedi (copia, diagnostica e test). */
  get footStates(): Record<FootSide, FootState> {
    return structuredClone(this.feet);
  }

  observation(): LocomotionObservation {
    const f = this.frameRef;
    if (!f) return { mode: this.mode, support: 'both', stanceProgress: null };
    return { mode: this.mode, support: f.now.support, stanceProgress: f.now.stanceProgress };
  }

  /**
   * Intenzione → intenzione e limiti per l'integratore generico. `intent` è già filtrata dalla politica
   * (`applyPolicy`); `ref` è il riferimento corrente del corpo e `refSpeed` la sua velocità.
   */
  plan(raw: MotionIntent, policy: MotionPolicy, ref: PlanarPose, refSpeed: number): LocomotionPlan {
    const gc = this.gc;
    const thr = gc.walkRunThreshold;
    const lim = policy.limits;
    // Direzione locale «agganciata» quando il comando (grezzo, prima della politica) cambia: durante il
    // ri-orientamento della corsa non insegue lo yaw che cambia (niente inseguimento circolare), e le
    // fasi in cui la postura impone l'arresto non la riagganciano. In camminata vale il riferimento
    // locale vivo dell'integratore (che segue lo yaw): non si impone alcuna rotazione.
    if (raw.kind === 'move' && raw.frame === 'local' && Number.isFinite(raw.direction)) {
      const key = `${raw.direction}|${raw.speed}`;
      if (!this.latch || this.latch.key !== key) this.latch = { key, dir: ref.yaw + raw.direction };
    } else this.latch = null;
    // Il comando grezzo chiede di correre (indipendentemente dai limiti temporanei della postura).
    const rawRun = this.request(raw, { ...lim, maxSpeed: Infinity }, ref).run;
    const intent = applyPolicy(raw, policy);
    const heading0: Heading = intent.heading ?? { mode: 'hold' };
    const req = this.request(intent, lim, ref);
    const speed = req.speed;
    let dir = req.dir;
    const eligible = req.run && policy.translate && policy.rotate;
    const run = eligible && dir !== null;
    let heading: Heading = heading0;
    let maxSpeed: number;
    let out: MotionIntent = intent;
    const keep = heading0.mode === 'yaw' && heading0.keep === true;
    if (run && dir !== null && keep) {
      const travel = intent.kind === 'move' && intent.frame === 'local' && this.latch ? this.latch.dir : dir;
      this.alignedRef = true;
      maxSpeed = lim.maxSpeed;
      out = intent.kind === 'move' ? { kind: 'move', direction: travel, frame: 'world', speed: intent.speed, heading } : intent;
      dir = travel;
    } else if (run && dir !== null) {
      const travel = intent.kind === 'move' && intent.frame === 'local' && this.latch ? this.latch.dir : dir;
      const err = Math.abs(wrapAngle(travel - ref.yaw));
      this.alignedRef = this.alignedRef ? err <= gc.alignExit : err <= gc.alignEnter;
      if (this.restoreYaw === null && heading0.mode === 'hold') this.restoreYaw = ref.yaw;
      heading = { mode: 'yaw', yaw: travel };
      // Prima l'allineamento: traslazione frenata (camminata) finché il corpo non guarda dove va.
      maxSpeed = this.alignedRef ? lim.maxSpeed : Math.min(lim.maxSpeed, thr * Math.max(gc.turnSpeedFloor, Math.cos(err)));
      out = intent.kind === 'move' ? { kind: 'move', direction: travel, frame: 'world', speed: intent.speed, heading } : { ...intent, heading };
      dir = travel;
    } else {
      this.alignedRef = false;
      maxSpeed = Math.min(lim.maxSpeed, thr);
      if (refSpeed > thr + 1e-6 && !keep) {
        // Frenata da corsa: si continua a guardare la direzione di viaggio (niente corsa di lato/all'indietro).
        heading = { mode: 'hold' };
      } else if (heading0.mode === 'hold' && this.restoreYaw !== null && policy.rotate && !rawRun) {
        // Ritorno all'orientamento precedente la corsa (quello del fondamentale) a velocità di camminata.
        heading = { mode: 'yaw', yaw: this.restoreYaw };
        if (Math.abs(wrapAngle(this.restoreYaw - ref.yaw)) < 0.01) this.restoreYaw = null;
      } else if (heading0.mode !== 'hold' && !rawRun) this.restoreYaw = null;
      out = { ...intent, heading };
    }
    this.runRequested = run;
    this.lastPlan = {
      intent: out,
      limits: { ...lim, maxSpeed },
      requestedSpeed: speed,
      travelDirection: dir,
      run,
      aligned: this.alignedRef,
    };
    return this.lastPlan;
  }

  /**
   * Velocità richiesta, direzione di viaggio nel mondo e intenzione di corsa di un'intenzione con i
   * limiti dati. `goTo` senza velocità esplicita: velocità di frenata, corsa solo oltre `minRunDistance`.
   */
  private request(intent: MotionIntent, lim: MotionLimits, ref: PlanarPose): { speed: number; dir: number | null; run: boolean } {
    const thr = this.gc.walkRunThreshold;
    const vmax = Math.max(0, lim.maxSpeed);
    if (intent.kind === 'move') {
      if (!Number.isFinite(intent.direction) || !Number.isFinite(intent.speed)) return { speed: 0, dir: null, run: false };
      const speed = Math.min(Math.max(0, intent.speed), vmax);
      const dir = intent.frame === 'local' ? ref.yaw + intent.direction : intent.direction;
      return { speed, dir, run: speed > thr };
    }
    if (intent.kind === 'goTo' && Number.isFinite(intent.target.x) && Number.isFinite(intent.target.y)) {
      const dx = intent.target.x - ref.x;
      const dy = intent.target.y - ref.y;
      const d = Math.max(0, Math.hypot(dx, dy) - Math.max(0, intent.arriveRadius ?? 0.005));
      const implicit = intent.speed === undefined;
      const brake = Math.sqrt(2 * Math.max(0, lim.maxDeceleration) * d);
      const speed = Math.min(vmax, implicit ? Infinity : Math.max(0, intent.speed ?? 0), brake);
      const dir = d > 1e-6 ? Math.atan2(dy, dx) : null;
      // Senza velocità esplicita i piccoli riposizionamenti si camminano (la velocità di frenata non è un'intenzione di corsa).
      const run = speed > thr && dir !== null && !(implicit && d < this.gc.minRunDistance);
      return { speed, dir, run };
    }
    return { speed: 0, dir: null, run: false };
  }

  /**
   * Avanza fase, andatura e piedi di un tick (una sola volta per tick) e calcola i riferimenti.
   * @param motion   riferimento del moto planare (realizzato) dell'ultimo aggiornamento, null se fermo
   * @param measured posa misurata del bacino (IK delle gambe: i piedi ancorati restano fermi nel mondo)
   * @param held     gambe comandate dal fondamentale (salto o transizione): piedi ancorati, fase ferma
   * @param airborne corpo in volo nel salto
   * @param feet     piedi misurati (caviglie) per riancorare gli appoggi mentre le gambe sono del fondamentale
   */
  advance(
    tick: number,
    dt: number,
    motion: MotionOutput | null,
    measured: PlanarPose,
    held = false,
    airborne = false,
    feet?: Record<FootSide, Foothold>,
  ): LocomotionFrame {
    if (tick === this.lastTick && this.frameRef) return this.frameRef;
    this.lastTick = tick;
    const gc = this.gc;
    const thr = gc.walkRunThreshold;
    const m: PelvisMotion = motion
      ? {
          vx: motion.twist.vx,
          vy: motion.twist.vy,
          wantX: motion.desiredVelocity.x,
          wantY: motion.desiredVelocity.y,
          accel: Math.hypot(motion.accel.ax, motion.accel.ay),
          wz: motion.twist.wz,
        }
      : ZERO_MOTION;
    const refPose = motion ? motion.pose : measured;
    const speed = Math.hypot(m.vx, m.vy);
    // Cadenza e larghezza dei passi dalla velocità realizzata estrapolata di CADENCE_LEAD (accelerazione
    // corrente verso la velocità desiderata): in un avvio i passi si accorciano prima che l'appoggio esca
    // dall'escursione raggiungibile.
    const vAnt = anticipatedVelocity(m, CADENCE_LEAD);
    const goal = Math.hypot(vAnt.x, vAnt.y) > speed ? vAnt : { x: m.vx, y: m.vy };
    // Variazione limitata (un cambio d'intenzione non fa saltare postura e larghezza dei passi).
    const dvx = goal.x - this.vPlan.x;
    const dvy = goal.y - this.vPlan.y;
    const dv = Math.hypot(dvx, dvy);
    const kv = dv > PLAN_ACCEL * dt ? (PLAN_ACCEL * dt) / dv : 1;
    this.vPlan = { x: this.vPlan.x + dvx * kv, y: this.vPlan.y + dvy * kv };
    const vLocal = worldToLocal(this.vPlan, refPose.yaw);

    if (held) {
      // Gambe del fondamentale: appoggi riancorati ai piedi misurati, nessun avanzamento della fase.
      for (const side of SIDES) {
        const f = feet?.[side] ?? this.feet[side].anchor;
        this.feet[side] = { phase: 'stance', anchor: { ...f }, target: { ...f }, liftPsi: 0 };
      }
      this.mode = 'jumping';
    } else {
      const phiPrev = this.phi;
      let p = stepParams(gc, this.weights, vLocal, m.wz);
      // Piede d'appoggio che uscirà dall'escursione raggiungibile prima che l'altro, in volo, atterri (avvio
      // verso il lato del piede d'appoggio, cambio di direzione): la fase accelera (fino a ×2,5) perché il
      // piede in volo atterri prima e quello d'appoggio possa staccarsi. Stima con il bacino estrapolato
      // all'atterraggio previsto; il punto d'atterraggio tiene conto dell'accelerazione. Fase continua.
      let boost = 1;
      for (const side of SIDES) {
        const other = side === 'sx' ? 'dx' : 'sx';
        // Solo nelle andature a piedi: in corsa l'appoggio singolo seguito dal volo è il ciclo normale.
        if (this.runCycle || this.weights.run > 0.5) continue;
        if (this.feet[side].phase !== 'stance' || this.feet[other].phase !== 'swing') continue;
        const tRem = ((1 - footPsi(this.phi, other)) * 2) / p.cadence;
        const future = extrapolatePelvis(refPose, m, tRem, gc.walk.sweepYaw);
        const excess = Math.max(this.excursionExcess(side, future), this.frameRef?.now.clamped[side] ?? 0);
        boost = Math.max(boost, 1 + Math.min(1.5, excess / BOOST_CLAMP));
      }
      // Variazione limitata (niente gradini nella velocità della fase, quindi nel feedforward).
      this.boost = approach(this.boost, boost, BOOST_RATE * dt);
      this.phi += p.cadence * this.boost * dt;
      this.chooseLeadingFoot(phiPrev, p, m, refPose);
      // Ciclo di corsa (con volo): entra appena la velocità realizzata (anticipata) supera la soglia con la
      // corsa richiesta e il corpo allineato; esce solo al confine di passo, a velocità ≤ soglia (niente
      // commutazioni a metà appoggio in frenata). La miscela dei parametri è comunque continua.
      const vNow = Math.hypot(this.vPlan.x, this.vPlan.y);
      if (!this.runCycle && this.runRequested && this.alignedRef && vNow > thr) this.runCycle = true;
      else if (this.runCycle && Math.floor(this.phi) > Math.floor(phiPrev) && speed <= thr + 1e-9) this.runCycle = false;
      this.mode = this.realizedMode(speed, m);
      const k = dt / Math.max(1e-6, gc.blendTime);
      this.weights.run = approach(this.weights.run, this.runCycle ? 1 : 0, this.runCycle ? 2 * k : k);
      this.weights.ready = approach(this.weights.ready, this.mode === 'ready' ? 1 : 0, k);
      p = stepParams(gc, this.weights, vLocal, m.wz);
      this.stepFeet(p, refPose, m, dt);
    }
    const p = stepParams(gc, this.weights, vLocal, m.wz);
    this.frameRef = this.evaluate(p, measured, m, held, airborne);
    return this.frameRef;
  }

  /**
   * Avvio da fermo con spostamento laterale: deve staccarsi per primo il piede dal lato del moto (piede
   * guida), altrimenti quello d'appoggio verrebbe trascinato verso la linea mediana. All'avvio, nell'istante
   * di doppio appoggio in cui l'oscillazione laterale del bacino è nulla (φ − duty ≡ ½ mod 1), se il
   * prossimo piede a staccarsi è quello arretrato la fase avanza di un passo: i due piedi restano in
   * appoggio (gambe ferme), quota e oscillazione del bacino sono invarianti, cambia solo l'ordine degli stacchi.
   */
  private chooseLeadingFoot(phiPrev: number, p: StepParams, m: PelvisMotion, refPose: PlanarPose): void {
    if (Math.hypot(m.vx, m.vy) > LEAD_MAX_SPEED || this.feet.sx.phase !== 'stance' || this.feet.dx.phase !== 'stance') return;
    const mark = (phi: number) => Math.floor(phi - p.duty - 0.5);
    if (mark(this.phi) === mark(phiPrev)) return;
    const want = worldToLocal({ x: m.wantX, y: m.wantY }, refPose.yaw);
    if (Math.abs(want.y) < LEAD_LATERAL_SPEED || Math.abs(want.y) < 0.5 * Math.abs(want.x)) return;
    const lead: FootSide = want.y > 0 ? 'sx' : 'dx';
    const next: FootSide = footPsi(this.phi, 'sx') > footPsi(this.phi, 'dx') ? 'sx' : 'dx';
    if (next === lead) return;
    this.phi += 1;
    for (const side of SIDES) this.prevPsi[side] = footPsi(this.phi, side);
  }

  /**
   * Punto d'atterraggio riportato nella zona raggiungibile rispetto al bacino previsto all'atterraggio
   * (margine 1 cm): il piede non atterra mai fuori portata (o incrociato) se il moto cambia.
   */
  private reachableAtTouch(side: FootSide, target: Foothold, refPose: PlanarPose, m: PelvisMotion, tToTouch: number): Foothold {
    const gc = this.gc;
    const pel = extrapolatePelvis(refPose, m, tToTouch, gc.walk.sweepYaw);
    const sgn = side === 'sx' ? 1 : -1;
    const l = worldToLocal({ x: target.x - pel.x, y: target.y - pel.y }, pel.yaw);
    const x = Math.min(gc.reachForward - 0.01, Math.max(-gc.reachBackward + 0.01, l.x));
    const ly = Math.min(gc.outerFootY - 0.01, Math.max(gc.innerFootY + 0.01, sgn * l.y));
    if (x === l.x && ly === sgn * l.y) return target;
    const w = localToWorld({ x, y: sgn * ly }, pel.yaw);
    return { x: pel.x + w.x, y: pel.y + w.y, yaw: target.yaw };
  }

  /** Distanza della caviglia d'appoggio `side` dalla zona raggiungibile con il bacino in `pelvis` [m]. */
  private excursionExcess(side: FootSide, pelvis: PlanarPose): number {
    const gc = this.gc;
    const a = this.feet[side].anchor;
    const l = worldToLocal({ x: a.x - pelvis.x, y: a.y - pelvis.y }, pelvis.yaw);
    const ly = (side === 'sx' ? 1 : -1) * l.y;
    const ex = Math.max(0, l.x - gc.reachForward, -gc.reachBackward - l.x);
    const ey = Math.max(0, gc.innerFootY - ly, ly - gc.outerFootY);
    return Math.hypot(ex, ey);
  }

  private realizedMode(speed: number, m: PelvisMotion): LocomotionMode {
    const gc = this.gc;
    const thr = gc.walkRunThreshold;
    if (this.runCycle) return this.runRequested ? 'running' : 'braking';
    if (this.runRequested) return this.alignedRef ? 'running' : 'turning';
    const decelerating = Math.hypot(m.wantX, m.wantY) < speed - 0.05;
    if ((this.mode === 'running' || this.mode === 'braking') && !this.runRequested && speed > gc.readySpeed && decelerating) return 'braking';
    if (Math.abs(m.wz) > gc.turnRate && speed < 0.5 * thr) return 'turning';
    if (speed > gc.readySpeed) return 'walking';
    if (speed < gc.readySpeed / 2) return 'ready';
    return this.mode === 'ready' ? 'ready' : 'walking';
  }

  /** Transizioni appoggio/oscillazione e aggiornamento dei punti d'atterraggio. */
  private stepFeet(p: StepParams, refPose: PlanarPose, m: PelvisMotion, dt: number): void {
    for (const side of SIDES) {
      const f = this.feet[side];
      const psi = footPsi(this.phi, side);
      const wrapped = psi < this.prevPsi[side] - 0.25;
      this.prevPsi[side] = psi;
      if (f.phase === 'swing' && wrapped) {
        // Atterraggio: il piede si ferma nel punto d'atterraggio (fine dell'oscillazione).
        this.feet[side] = { phase: 'stance', anchor: { ...f.target }, target: { ...f.target }, liftPsi: 0 };
        continue;
      }
      const other = this.feet[side === 'sx' ? 'dx' : 'sx'];
      // Stacco anticipato: il piede d'appoggio esce dall'escursione raggiungibile (accelerazione, rotazione)
      // mentre l'altro piede è già a terra: si stacca invece di essere trascinato.
      const overReach =
        f.phase === 'stance' && other.phase === 'stance' && psi > 0.3 * p.duty && (this.frameRef?.now.clamped[side] ?? 0) > EARLY_LIFT_CLAMP;
      // Andature a piedi: mai entrambi i piedi in oscillazione. Se l'altro è in volo (per esempio dopo uno
      // stacco anticipato nello stesso tick, alla ripresa dal salto) l'appoggio si prolunga finché atterra.
      const walkingGait = !this.runCycle && this.weights.run <= 0.5;
      const mayLift = !walkingGait || other.phase === 'stance';
      if (f.phase === 'stance' && mayLift && (psi >= p.duty || overReach) && !wrapped) {
        // Stacco (anche anticipato se l'appoggio si è accorciato cambiando andatura): oscillazione da qui.
        const tToTouch = ((1 - psi) * 2) / (p.cadence * this.boost);
        const target = this.reachableAtTouch(side, landingTarget(this.gc, side, refPose, m, p, tToTouch), refPose, m, tToTouch);
        this.feet[side] = { phase: 'swing', anchor: { ...f.anchor }, target, liftPsi: Math.min(psi, 0.98) };
        continue;
      }
      const g = this.feet[side];
      if (g.phase === 'swing') {
        const tToTouch = ((1 - psi) * 2) / (p.cadence * this.boost);
        const want = this.reachableAtTouch(side, landingTarget(this.gc, side, refPose, m, p, tToTouch), refPose, m, tToTouch);
        // Il bersaglio si sposta con velocità limitata (un cambio d'intenzione non fa saltare il piede in volo).
        const dx = want.x - g.target.x;
        const dy = want.y - g.target.y;
        const d = Math.hypot(dx, dy);
        const k = d > TARGET_RATE * dt ? (TARGET_RATE * dt) / d : 1;
        const dyaw = wrapAngle(want.yaw - g.target.yaw);
        g.target = {
          x: g.target.x + dx * k,
          y: g.target.y + dy * k,
          yaw: g.target.yaw + Math.max(-TARGET_YAW_RATE * dt, Math.min(TARGET_YAW_RATE * dt, dyaw)),
        };
      }
    }
  }

  /** `psi` = fase del piede; l'avanzamento dell'oscillazione si calcola da `psiNow` (+ `extraS`), senza riavvolgimento. */
  private footPose(side: FootSide, p: StepParams, psi: number, extraS = 0, psiNow = psi): FootPose {
    const f = this.feet[side];
    const ground = ANKLE_HEIGHT - STANCE_PRELOAD;
    const r = this.gc.run;
    if (f.phase === 'stance') {
      // Spinta di punta nell'ultimo tratto dell'appoggio (solo in corsa).
      const sSt = Math.min(1, psi / Math.max(1e-6, p.duty));
      const push = p.run * r.toePush * smoothstep((sSt - 0.6) / 0.4);
      return { ...f.anchor, z: ground, push, swing: null };
    }
    const s = Math.min(1, Math.max(0, (psiNow - f.liftPsi) / Math.max(1e-6, 1 - f.liftPsi) + extraS));
    const w = swingFoot(f.anchor, f.target, s, p.swingHeight);
    const push = p.run * r.toePush * (1 - smoothstep(s / 0.25));
    return { x: w.x, y: w.y, yaw: w.yaw, z: ground + w.lift, push, swing: s, from: { x: f.anchor.x, y: f.anchor.y }, to: { x: f.target.x, y: f.target.y } };
  }

  private evaluate(p: StepParams, measured: PlanarPose, m: PelvisMotion, held: boolean, airborne: boolean): LocomotionFrame {
    const gc = this.gc;
    const g = this.config.gravity;
    const phi = this.phi;
    const dPhi = p.cadence * this.boost * H;
    const swayScale = held ? 0 : 1;
    const sw = swayScale * pelvisSway(phi, p);
    const swRate = swayScale * -p.sway * Math.PI * p.cadence * Math.sin(Math.PI * (phi - p.duty));
    const swW = localToWorld({ x: 0, y: sw }, measured.yaw);
    const swV = localToWorld({ x: 0, y: swRate }, measured.yaw);
    const feetNow = { sx: this.footPose('sx', p, footPsi(phi, 'sx')), dx: this.footPose('dx', p, footPsi(phi, 'dx')) };
    const ds = (side: FootSide) => {
      const f = this.feet[side];
      return f.phase === 'swing' ? dPhi / 2 / Math.max(1e-6, 1 - f.liftPsi) : 0;
    };
    const feetAhead = {
      sx: this.footPose('sx', p, footPsi(phi + dPhi, 'sx'), ds('sx'), footPsi(phi, 'sx')),
      dx: this.footPose('dx', p, footPsi(phi + dPhi, 'dx'), ds('dx'), footPsi(phi, 'dx')),
    };
    // In appoggio la spinta di punta dipende da ψ: nella valutazione anticipata si usa ψ(φ + dφ).
    const pelvisAhead: PlanarPose = {
      x: measured.x + (m.vx + swV.x) * H,
      y: measured.y + (m.vy + swV.y) * H,
      yaw: measured.yaw + m.wz * H,
    };
    const now = gaitTargetsFrom(gc, feetNow, measured, phi, p, g);
    const ahead = gaitTargetsFrom(gc, feetAhead, pelvisAhead, phi + dPhi, p, g);
    now.rootZVel = (ahead.rootZ - now.rootZ) / H;
    ahead.rootZVel = now.rootZVel;
    if (held) {
      now.support = airborne ? null : 'both';
      now.stanceProgress = null;
      now.flightProgress = airborne ? 0 : null;
    }
    const stanceClamp = Math.max(feetNow.sx.swing === null ? now.clamped.sx : 0, feetNow.dx.swing === null ? now.clamped.dx : 0);
    return {
      now,
      ahead,
      h: H,
      posture: { trunkLean: p.trunkLean, arms: [gaitArms(gc, 'sx', phi, p), gaitArms(gc, 'dx', phi, p)], headLevel: p.run },
      sway: { x: swW.x, y: swW.y, vx: swV.x, vy: swV.y },
      stanceClamp,
      params: p,
    };
  }
}

/** Velocità del bacino dopo `t` secondi, convergendo verso quella desiderata con l'accelerazione corrente. */
function anticipatedVelocity(m: PelvisMotion, t: number): { x: number; y: number } {
  const dx = m.wantX - m.vx;
  const dy = m.wantY - m.vy;
  const d = Math.hypot(dx, dy);
  const k = d > m.accel * t && d > 0 ? (m.accel * t) / d : 1;
  return { x: m.vx + dx * k, y: m.vy + dy * k };
}

function smoothstep(x: number): number {
  const u = Math.min(1, Math.max(0, x));
  return u * u * (3 - 2 * u);
}
