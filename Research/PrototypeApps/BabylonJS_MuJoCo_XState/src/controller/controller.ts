import { releaseSpeed, type SimulationConfig } from '../model/config';
import type { JugglePhase } from '../machine/simMachine';
import type { ActuationCommand, ContactObservation, Vec3 } from '../physics/engine';
import { gaitAt } from './gait';
import { armIKSwivel, clamp, feasibleSwivel, HAND_PALM, HAND_PALM_INWARD, toBodyFrame, wristForVerticalHand } from './kinematics';
import { TargetSampler } from './targets';

export type { JugglePhase };

/** Riferimenti di un braccio (q* o q̇*): spalla (3), gomito, polso (2). */
export interface ArmPose {
  abd: number;
  flex: number;
  rot: number;
  elbow: number;
  wristFlex: number;
  wristDev: number;
}
const ARM_KEYS = ['abd', 'flex', 'rot', 'elbow', 'wristFlex', 'wristDev'] as const;
const mapPose = (f: (k: (typeof ARM_KEYS)[number]) => number): ArmPose =>
  Object.fromEntries(ARM_KEYS.map((k) => [k, f(k)])) as unknown as ArmPose;

const IDENTITY = [1, 0, 0, 0, 1, 0, 0, 0, 1];

const smoothstep = (x: number) => {
  const u = Math.min(1, Math.max(0, x));
  return u * u * (3 - 2 * u);
};
const smoothstepRate = (x: number) => (x <= 0 || x >= 1 ? 0 : 6 * x * (1 - x));

export interface ControllerInput {
  tick: number;
  time: number;
  phase: JugglePhase;
  ballPosition: Vec3;
  ballVelocity: Vec3;
  contacts: ContactObservation;
  shoulderLeft: Vec3;
  shoulderRight: Vec3;
  headTop: Vec3;
  /** Centro della testa (origine dello sguardo), misurato dal solver. */
  headCenter?: Vec3;
  /**
   * Orientamento misurato del tronco (matrice 3×3 per righe, corpo→mondo). Le spalle sono figlie del
   * tronco: i bersagli dell'IK vanno espressi in questo riferimento quando la schiena è inclinata.
   */
  torsoRotation?: ArrayLike<number>;
  /**
   * Forza orizzontale sul pallone nel passo precedente esclusa l'assistenza (vincolo di presa e
   * contatti), misurata dal solver [N]. Compensata dall'assistenza, entro il suo limite.
   */
  graspDisturbance?: Vec3;
  /** Tempo simulato d'ingresso nella fase corrente delle braccia (dalla macchina a stati) [s]. */
  armPhaseStart: number;
  /** Angoli/velocità misurati di spalla e gomito (per tenere la mano verticale). */
  armLeft: ArmMeasure;
  armRight: ArmMeasure;
}

export interface ArmMeasure {
  /** Angoli misurati [rad]: abduzione, flessione e rotazione di spalla, gomito. */
  abd: number;
  flex: number;
  rot: number;
  elbow: number;
  /** Velocità misurate [rad/s]. */
  abdRate: number;
  flexRate: number;
  rotRate: number;
  elbowRate: number;
}

export interface ControllerOutput {
  command: ActuationCommand;
  /**
   * Richiesta di presa temporanea (vincolo `connect` mani-pallone nel solver).
   * Vera solo nelle fasi contact/push; il simulatore la attiva solo dopo un contatto reale.
   */
  grip: boolean;
  /** Velocità verticale necessaria per raggiungere il target dalla quota attuale. */
  requiredSpeed: number;
  /** La velocità del pallone raggiunge quella necessaria entro il passo: rilasciare. */
  releaseReady: boolean;
  /** Accelerazione verticale pianificata per il pallone in presa [m/s²]. */
  planAcceleration: number;
  /**
   * Assistenza orizzontale (forza sul pallone, mondo) richiesta per la presa in corso.
   * Il simulatore la applica solo se la presa è attiva in contact/push; z è sempre 0.
   */
  horizontalAssist: Vec3;
}

/**
 * Risolutore delle braccia per «volontà» sui palmi: il controllore dice dove devono stare i palmi
 * (e con che velocità verticale), il risolutore restituisce i riferimenti articolari di entrambe
 * le braccia. Nel simulatore è la cinematica inversa generica del corpo (`BodyIK`).
 */
export interface ArmIntentSolver {
  solve(
    tick: number,
    palms: [Vec3, Vec3],
    palmVz: number,
    palmAz: number,
  ): [ArmReference, ArmReference];
}

/** Sguardo verso un punto: riferimento del collo calcolato dalla cinematica inversa generica. */
export interface GazeSolver {
  gaze(tick: number, eye: Vec3, target: Vec3, targetVelocity?: Vec3): GazeReference;
}

export interface GazeReference {
  q: number;
  qd: number;
  /** Il punto è inquadrabile entro i limiti del collo. */
  feasible: boolean;
}

/** Riferimenti di un braccio: posizione, velocità e (facoltativo) scostamento di feedforward τ/kp. */
export interface ArmReference {
  q: ArmPose;
  qd: ArmPose;
  bias?: ArmPose;
}

/** Rapporto kv/kp di ogni attuatore, per tradurre il feedforward di velocità in un riferimento. */
export type FeedforwardRatios = Record<string, number>;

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
   * Riferimento orizzontale: si muove a velocità costante (vxr, vyr) scelta perché il pallone,
   * dopo un volo completo, ricada sull'asse della testa.
   */
  xr: number;
  yr: number;
  vxr: number;
  vyr: number;
}

/** Accelerazione costante di frenata: da v0<0 a v=0 sulla corsa `depth`. */
export function brakingAcceleration(v0: number, depth: number): number {
  return v0 < 0 ? (v0 * v0) / (2 * depth) : 0;
}

/** Accelerazione costante di spinta: da v=0 a vRel sulla corsa `stroke`. */
export function pushAcceleration(vRel: number, stroke: number): number {
  return (vRel * vRel) / (2 * stroke);
}

/**
 * Controllore: genera solo riferimenti articolari (corsa + braccia) e la richiesta di presa.
 * Non scrive mai posizioni/velocità del pallone né applica forze esterne, e non tocca le mesh:
 * il pallone è mosso dal solver attraverso contatti e vincolo di presa.
 */
export class JuggleController {
  private prevVz = 0;
  private prevTick = -1;
  private lastAcc = 0;
  private palmL: Vec3 | null = null;
  private palmR: Vec3 | null = null;
  private plan: ContactPlan | null = null;
  private releasePalmZ: number | null = null;
  private prevShoulder: [Vec3, Vec3] | null = null;
  /** Riferimento verticale dei palmi in anticipazione (discesa sincronizzata con il pallone). */
  private antZ: number | null = null;
  private antV = 0;
  private syncStarted = false;
  private shoulderVel: [Vec3, Vec3] = [
    { x: 0, y: 0, z: 0 },
    { x: 0, y: 0, z: 0 },
  ];
  /** Quota target del rilancio corrente (estratta al primo contatto di ogni ciclo). */
  zTarget: number;
  readonly nominalTarget: number;
  readonly sampler: TargetSampler;
  /** Asse di palleggio: verticale davanti alla fronte (fissa nel mondo). */
  readonly axis: { x: number; y: number };
  private prevPhase: JugglePhase | null = null;
  private lastPose: [ArmPose, ArmPose] | null = null;
  private fromPose: [ArmPose, ArmPose] | null = null;
  private fromLean = 0;
  private retractPose: [ArmPose, ArmPose] | null = null;
  /** Peso dell'inclinazione all'ultimo tick (0 = eretto, 1 = ricezione). */
  private lastLean = 0;
  /** Esito dell'ultima volontà di sguardo (null se non richiesta in questo tick). */
  gazeFeasible: boolean | null = null;

  constructor(
    private readonly cfg: SimulationConfig,
    private readonly ff: FeedforwardRatios,
    headReference: Vec3,
    /** Se presente sostituisce l'IK analitica del braccio (`kinematics.ts`). */
    private readonly arms?: ArmIntentSolver,
    /** Se presente, in ricezione e rilancio lo sguardo segue il pallone (altrimenti estensione fissa). */
    private readonly gazeSolver?: GazeSolver,
  ) {
    const j = cfg.juggle;
    this.nominalTarget = headReference.z + j.targetHeadMultiple * cfg.athlete.nominalHeight;
    this.sampler = new TargetSampler(this.nominalTarget, j.targetSigma, j.targetMaxDeviation, j.targetSeed);
    this.zTarget = this.nominalTarget;
    this.axis = { x: headReference.x + j.contactForward, y: headReference.y };
  }

  reset(): void {
    this.prevVz = 0;
    this.prevTick = -1;
    this.lastAcc = 0;
    this.palmL = null;
    this.palmR = null;
    this.plan = null;
    this.releasePalmZ = null;
    this.prevShoulder = null;
    this.antZ = null;
    this.antV = 0;
    this.syncStarted = false;
    this.prevPhase = null;
    this.lastPose = null;
    this.fromPose = null;
    this.fromLean = 0;
    this.retractPose = null;
    this.lastLean = 0;
    this.gazeFeasible = null;
    this.sampler.reset();
    this.zTarget = this.nominalTarget;
  }

  get currentPlan(): ContactPlan | null {
    return this.plan;
  }

  private makePlan(z0: number, v0: number, x0: number, y0: number, axisX: number, axisY: number): ContactPlan {
    const j = this.cfg.juggle;
    const g = this.cfg.gravity;
    // Nuovo ciclo: quota target del prossimo rilancio estratta dalla gaussiana troncata.
    this.zTarget = this.sampler.next();
    const zLow = z0 - j.cushionDepth;
    const zRel = zLow + j.pushStroke;
    // Il riferimento parte dalla velocità delle mani (in discesa sincronizzata), non da quella del
    // pallone: la differenza è assorbita dall'urto e dalla presa, senza strappi del riferimento.
    const vStart = Math.max(Math.min(v0, 0), Math.min(this.antV, 0));
    // Tempo fino al prossimo contatto: volo balistico dal rilascio al target e ritorno alla quota di presa.
    const tUp = releaseSpeed(g, this.zTarget, zRel) / g;
    const tDown = Math.sqrt((2 * Math.max(this.zTarget - j.catchHeight, 0.1)) / g);
    const tNext = tUp + tDown;
    return {
      zLow,
      zRel,
      vRel: releaseSpeed(this.cfg.gravity, this.zTarget, zRel),
      pushStarted: false,
      zr: z0,
      vr: vStart,
      ar: 0,
      aBrake: Math.min(brakingAcceleration(vStart, j.cushionDepth), j.maxPlanAcceleration),
      aPush: 0,
      xr: x0,
      yr: y0,
      vxr: (axisX - x0) / tNext,
      vyr: (axisY - y0) / tNext,
    };
  }

  /** Riferimento del giunto con feedforward: ctrl = q* + (kv/kp)·q̇*. */
  private ref(out: Record<string, number>, name: string, q: number, qd: number): void {
    out[name] = q + (this.ff[name] ?? 0) * qd;
  }

  /** Posa di riposo delle braccia lungo i fianchi, con piccola oscillazione sincronizzata con la corsa. */
  private restPose(stridePhase: number, side: 1 | -1): { q: ArmPose; qd: ArmPose } {
    const a = this.cfg.athlete;
    const r = a.restArm;
    // Braccio opposto alla gamba: il sinistro va avanti mentre la gamba destra oscilla in avanti.
    const u = 2 * Math.PI * (stridePhase - 0.16 - (side === 1 ? 0 : 0.5));
    const uRate = Math.PI * a.stepFrequency; // 2π · (passi/s)/2
    const q: ArmPose = { ...r, flex: r.flex + a.restArmSwing * Math.cos(u) };
    const qd = mapPose(() => 0);
    qd.flex = -a.restArmSwing * Math.sin(u) * uRate;
    return { q, qd };
  }

  /** Riferimenti di entrambe le braccia per due bersagli dei palmi (IK generica se disponibile). */
  private armsTowards(
    tick: number,
    palmL: Vec3,
    palmR: Vec3,
    palmVz: number,
    palmAz: number,
    inp: ControllerInput,
    sv: [Vec3, Vec3],
    R: ArrayLike<number>,
  ): [ArmReference, ArmReference] {
    if (this.arms) return this.arms.solve(tick, [palmL, palmR], palmVz, palmAz);
    return [
      this.armTowards(1, palmL, palmVz, inp.shoulderLeft, sv[0], inp.armLeft, R),
      this.armTowards(-1, palmR, palmVz, inp.shoulderRight, sv[1], inp.armRight, R),
    ];
  }

  /** IK del braccio per un bersaglio del palmo: riferimenti e velocità (feedforward). */
  private armTowards(
    sgn: 1 | -1,
    palm: Vec3,
    palmVz: number,
    shoulder: Vec3,
    sv: Vec3,
    arm: ArmMeasure,
    R: ArrayLike<number>,
  ): { q: ArmPose; qd: ArmPose } {
    // Polso desiderato rispetto alla spalla: il palmo sta sopra il polso (verticale nel mondo) e verso
    // la linea mediana. Vettori portati nel riferimento del tronco (inclinazione solo attorno a Y,
    // flessione laterale nulla: lo stesso riferimento vale per entrambe le braccia speculari).
    const w = toBodyFrame(R, [palm.x - shoulder.x, palm.y + sgn * HAND_PALM_INWARD - shoulder.y, palm.z - HAND_PALM - shoulder.z]);
    const wv = toBodyFrame(R, [-sv.x, -sv.y, palmVz - sv.z]);
    const hh = 0.005;
    // Gomiti aperti verso l'esterno (swivel attorno alla retta spalla-polso); il polso resta sul bersaglio.
    const sw = feasibleSwivel(w[0], w[1], w[2], sgn, this.cfg.athlete.elbowSwivel);
    const a0 = armIKSwivel(w[0], w[1], w[2], sgn, sw);
    const a1 = armIKSwivel(w[0] + wv[0] * hh, w[1] + wv[1] * hh, w[2] + wv[2] * hh, sgn, sw);
    // Mano verticale (nel mondo) rispetto alla posa MISURATA del braccio (compensa il ritardo di spalla e gomito).
    const want = toBodyFrame(R, [0, -HAND_PALM_INWARD, HAND_PALM]);
    const w0 = wristForVerticalHand(arm, want);
    const w1 = wristForVerticalHand(
      {
        abd: arm.abd + arm.abdRate * hh,
        flex: arm.flex + arm.flexRate * hh,
        rot: arm.rot + arm.rotRate * hh,
        elbow: arm.elbow + arm.elbowRate * hh,
      },
      want,
    );
    return {
      q: { abd: a0.abd, flex: a0.flex, rot: a0.rot, elbow: a0.elbow, wristFlex: w0.flex, wristDev: w0.dev },
      qd: {
        abd: (a1.abd - a0.abd) / hh,
        flex: (a1.flex - a0.flex) / hh,
        rot: (a1.rot - a0.rot) / hh,
        elbow: (a1.elbow - a0.elbow) / hh,
        wristFlex: (w1.flex - w0.flex) / hh,
        wristDev: (w1.dev - w0.dev) / hh,
      },
    };
  }

  /** `recompute` = stesso tick ricalcolato dopo un cambio di fase (non aggiorna la stima d'accelerazione). */
  compute(inp: ControllerInput, recompute = false): ControllerOutput {
    const { cfg } = this;
    const j = cfg.juggle;
    const ath = cfg.athlete;
    const dt = cfg.dt;
    const targets: Record<string, number> = {};
    const phase = inp.phase;
    const R = inp.torsoRotation ?? IDENTITY;

    // Ingresso in una fase di transizione delle braccia: la posa di partenza è l'ultimo riferimento.
    const phaseChanged = phase !== this.prevPhase;
    if (phaseChanged && (phase === 'lowering' || phase === 'raising')) {
      const measured = (m: ArmMeasure): ArmPose => ({ ...m, wristFlex: 0, wristDev: 0 });
      this.fromPose = this.lastPose
        ? [{ ...this.lastPose[0] }, { ...this.lastPose[1] }]
        : [measured(inp.armLeft), measured(inp.armRight)];
      this.fromLean = this.lastLean;
      if (phase === 'lowering') {
        // Ritrazione subito dopo il rilascio: le mani scendono sotto la quota di presa (come un
        // bersaglio filtrato a 50 ms) per separarsi dal pallone, poi proseguono verso il riposo.
        const zero = { x: 0, y: 0, z: 0 };
        const z = cfg.juggle.catchHeight - cfg.juggle.palmBelowBall - 0.12;
        const sp = cfg.juggle.palmHalfSpacing;
        const [l, r] = this.armsTowards(
          inp.tick,
          { x: this.axis.x, y: this.axis.y + sp, z },
          { x: this.axis.x, y: this.axis.y - sp, z },
          0,
          0,
          inp,
          [zero, zero],
          R,
        );
        this.retractPose = [l.q, r.q];
      }
    }
    this.prevPhase = phase;
    const elapsed = Math.max(0, inp.time - inp.armPhaseStart);
    const dur = phase === 'lowering' ? j.lowerDuration : j.raiseDuration;
    const sArm = smoothstep(elapsed / dur);
    const sArmRate = smoothstepRate(elapsed / dur) / dur;

    // --- Corsa sul posto (gambe + bacino) --------------------------------------------
    const h = 0.004;
    const g0 = gaitAt(inp.time, ath);
    const g1 = gaitAt(inp.time + h, ath);
    this.ref(targets, 'a_root_z', g0.rootZ, g0.rootZVel);
    for (const [side, l0, l1] of [
      ['sx', g0.left, g1.left],
      ['dx', g0.right, g1.right],
    ] as const) {
      this.ref(targets, `a_anca_flex_${side}`, l0.hip, (l1.hip - l0.hip) / h);
      this.ref(targets, `a_ginocchio_${side}`, l0.knee, (l1.knee - l0.knee) / h);
      this.ref(targets, `a_caviglia_flex_${side}`, l0.ankle, (l1.ankle - l0.ankle) / h);
      targets[`a_anca_abd_${side}`] = 0;
      targets[`a_anca_rot_${side}`] = 0;
      targets[`a_caviglia_inv_${side}`] = 0;
    }
    // --- Schiena e sguardo: inclinazione all'indietro in ricezione/rilancio -------------
    // Peso 0 con le braccia a riposo, 1 in ricezione; la transizione segue quella delle braccia.
    let lean: number;
    let leanRate = 0;
    if (phase === 'lowering' || phase === 'raising') {
      const goal = phase === 'raising' ? 1 : 0;
      lean = this.fromLean + (goal - this.fromLean) * sArm;
      leanRate = (goal - this.fromLean) * sArmRate;
    } else lean = phase === 'rest' ? 0 : 1;
    this.lastLean = lean;
    // lombare_flex negativo = tronco inclinato all'indietro (asse +Y, il corpo guarda verso +X).
    this.ref(targets, 'a_lombare_flex', -ath.backLean * lean, -ath.backLean * leanRate);
    targets['a_lombare_lat'] = 0;
    const neckSpan = ath.neckExtension - ath.neckRest;
    let neckQ = -(ath.neckRest + neckSpan * lean);
    let neckQd = -neckSpan * leanRate;
    this.gazeFeasible = null;
    if (this.gazeSolver && inp.headCenter && lean > 0) {
      // Volontà «guarda il pallone» (IK generica sul solo collo), pesata come l'inclinazione:
      // a riposo il collo resta alla postura eretta, in ricezione segue il pallone.
      const g = this.gazeSolver.gaze(inp.tick, inp.headCenter, inp.ballPosition, inp.ballVelocity);
      this.gazeFeasible = g.feasible;
      neckQ = -ath.neckRest * (1 - lean) + g.q * lean;
      neckQd = (g.q + ath.neckRest) * leanRate + g.qd * lean;
    }
    this.ref(targets, 'a_collo_flex', neckQ, neckQd);

    // --- Stato del pallone ------------------------------------------------------------
    const p = inp.ballPosition;
    const v = inp.ballVelocity;
    if (!recompute) {
      this.lastAcc = this.prevTick === inp.tick - 1 ? (v.z - this.prevVz) / dt : 0;
      this.prevVz = v.z;
      this.prevTick = inp.tick;
    }
    if (!recompute) {
      // Velocità delle spalle (il tronco reagisce alla spinta): entra nel feedforward dell'IK.
      if (this.prevShoulder) {
        const d = (a: Vec3, b: Vec3): Vec3 => ({ x: (a.x - b.x) / dt, y: (a.y - b.y) / dt, z: (a.z - b.z) / dt });
        this.shoulderVel = [d(inp.shoulderLeft, this.prevShoulder[0]), d(inp.shoulderRight, this.prevShoulder[1])];
      }
      this.prevShoulder = [{ ...inp.shoulderLeft }, { ...inp.shoulderRight }];
    }
    const inContactPhase = phase === 'contact' || phase === 'push';
    if (inContactPhase && this.plan === null) this.plan = this.makePlan(p.z, v.z, p.x, p.y, this.axis.x, this.axis.y);
    if (!inContactPhase && phase !== 'release') this.plan = null;
    const requiredSpeed = releaseSpeed(cfg.gravity, this.zTarget, p.z);
    const pl = this.plan;
    if (pl && inContactPhase && !recompute) {
      // Riferimento integrato a passo fisso: frenata fino a v=0 in zLow, spinta fino a vRel in zRel,
      // poi crociera a vRel (accelerazione nulla) finché il pallone misurato non raggiunge la velocità necessaria.
      if (!pl.pushStarted && pl.vr >= 0) {
        pl.zRel = pl.zr + j.pushStroke;
        pl.vRel = releaseSpeed(cfg.gravity, this.zTarget, pl.zRel);
        pl.aPush = Math.min(pushAcceleration(pl.vRel, j.pushStroke), j.maxPlanAcceleration);
        pl.pushStarted = true;
      }
      // In spinta l'accelerazione si annulla gradualmente avvicinandosi a vRel (costante `pushTaper`):
      // niente gradino di accelerazione, quindi niente frustata di gomito e polso al rilascio.
      pl.ar = !pl.pushStarted
        ? pl.aBrake
        : Math.max(0, Math.min(pl.aPush, (pl.vRel - pl.vr) / j.pushTaper));
      pl.vr += pl.ar * dt;
      pl.zr += pl.vr * dt;
      pl.xr += pl.vxr * dt;
      pl.yr += pl.vyr * dt;
    }
    const planAcc = pl && inContactPhase ? pl.ar : 0;

    // --- Bersagli dei palmi --------------------------------------------------------------
    const below = j.palmBelowBall;
    const axis = this.axis;
    let palmZ: number;
    let palmVz = 0;
    let cx = clamp(p.x, axis.x - 0.35, axis.x + 0.35);
    let cy = clamp(p.y, axis.y - 0.35, axis.y + 0.35);
    switch (phase) {
      case 'lowering':
      case 'rest':
      case 'raising':
        // Posa di ricezione (davanti alla fronte), raggiunta alla fine della risalita.
        palmZ = j.catchHeight - below - 0.04;
        break;
      case 'anticipate': {
        // Sincronizzazione: le mani accelerano verso il basso (aSync) fino a `syncRatio`·v del pallone
        // e la discesa parte alla distanza residua per cui raggiungono quella velocità all'impatto:
        // con accelerazione a da ferme, t1 = vs/a e il pallone chiude g* = t1·(|v| - vs/2).
        const palmCatch = j.catchHeight - below;
        if (this.antZ === null || recompute) {
          this.antZ ??= this.palmL?.z ?? palmCatch;
        }
        if (!recompute) {
          const aSync = 250;
          const gap = p.z - below - this.antZ;
          const vs = j.syncRatio * Math.max(-v.z, 0);
          const gStart = (vs / aSync) * (Math.max(-v.z, 0) - vs / 2) + 0.005;
          if (v.z < 0 && gap <= gStart) this.syncStarted = true;
          // La discesa si ferma dopo `syncDepth` metri (niente fuga del riferimento verso il basso).
          const room = this.antZ - (palmCatch - j.syncDepth);
          const vGoal = this.syncStarted && room > 0 ? Math.max(-vs, -room / 0.01) : 0;
          this.antV += clamp(vGoal - this.antV, -aSync * dt, aSync * dt);
          this.antZ += this.antV * dt;
        }
        palmZ = this.antZ;
        palmVz = this.antV;
        break;
      }
      case 'contact':
      case 'push': {
        // Le mani (con il pallone in presa) inseguono il riferimento integrato dal controllore;
        // in orizzontale il riferimento converge sull'asse di palleggio.
        palmZ = (pl ? pl.zr : p.z) - below;
        palmVz = pl ? pl.vr : v.z;
        cx = pl ? pl.xr : axis.x;
        cy = pl ? pl.yr : axis.y;
        break;
      }
      case 'release':
        // Presa disattivata: le mani frenano e il pallone, più veloce, si separa.
        this.releasePalmZ ??= (this.palmL?.z ?? p.z - below) - 0.02;
        palmZ = this.releasePalmZ;
        cx = axis.x;
        cy = axis.y;
        break;
    }
    if (phase !== 'release') this.releasePalmZ = null;
    if (phase !== 'anticipate') {
      this.antZ = null;
      this.antV = 0;
      this.syncStarted = false;
    }
    const spacing = j.palmHalfSpacing;
    this.palmL = { x: cx, y: cy + spacing, z: palmZ };
    this.palmR = { x: cx, y: cy - spacing, z: palmZ };

    const poses: ArmPose[] = [];
    const reach =
      phase === 'rest' || phase === 'lowering'
        ? null
        : this.armsTowards(inp.tick, this.palmL, this.palmR, palmVz, inContactPhase ? planAcc : 0, inp, this.shoulderVel, R);
    for (const [i, side, sgn] of [
      [0, 'sx', 1],
      [1, 'dx', -1],
    ] as const) {
      let q: ArmPose;
      let qd: ArmPose;
      let bias: ArmPose | undefined;
      if (reach) ({ q, qd, bias } = reach[i]);
      else ({ q, qd } = this.restPose(g0.stridePhase, sgn));
      if (phase === 'lowering' && this.fromPose && this.retractPose) {
        // Dalla ritrazione al riposo (smoothstep); lo scarto iniziale dalla posa di rilascio decade
        // con costante di tempo 50 ms, senza feedforward (come il vecchio bersaglio filtrato).
        const from = this.fromPose[i];
        const ret = this.retractPose[i];
        const goal = q;
        const goalRate = qd;
        const decay = Math.exp(-elapsed / 0.05);
        q = mapPose((k) => ret[k] + (goal[k] - ret[k]) * sArm + (from[k] - ret[k]) * decay);
        qd = mapPose((k) => goalRate[k] * sArm + (goal[k] - ret[k]) * sArmRate);
      } else if (phase === 'raising' && this.fromPose) {
        // Interpolazione in spazio giunti dalla posa d'ingresso (profilo smoothstep, velocità continua).
        const from = this.fromPose[i];
        const goal = q;
        const goalRate = qd;
        q = mapPose((k) => from[k] + (goal[k] - from[k]) * sArm);
        qd = mapPose((k) => goalRate[k] * sArm + (goal[k] - from[k]) * sArmRate);
      }
      poses.push(q);
      // Feedforward di coppia dell'IK (τ/kp), solo fuori dalle transizioni interpolate.
      if (bias && phase !== 'raising') q = mapPose((k) => q[k] + bias[k]);
      this.ref(targets, `a_spalla_abd_${side}`, q.abd, qd.abd);
      // Riferimento entro il limite di `spalla_abd` (-0,50) con margine: niente urti sul fine corsa.
      targets[`a_spalla_abd_${side}`] = Math.max(targets[`a_spalla_abd_${side}`], -0.45);
      this.ref(targets, `a_spalla_flex_${side}`, q.flex, qd.flex);
      this.ref(targets, `a_spalla_rot_${side}`, q.rot, qd.rot);
      this.ref(targets, `a_gomito_${side}`, q.elbow, qd.elbow);
      this.ref(targets, `a_polso_flex_${side}`, clamp(q.wristFlex, -1.55, 1.15), qd.wristFlex);
      this.ref(targets, `a_polso_dev_${side}`, clamp(q.wristDev, -0.38, 0.38), qd.wristDev);
    }
    this.lastPose = [poses[0], poses[1]];

    // --- Rilascio: velocità necessaria raggiunta entro la frazione di passo configurata ---
    const releaseReady =
      inp.phase === 'push' && v.z + Math.max(this.lastAcc, 0) * dt * j.releaseLeadSteps >= requiredSpeed;

    // --- Assistenza orizzontale limitata: servo sulla velocità orizzontale verso (vxr, vyr) ------
    let horizontalAssist: Vec3 = { x: 0, y: 0, z: 0 };
    if (pl && inContactPhase && !releaseReady) {
      // PD sul pallone verso il riferimento orizzontale (x è libera nella presa a due palmi), più la
      // compensazione della spinta orizzontale del vincolo di presa misurata al passo precedente.
      const d = inp.graspDisturbance ?? { x: 0, y: 0, z: 0 };
      let fx = -j.assistKp * (p.x - pl.xr) - j.assistKd * (v.x - pl.vxr) - d.x;
      let fy = -j.assistKp * (p.y - pl.yr) - j.assistKd * (v.y - pl.vyr) - d.y;
      const f = Math.hypot(fx, fy);
      if (f > j.assistMaxHorizontal) {
        fx *= j.assistMaxHorizontal / f;
        fy *= j.assistMaxHorizontal / f;
      }
      horizontalAssist = { x: fx, y: fy, z: 0 };
    }

    return {
      command: { tick: inp.tick, jointTargets: targets },
      horizontalAssist,
      grip: inContactPhase && !releaseReady,
      requiredSpeed,
      releaseReady,
      planAcceleration: planAcc,
    };
  }
}
