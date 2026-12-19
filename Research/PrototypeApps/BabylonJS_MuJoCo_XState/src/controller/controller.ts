import { releaseSpeed, type SimulationConfig } from '../model/config';
import { blendDuration } from '../fundamentals/contract';
import type { PalleggioDefinition, PalleggioPhase } from '../fundamentals/palleggio';
import { abandonCycle, createGestureState, type ArmPose, type ContactPlan, type GestureState } from './gestureState';
import type { ActuationCommand, ContactObservation, Vec3 } from '../physics/engine';
import { bodyPointToWorld, type PlanarPose, type PlanarVector } from '../locomotion/planarMotion';
import { gaitAt, type GaitMotion } from './gait';
import { armIKSwivel, clamp, feasibleSwivel, HAND_PALM, HAND_PALM_INWARD, toBodyFrame, wristForVerticalHand } from './kinematics';
import { DriftSampler, TargetSampler } from './targets';

/** Fase che guida il controllore: fase dello storyboard del palleggio. */
export type JugglePhase = PalleggioPhase;
export type { ArmPose, ContactPlan };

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
  /**
   * Posa misurata del corpo nel piano (bacino: posizione e yaw). Il punto ideale di ricezione e
   * l'orientamento delle mani derivano da qui: nessuna assunzione su posizione o yaw iniziali.
   */
  bodyPose?: PlanarPose;
  /** Moto del bacino nel suo riferimento, per il posizionamento dei piedi (default: fermo). */
  gaitMotion?: GaitMotion;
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
    /** Velocità orizzontale dei palmi nel mondo [m/s] (feedforward; default ferma). */
    palmVxy?: PlanarVector,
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

/** Parametri di squadra (configurazioni parziali dei test possono non averli). */
const cfg_team = (c: SimulationConfig) => c.team ?? { maxPassSpeed: Infinity, maxPassApex: 0 };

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
  /** Stato dell'esecuzione del gesto di questo atleta (sostituito al reset). */
  private s: GestureState = createGestureState();
  /** Quota target del rilancio corrente (estratta al primo contatto di ogni ciclo). */
  zTarget: number;
  readonly nominalTarget: number;
  readonly sampler: TargetSampler;
  /**
   * Asse di palleggio: verticale del punto ideale di ricezione (davanti alla fronte), nel mondo.
   * Ricalcolato a ogni tick dalla posa corrente del corpo e dall'offset ideale nel suo riferimento.
   */
  readonly axis: { x: number; y: number };
  /** Asse laterale del corpo (sinistra) nel mondo: le mani si dispongono lungo questo asse. */
  private lateral: PlanarVector = { x: 0, y: 1 };
  /** Generatore della deriva orizzontale per rilancio (seme riproducibile). */
  readonly drift: DriftSampler;
  /** Rilanci ancora da eseguire con deriva imposta (scenario «palla irraggiungibile»). */
  private forcedDrifts = 0;
  /** Esito dell'ultima volontà di sguardo (null se non richiesta in questo tick). */
  gazeFeasible: boolean | null = null;
  /**
   * Squadra: punto di ricezione (mondo) del destinatario del prossimo rilancio, fissato dal
   * coordinatore al primo contatto del ciclo. Il riferimento orizzontale del rilancio converge lì
   * invece che sul punto ideale proprio. null = modalità singola (rilancio verso il punto ideale proprio).
   */
  throwTarget: PlanarVector | null = null;

  constructor(
    private readonly cfg: SimulationConfig,
    private readonly ff: FeedforwardRatios,
    headReference: Vec3,
    /** Offset ideale di ricezione nel riferimento del corpo (bacino → verticale del pallone) [m]. */
    readonly idealOffset: PlanarVector,
    /** Se presente sostituisce l'IK analitica del braccio (`kinematics.ts`). */
    private readonly arms?: ArmIntentSolver,
    /** Se presente, in ricezione e rilancio lo sguardo segue il pallone (altrimenti estensione fissa). */
    private readonly gazeSolver?: GazeSolver,
    /**
     * Fondamentale eseguito: storyboard e parametri del gesto (immutabili, condivisibili). Default: quello
     * della configurazione; una variante (`derivePalleggio`) cambia l'esecuzione senza toccare il controllore.
     */
    readonly gesture: PalleggioDefinition = cfg.palleggio,
  ) {
    const t = gesture.params.target;
    const d = gesture.params.drift;
    this.nominalTarget = headReference.z + t.headMultiple * cfg.athlete.nominalHeight;
    this.sampler = new TargetSampler(this.nominalTarget, t.sigma, t.maxDeviation, t.seed);
    this.zTarget = this.nominalTarget;
    this.drift = new DriftSampler(d.sigma, d.max, d.seed);
    this.axis = { ...idealOffset };
  }

  /** Aggiorna punto ideale e asse laterale dalla posa del corpo. */
  private updateBodyFrame(pose: PlanarPose | undefined): void {
    if (!pose || ![pose.x, pose.y, pose.yaw].every(Number.isFinite)) return;
    const a = bodyPointToWorld(pose, this.idealOffset);
    this.axis.x = a.x;
    this.axis.y = a.y;
    this.lateral = { x: -Math.sin(pose.yaw), y: Math.cos(pose.yaw) };
  }

  /** I prossimi `n` rilanci avranno una deriva orizzontale imposta che rende la palla irraggiungibile. */
  forceUnreachable(n = 1): void {
    this.forcedDrifts += n;
  }

  get pendingForcedThrows(): number {
    return this.forcedDrifts;
  }

  /**
   * Palla persa: abbandona piano di presa, sincronizzazione e riferimenti del ciclo in corso.
   * Non tocca il generatore dei target né quello della deriva (lo storico prosegue).
   */
  abandonBall(): void {
    abandonCycle(this.s);
  }

  /** Reset deterministico: nuovo stato del gesto, generatori ri-inizializzati, nessuna memoria del ciclo. */
  reset(): void {
    this.s = createGestureState();
    this.gazeFeasible = null;
    this.sampler.reset();
    this.drift.reset();
    this.forcedDrifts = 0;
    this.zTarget = this.nominalTarget;
    this.axis.x = this.idealOffset.x;
    this.axis.y = this.idealOffset.y;
    this.lateral = { x: 0, y: 1 };
    this.throwTarget = null;
  }

  /** Copia dello stato del gesto (diagnostica e test di isolamento/reset). */
  get gestureState(): Readonly<GestureState> {
    return structuredClone(this.s);
  }

  get currentPlan(): ContactPlan | null {
    return this.s.plan;
  }

  private makePlan(z0: number, v0: number, x0: number, y0: number, axisX: number, axisY: number, vIn: PlanarVector): ContactPlan {
    const { stroke, drift: driftCfg, reception } = this.gesture.params;
    const g = this.cfg.gravity;
    // Nuovo ciclo: quota target del prossimo rilancio estratta dalla gaussiana troncata.
    this.zTarget = this.sampler.next();
    const zLow = z0 - stroke.cushionDepth;
    const zRel = zLow + stroke.pushStroke;
    // Il riferimento parte dalla velocità delle mani (in discesa sincronizzata), non da quella del
    // pallone: la differenza è assorbita dall'urto e dalla presa, senza strappi del riferimento.
    const vStart = Math.max(Math.min(v0, 0), Math.min(this.s.antV, 0));
    // Tempo fino al prossimo contatto: volo balistico dal rilascio al target e ritorno alla quota di presa.
    const flight = (z: number) => releaseSpeed(g, z, zRel) / g + Math.sqrt((2 * Math.max(z - reception.catchHeight, 0.1)) / g);
    let tNext = flight(this.zTarget);
    // Passaggio a un altro uomo (squadra): se il volo alla quota estratta richiede una velocità orizzontale
    // oltre `maxPassSpeed` il rilancio viene alzato (al più fino a `maxPassApex`) per allungare il volo;
    // se nemmeno così basta, la velocità è limitata e il pallone ricade prima del destinatario.
    let passScale = 1;
    if (this.throwTarget) {
      const t = cfg_team(this.cfg);
      const d = Math.hypot(axisX - x0, axisY - y0);
      if (d / tNext > t.maxPassSpeed && t.maxPassApex > this.zTarget) {
        let lo = this.zTarget;
        let hi = t.maxPassApex;
        if (d / flight(hi) > t.maxPassSpeed) lo = hi;
        else for (let k = 0; k < 40; k++) (d / flight((lo + hi) / 2) > t.maxPassSpeed ? (lo = (lo + hi) / 2) : (hi = (lo + hi) / 2));
        this.zTarget = d / flight(lo) > t.maxPassSpeed ? hi : lo;
        tNext = flight(this.zTarget);
      }
      if (d / tNext > t.maxPassSpeed) passScale = (t.maxPassSpeed * tNext) / d;
    }
    // Deriva del rilancio: estratta una volta per ciclo; nello scenario forzato è diretta verso
    // l'origine del mondo (o +X vicino all'origine) con modulo tale da non poter essere raggiunta.
    let drift = this.drift.next();
    const forced = this.forcedDrifts > 0;
    if (forced) {
      this.forcedDrifts--;
      const d = Math.hypot(axisX, axisY);
      const ux = d > 0.5 ? -axisX / d : 1;
      const uy = d > 0.5 ? -axisY / d : 0;
      drift = { x: driftCfg.forcedSpeed * ux, y: driftCfg.forcedSpeed * uy };
    }
    return {
      zLow,
      zRel,
      vRel: releaseSpeed(this.cfg.gravity, this.zTarget, zRel),
      pushStarted: false,
      zr: z0,
      vr: vStart,
      ar: 0,
      aBrake: Math.min(brakingAcceleration(vStart, stroke.cushionDepth), stroke.maxPlanAcceleration),
      aPush: 0,
      xr: x0,
      yr: y0,
      vxr: ((axisX - x0) / tNext) * passScale + drift.x,
      vyr: ((axisY - y0) / tNext) * passScale + drift.y,
      vxc: Number.isFinite(vIn.x) ? vIn.x : 0,
      vyc: Number.isFinite(vIn.y) ? vIn.y : 0,
      drift,
      forced,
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
    palmVxy: PlanarVector = { x: 0, y: 0 },
  ): [ArmReference, ArmReference] {
    if (this.arms) return this.arms.solve(tick, [palmL, palmR], palmVz, palmAz, palmVxy);
    const pv = { x: palmVxy.x, y: palmVxy.y, z: palmVz };
    return [
      this.armTowards(1, palmL, pv, inp.shoulderLeft, sv[0], inp.armLeft, R),
      this.armTowards(-1, palmR, pv, inp.shoulderRight, sv[1], inp.armRight, R),
    ];
  }

  /** IK del braccio per un bersaglio del palmo: riferimenti e velocità (feedforward). */
  private armTowards(
    sgn: 1 | -1,
    palm: Vec3,
    /** Velocità del palmo nel mondo [m/s] (feedforward). */
    palmV: Vec3,
    shoulder: Vec3,
    sv: Vec3,
    arm: ArmMeasure,
    R: ArrayLike<number>,
  ): { q: ArmPose; qd: ArmPose } {
    // Polso desiderato rispetto alla spalla: il palmo sta sopra il polso (verticale nel mondo) e verso
    // la linea mediana (asse laterale del corpo, che segue lo yaw). Vettori portati nel riferimento del
    // tronco (yaw e inclinazione attorno a Y, flessione laterale nulla: lo stesso riferimento vale per
    // entrambe le braccia speculari).
    const lat = this.lateral;
    const inward = sgn * HAND_PALM_INWARD;
    const w = toBodyFrame(R, [
      palm.x + inward * lat.x - shoulder.x,
      palm.y + inward * lat.y - shoulder.y,
      palm.z - HAND_PALM - shoulder.z,
    ]);
    const wv = toBodyFrame(R, [palmV.x - sv.x, palmV.y - sv.y, palmV.z - sv.z]);
    const hh = 0.005;
    // Gomiti aperti verso l'esterno (swivel attorno alla retta spalla-polso); il polso resta sul bersaglio.
    const sw = feasibleSwivel(w[0], w[1], w[2], sgn, this.gesture.params.posture.elbowSwivel);
    const a0 = armIKSwivel(w[0], w[1], w[2], sgn, sw);
    const a1 = armIKSwivel(w[0] + wv[0] * hh, w[1] + wv[1] * hh, w[2] + wv[2] * hh, sgn, sw);
    // Mano verticale (nel mondo) rispetto alla posa MISURATA del braccio (compensa il ritardo di spalla e gomito).
    const want = toBodyFrame(R, [-HAND_PALM_INWARD * lat.x, -HAND_PALM_INWARD * lat.y, HAND_PALM]);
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
    const { reception: rc, posture: ps, timing: tm, stroke: st, interaction: ia } = this.gesture.params;
    const ath = cfg.athlete;
    const dt = cfg.dt;
    const targets: Record<string, number> = {};
    const phase = inp.phase;
    const R = inp.torsoRotation ?? IDENTITY;
    this.updateBodyFrame(inp.bodyPose);
    const lat = this.lateral;
    if (!recompute) this.s.palmVxyPrev = this.s.palmVxy;
    // Tavola dello storyboard: intenzioni di mani e tronco e interazione ammessa nella fase.
    const step = this.gesture.phases[phase];
    const prevStep = this.s.prevPhase === null ? null : this.gesture.phases[this.s.prevPhase];
    // Verso il riposo (dopo un rilascio o a palla persa: stesso profilo continuo) o verso la ricezione.
    const lowering = step.hands === 'toRest';
    const raising = step.hands === 'toReady';

    const phaseChanged = phase !== this.s.prevPhase;
    // Ingresso in QUALUNQUE fase: la transizione del tronco (se la fase ha un blend) parte dall'ultima
    // inclinazione comandata, indipendentemente dall'intenzione delle mani (es. blend in rest/contact).
    if (phaseChanged) this.s.fromLean = this.s.lastLean;
    // Ingresso in una fase di transizione delle braccia: la posa di partenza è l'ultimo riferimento.
    if (phaseChanged && (lowering || raising)) {
      const measured = (m: ArmMeasure): ArmPose => ({ ...m, wristFlex: 0, wristDev: 0 });
      this.s.fromPose = this.s.lastPose
        ? [{ ...this.s.lastPose[0] }, { ...this.s.lastPose[1] }]
        : [measured(inp.armLeft), measured(inp.armRight)];
      // Braccia già basse (palla persa a riposo o in discesa, es. pallone irraggiungibile): nessuna
      // ritrazione alla quota di presa, che le farebbe risalire verso il pallone; si prosegue verso il
      // riposo (oscillazione della corsa) dalla posa corrente.
      const armsDown = prevStep !== null && (prevStep.hands === 'rest' || prevStep.hands === 'toRest');
      if (lowering && armsDown) {
        this.s.retractPose = [{ ...this.s.fromPose[0] }, { ...this.s.fromPose[1] }];
      } else if (lowering) {
        // Ritrazione subito dopo il rilascio: le mani scendono sotto la quota di presa (come un
        // bersaglio filtrato a 50 ms) per separarsi dal pallone, poi proseguono verso il riposo.
        const zero = { x: 0, y: 0, z: 0 };
        const z = rc.catchHeight - rc.palmBelowBall - ps.retractDrop;
        const sp = rc.palmHalfSpacing;
        const [l, r] = this.armsTowards(
          inp.tick,
          { x: this.axis.x + sp * lat.x, y: this.axis.y + sp * lat.y, z },
          { x: this.axis.x - sp * lat.x, y: this.axis.y - sp * lat.y, z },
          0,
          0,
          inp,
          [zero, zero],
          R,
        );
        this.s.retractPose = [l.q, r.q];
      }
    }
    this.s.prevPhase = phase;
    const elapsed = Math.max(0, inp.time - inp.armPhaseStart);
    // Avanzamento della transizione della fase (durata nominale dallo storyboard; 1 se non interpolata).
    const dur = blendDuration(this.gesture, phase);
    const sArm = dur > 0 ? smoothstep(elapsed / dur) : 1;
    const sArmRate = dur > 0 ? smoothstepRate(elapsed / dur) / dur : 0;

    // --- Corsa sul posto (gambe + bacino) --------------------------------------------
    const h = 0.004;
    const g0 = gaitAt(inp.time, ath, inp.gaitMotion);
    const g1 = gaitAt(inp.time + h, ath, inp.gaitMotion);
    this.ref(targets, 'a_root_z', g0.rootZ, g0.rootZVel);
    for (const [side, l0, l1] of [
      ['sx', g0.left, g1.left],
      ['dx', g0.right, g1.right],
    ] as const) {
      this.ref(targets, `a_anca_flex_${side}`, l0.hip, (l1.hip - l0.hip) / h);
      this.ref(targets, `a_ginocchio_${side}`, l0.knee, (l1.knee - l0.knee) / h);
      this.ref(targets, `a_caviglia_flex_${side}`, l0.ankle, (l1.ankle - l0.ankle) / h);
      this.ref(targets, `a_anca_abd_${side}`, l0.abd, (l1.abd - l0.abd) / h);
      this.ref(targets, `a_anca_rot_${side}`, l0.rot, (l1.rot - l0.rot) / h);
      this.ref(targets, `a_caviglia_inv_${side}`, l0.inv, (l1.inv - l0.inv) / h);
    }
    // --- Schiena e sguardo: inclinazione all'indietro in ricezione/rilancio -------------
    // Peso 0 con le braccia a riposo, 1 in ricezione; la transizione segue quella delle braccia.
    let lean: number;
    let leanRate = 0;
    const leanGoal = step.body.trunk === 'receive' ? 1 : 0;
    if (dur > 0) {
      lean = this.s.fromLean + (leanGoal - this.s.fromLean) * sArm;
      leanRate = (leanGoal - this.s.fromLean) * sArmRate;
    } else lean = leanGoal;
    this.s.lastLean = lean;
    // lombare_flex negativo = tronco inclinato all'indietro (asse +Y, il corpo guarda verso +X).
    this.ref(targets, 'a_lombare_flex', -ps.backLean * lean, -ps.backLean * leanRate);
    targets['a_lombare_lat'] = 0;
    const neckSpan = ps.neckExtension - ps.neckRest;
    let neckQ = -(ps.neckRest + neckSpan * lean);
    let neckQd = -neckSpan * leanRate;
    this.gazeFeasible = null;
    if (this.gazeSolver && inp.headCenter && lean > 0) {
      // Volontà «guarda il pallone» (IK generica sul solo collo), pesata come l'inclinazione:
      // a riposo il collo resta alla postura eretta, in ricezione segue il pallone.
      const g = this.gazeSolver.gaze(inp.tick, inp.headCenter, inp.ballPosition, inp.ballVelocity);
      this.gazeFeasible = g.feasible;
      neckQ = -ps.neckRest * (1 - lean) + g.q * lean;
      neckQd = (g.q + ps.neckRest) * leanRate + g.qd * lean;
    }
    this.ref(targets, 'a_collo_flex', neckQ, neckQd);

    // --- Stato del pallone ------------------------------------------------------------
    const p = inp.ballPosition;
    const v = inp.ballVelocity;
    if (!recompute) {
      this.s.lastAcc = this.s.prevTick === inp.tick - 1 ? (v.z - this.s.prevVz) / dt : 0;
      this.s.prevVz = v.z;
      this.s.prevTick = inp.tick;
    }
    if (!recompute) {
      // Velocità delle spalle (il tronco reagisce alla spinta): entra nel feedforward dell'IK.
      if (this.s.prevShoulder) {
        const d = (a: Vec3, b: Vec3): Vec3 => ({ x: (a.x - b.x) / dt, y: (a.y - b.y) / dt, z: (a.z - b.z) / dt });
        this.s.shoulderVel = [d(inp.shoulderLeft, this.s.prevShoulder[0]), d(inp.shoulderRight, this.s.prevShoulder[1])];
      }
      this.s.prevShoulder = [{ ...inp.shoulderLeft }, { ...inp.shoulderRight }];
    }
    // Pallone in presa: riferimento integrato di frenata e spinta.
    const inContactPhase = step.hands === 'carry';
    // Il riferimento orizzontale parte dalla velocità dei palmi prima dell'urto (non da quella del pallone,
    // già deviata dal primo impatto): le mani proseguono senza strappi verso la velocità del rilancio.
    if (inContactPhase && this.s.plan === null) {
      const aim = this.throwTarget ?? this.axis;
      this.s.plan = this.makePlan(p.z, v.z, p.x, p.y, aim.x, aim.y, this.s.palmVxyPrev);
    }
    if (!inContactPhase && step.hands !== 'separate') this.s.plan = null;
    const requiredSpeed = releaseSpeed(cfg.gravity, this.zTarget, p.z);
    const pl = this.s.plan;
    if (pl && inContactPhase && !recompute) {
      // Riferimento integrato a passo fisso: frenata fino a v=0 in zLow, spinta fino a vRel in zRel,
      // poi crociera a vRel (accelerazione nulla) finché il pallone misurato non raggiunge la velocità necessaria.
      if (!pl.pushStarted && pl.vr >= 0) {
        pl.zRel = pl.zr + st.pushStroke;
        pl.vRel = releaseSpeed(cfg.gravity, this.zTarget, pl.zRel);
        pl.aPush = Math.min(pushAcceleration(pl.vRel, st.pushStroke), st.maxPlanAcceleration);
        pl.pushStarted = true;
      }
      // In spinta l'accelerazione si annulla gradualmente avvicinandosi a vRel (costante `pushTaper`):
      // niente gradino di accelerazione, quindi niente frustata di gomito e polso al rilascio.
      pl.ar = !pl.pushStarted
        ? pl.aBrake
        : Math.max(0, Math.min(pl.aPush, (pl.vRel - pl.vr) / st.pushTaper));
      pl.vr += pl.ar * dt;
      pl.zr += pl.vr * dt;
      const k = Math.min(1, dt / tm.horizontalBlend);
      pl.vxc += (pl.vxr - pl.vxc) * k;
      pl.vyc += (pl.vyr - pl.vyc) * k;
      pl.xr += pl.vxc * dt;
      pl.yr += pl.vyc * dt;
    }
    const planAcc = pl && inContactPhase ? pl.ar : 0;

    // --- Bersagli dei palmi --------------------------------------------------------------
    const below = rc.palmBelowBall;
    const axis = this.axis;
    let palmZ: number;
    let palmVz = 0;
    let cx = clamp(p.x, axis.x - rc.trackRange, axis.x + rc.trackRange);
    let cy = clamp(p.y, axis.y - rc.trackRange, axis.y + rc.trackRange);
    // Le mani seguono la verticale del pallone: velocità orizzontale del pallone in feedforward
    // (nulla dove il bersaglio è saturato), così all'impatto non c'è velocità relativa orizzontale.
    let palmVx = cx === p.x ? v.x : 0;
    let palmVy = cy === p.y ? v.y : 0;
    switch (step.hands) {
      case 'toRest':
      case 'rest':
      case 'toReady':
        // Posa di ricezione (davanti alla fronte), raggiunta alla fine della risalita.
        palmZ = rc.catchHeight - below - rc.readyDrop;
        break;
      case 'sync': {
        // Sincronizzazione: le mani accelerano verso il basso (aSync) fino a `syncRatio`·v del pallone
        // e la discesa parte alla distanza residua per cui raggiungono quella velocità all'impatto:
        // con accelerazione a da ferme, t1 = vs/a e il pallone chiude g* = t1·(|v| - vs/2).
        const palmCatch = rc.catchHeight - below;
        if (this.s.antZ === null || recompute) {
          this.s.antZ ??= this.s.palmL?.z ?? palmCatch;
        }
        if (!recompute) {
          const aSync = st.syncAcceleration;
          const gap = p.z - below - this.s.antZ;
          const vs = st.syncRatio * Math.max(-v.z, 0);
          const gStart = (vs / aSync) * (Math.max(-v.z, 0) - vs / 2) + 0.005;
          if (v.z < 0 && gap <= gStart) this.s.syncStarted = true;
          // La discesa si ferma dopo `syncDepth` metri (niente fuga del riferimento verso il basso).
          const room = this.s.antZ - (palmCatch - st.syncDepth);
          const vGoal = this.s.syncStarted && room > 0 ? Math.max(-vs, -room / 0.01) : 0;
          this.s.antV += clamp(vGoal - this.s.antV, -aSync * dt, aSync * dt);
          this.s.antZ += this.s.antV * dt;
        }
        palmZ = this.s.antZ;
        palmVz = this.s.antV;
        break;
      }
      case 'carry': {
        // Le mani (con il pallone in presa) inseguono il riferimento integrato dal controllore;
        // in orizzontale il riferimento converge sull'asse di palleggio.
        palmZ = (pl ? pl.zr : p.z) - below;
        palmVz = pl ? pl.vr : v.z;
        cx = pl ? pl.xr : axis.x;
        cy = pl ? pl.yr : axis.y;
        palmVx = pl ? pl.vxc : 0;
        palmVy = pl ? pl.vyc : 0;
        break;
      }
      case 'separate':
        // Presa disattivata: le mani frenano e il pallone, più veloce, si separa.
        this.s.releasePalmZ ??= (this.s.palmL?.z ?? p.z - below) - ps.releaseDrop;
        palmZ = this.s.releasePalmZ;
        cx = axis.x;
        cy = axis.y;
        palmVx = 0;
        palmVy = 0;
        break;
    }
    if (step.hands !== 'separate') this.s.releasePalmZ = null;
    if (step.hands !== 'sync') {
      this.s.antZ = null;
      this.s.antV = 0;
      this.s.syncStarted = false;
    }
    // Palmi ai lati del pallone lungo l'asse laterale del corpo (segue lo yaw).
    const spacing = rc.palmHalfSpacing;
    this.s.palmL = { x: cx + spacing * lat.x, y: cy + spacing * lat.y, z: palmZ };
    this.s.palmR = { x: cx - spacing * lat.x, y: cy - spacing * lat.y, z: palmZ };

    const poses: ArmPose[] = [];
    const reach =
      step.hands === 'rest' || lowering
        ? null
        : this.armsTowards(inp.tick, this.s.palmL, this.s.palmR, palmVz, inContactPhase ? planAcc : 0, inp, this.s.shoulderVel, R, {
            x: palmVx,
            y: palmVy,
          });
    if (!recompute || inContactPhase) this.s.palmVxy = reach ? { x: palmVx, y: palmVy } : { x: 0, y: 0 };
    for (const [i, side, sgn] of [
      [0, 'sx', 1],
      [1, 'dx', -1],
    ] as const) {
      let q: ArmPose;
      let qd: ArmPose;
      let bias: ArmPose | undefined;
      if (reach) ({ q, qd, bias } = reach[i]);
      else ({ q, qd } = this.restPose(g0.stridePhase, sgn));
      if (lowering && this.s.fromPose && this.s.retractPose) {
        // Dalla ritrazione al riposo (smoothstep); lo scarto iniziale dalla posa di rilascio decade
        // con costante di tempo 50 ms, senza feedforward (come il vecchio bersaglio filtrato).
        const from = this.s.fromPose[i];
        const ret = this.s.retractPose[i];
        const goal = q;
        const goalRate = qd;
        const decay = Math.exp(-elapsed / tm.retractDecay);
        q = mapPose((k) => ret[k] + (goal[k] - ret[k]) * sArm + (from[k] - ret[k]) * decay);
        qd = mapPose((k) => goalRate[k] * sArm + (goal[k] - ret[k]) * sArmRate);
      } else if (raising && this.s.fromPose) {
        // Interpolazione in spazio giunti dalla posa d'ingresso (profilo smoothstep, velocità continua).
        const from = this.s.fromPose[i];
        const goal = q;
        const goalRate = qd;
        q = mapPose((k) => from[k] + (goal[k] - from[k]) * sArm);
        qd = mapPose((k) => goalRate[k] * sArm + (goal[k] - from[k]) * sArmRate);
      }
      poses.push(q);
      // Feedforward di coppia dell'IK (τ/kp), solo fuori dalle transizioni interpolate.
      if (bias && !raising) q = mapPose((k) => q[k] + bias[k]);
      this.ref(targets, `a_spalla_abd_${side}`, q.abd, qd.abd);
      // Riferimento entro il limite di `spalla_abd` (-0,50) con margine: niente urti sul fine corsa.
      targets[`a_spalla_abd_${side}`] = Math.max(targets[`a_spalla_abd_${side}`], -0.45);
      this.ref(targets, `a_spalla_flex_${side}`, q.flex, qd.flex);
      this.ref(targets, `a_spalla_rot_${side}`, q.rot, qd.rot);
      this.ref(targets, `a_gomito_${side}`, q.elbow, qd.elbow);
      this.ref(targets, `a_polso_flex_${side}`, clamp(q.wristFlex, -1.55, 1.15), qd.wristFlex);
      this.ref(targets, `a_polso_dev_${side}`, clamp(q.wristDev, -0.38, 0.38), qd.wristDev);
    }
    this.s.lastPose = [poses[0], poses[1]];

    // --- Rilascio: velocità necessaria raggiunta entro la frazione di passo configurata ---
    const releaseReady =
      step.interaction.releaseOnSpeed && v.z + Math.max(this.s.lastAcc, 0) * dt * st.releaseLeadSteps >= requiredSpeed;

    // --- Assistenza orizzontale limitata: servo sulla velocità orizzontale verso (vxr, vyr) ------
    let horizontalAssist: Vec3 = { x: 0, y: 0, z: 0 };
    if (pl && inContactPhase && step.interaction.assist && !releaseReady) {
      // PD sul pallone verso il riferimento orizzontale (x è libera nella presa a due palmi), più la
      // compensazione della spinta orizzontale del vincolo di presa misurata al passo precedente.
      const d = inp.graspDisturbance ?? { x: 0, y: 0, z: 0 };
      let fx = -ia.assistKp * (p.x - pl.xr) - ia.assistKd * (v.x - pl.vxc) - d.x;
      let fy = -ia.assistKp * (p.y - pl.yr) - ia.assistKd * (v.y - pl.vyc) - d.y;
      const f = Math.hypot(fx, fy);
      if (f > ia.assistMaxHorizontal) {
        fx *= ia.assistMaxHorizontal / f;
        fy *= ia.assistMaxHorizontal / f;
      }
      horizontalAssist = { x: fx, y: fy, z: 0 };
    }

    return {
      command: { tick: inp.tick, jointTargets: targets },
      horizontalAssist,
      grip: step.interaction.grip && !releaseReady,
      requiredSpeed,
      releaseReady,
      planAcceleration: planAcc,
    };
  }
}
