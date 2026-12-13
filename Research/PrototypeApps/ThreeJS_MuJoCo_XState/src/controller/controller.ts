import { releaseSpeed, type SimulationConfig } from '../model/config';
import type { ActuationCommand, ContactObservation, Vec3 } from '../physics/engine';
import { gaitAt } from './gait';
import { armIKSwivel, clamp, HAND_PALM, HAND_PALM_INWARD, wristForVerticalHand } from './kinematics';

export type JugglePhase = 'anticipate' | 'contact' | 'push' | 'release' | 'flight' | 'recover';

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
  private shoulderVel: [Vec3, Vec3] = [
    { x: 0, y: 0, z: 0 },
    { x: 0, y: 0, z: 0 },
  ];
  readonly zTarget: number;

  constructor(
    private readonly cfg: SimulationConfig,
    private readonly ff: FeedforwardRatios,
    headReferenceZ: number,
  ) {
    this.zTarget = headReferenceZ + cfg.juggle.targetHeadMultiple * cfg.athlete.nominalHeight;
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
  }

  get currentPlan(): ContactPlan | null {
    return this.plan;
  }

  private makePlan(z0: number, v0: number, x0: number, y0: number, axisX: number, axisY: number): ContactPlan {
    const j = this.cfg.juggle;
    const g = this.cfg.gravity;
    const zLow = z0 - j.cushionDepth;
    const zRel = zLow + j.pushStroke;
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
      vr: Math.min(v0, 0),
      ar: 0,
      aBrake: Math.min(brakingAcceleration(v0, j.cushionDepth), j.maxPlanAcceleration),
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

  /** `recompute` = stesso tick ricalcolato dopo un cambio di fase (non aggiorna la stima d'accelerazione). */
  compute(inp: ControllerInput, recompute = false): ControllerOutput {
    const { cfg } = this;
    const j = cfg.juggle;
    const dt = cfg.dt;
    const targets: Record<string, number> = {};

    // --- Corsa sul posto (gambe + bacino) --------------------------------------------
    const h = 0.004;
    const g0 = gaitAt(inp.time, cfg.athlete);
    const g1 = gaitAt(inp.time + h, cfg.athlete);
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
    targets['a_lombare_flex'] = 0;
    targets['a_lombare_lat'] = 0;
    targets['a_collo_flex'] = -0.2; // sguardo verso l'alto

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
    const requiredSpeed = releaseSpeed(cfg.gravity, this.zTarget, p.z);
    const inContactPhase = inp.phase === 'contact' || inp.phase === 'push';
    if (inContactPhase && this.plan === null) this.plan = this.makePlan(p.z, v.z, p.x, p.y, inp.headTop.x, inp.headTop.y);
    if (!inContactPhase && inp.phase !== 'release') this.plan = null;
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
    const axis = { x: inp.headTop.x, y: inp.headTop.y };
    let palmZ: number;
    let palmVz = 0;
    let follow = false;
    let cx = clamp(p.x, axis.x - 0.35, axis.x + 0.35);
    let cy = clamp(p.y, axis.y - 0.35, axis.y + 0.35);
    switch (inp.phase) {
      case 'flight':
        palmZ = j.catchHeight - below - 0.12;
        cx = axis.x;
        cy = axis.y;
        break;
      case 'recover':
        palmZ = j.catchHeight - below - 0.04;
        break;
      case 'anticipate': {
        // Sincronizzazione: negli ultimi `syncTime` secondi prima dell'impatto i palmi accelerano
        // verso il basso fino a `syncRatio`·v del pallone, così la presa inizia con velocità simili.
        const palmCatch = j.catchHeight - below;
        if (this.antZ === null || recompute) {
          this.antZ ??= this.palmL?.z ?? palmCatch;
        }
        if (!recompute) {
          const gap = p.z - below - this.antZ;
          const tti = v.z < 0 ? gap / (this.antV - v.z) : Infinity;
          // La discesa si ferma dopo `syncDepth` metri (niente fuga del riferimento verso il basso).
          const room = this.antZ - (palmCatch - j.syncDepth);
          const vGoal = tti < j.syncTime && room > 0 ? Math.max(j.syncRatio * v.z, -room / 0.01) : 0;
          const aMax = 250;
          this.antV += clamp(vGoal - this.antV, -aMax * dt, aMax * dt);
          this.antZ += this.antV * dt;
        }
        palmZ = this.antZ;
        palmVz = this.antV;
        follow = true;
        cx = clamp(p.x, axis.x - 0.35, axis.x + 0.35);
        cy = clamp(p.y, axis.y - 0.35, axis.y + 0.35);
        break;
      }
      case 'contact':
      case 'push': {
        // Le mani (con il pallone in presa) inseguono il riferimento integrato dal controllore;
        // in orizzontale il riferimento converge sull'asse della testa.
        palmZ = (pl ? pl.zr : p.z) - below;
        palmVz = pl ? pl.vr : v.z;
        cx = pl ? pl.xr : axis.x;
        cy = pl ? pl.yr : axis.y;
        follow = true;
        break;
      }
      case 'release':
        // Presa disattivata: le mani frenano e il pallone, più veloce, si separa.
        this.releasePalmZ ??= (this.palmL?.z ?? p.z - below) - 0.02;
        palmZ = this.releasePalmZ;
        cx = axis.x;
        cy = axis.y;
        follow = true;
        break;
    }
    if (inp.phase !== 'release') this.releasePalmZ = null;
    if (inp.phase !== 'anticipate') {
      this.antZ = null;
      this.antV = 0;
    }
    const spacing = j.palmHalfSpacing;
    const rawL = { x: cx, y: cy + spacing, z: palmZ };
    const rawR = { x: cx, y: cy - spacing, z: palmZ };
    // Fuori dal contatto i bersagli sono filtrati (costante di tempo 50 ms) per evitare salti;
    const aZ = follow ? 1 : 1 - Math.exp(-dt / 0.05);
    const aXY = follow ? 1 : 1 - Math.exp(-dt / 0.05);
    const blend = (prev: Vec3 | null, next: Vec3): Vec3 =>
      prev === null
        ? next
        : { x: prev.x + aXY * (next.x - prev.x), y: prev.y + aXY * (next.y - prev.y), z: prev.z + aZ * (next.z - prev.z) };
    this.palmL = blend(this.palmL, rawL);
    this.palmR = blend(this.palmR, rawR);

    for (const [side, sgn, palm, shoulder, arm, sv] of [
      ['sx', 1, this.palmL, inp.shoulderLeft, inp.armLeft, this.shoulderVel[0]],
      ['dx', -1, this.palmR, inp.shoulderRight, inp.armRight, this.shoulderVel[1]],
    ] as const) {
      const wx = palm.x - shoulder.x;
      const wy = palm.y + sgn * HAND_PALM_INWARD - shoulder.y;
      const wz = palm.z - HAND_PALM - shoulder.z;
      const hh = 0.005;
      // Gomiti aperti verso l'esterno (swivel attorno alla retta spalla-polso); il polso resta sul bersaglio.
      const sw = cfg.athlete.elbowSwivel;
      const a0 = armIKSwivel(wx, wy, wz, sgn, sw);
      const a1 = armIKSwivel(wx - sv.x * hh, wy - sv.y * hh, wz + (palmVz - sv.z) * hh, sgn, sw);
      this.ref(targets, `a_spalla_abd_${side}`, a0.abd, (a1.abd - a0.abd) / hh);
      // Riferimento entro il limite di `spalla_abd` (-0,50) con margine: niente urti sul fine corsa.
      targets[`a_spalla_abd_${side}`] = Math.max(targets[`a_spalla_abd_${side}`], -0.45);
      this.ref(targets, `a_spalla_flex_${side}`, a0.flex, (a1.flex - a0.flex) / hh);
      this.ref(targets, `a_spalla_rot_${side}`, a0.rot, (a1.rot - a0.rot) / hh);
      this.ref(targets, `a_gomito_${side}`, a0.elbow, (a1.elbow - a0.elbow) / hh);
      // Mano verticale rispetto alla posa MISURATA del braccio (compensa il ritardo di spalla e gomito).
      const w0 = wristForVerticalHand(arm);
      const w1 = wristForVerticalHand({
        abd: arm.abd + arm.abdRate * hh,
        flex: arm.flex + arm.flexRate * hh,
        rot: arm.rot + arm.rotRate * hh,
        elbow: arm.elbow + arm.elbowRate * hh,
      });
      this.ref(targets, `a_polso_flex_${side}`, clamp(w0.flex, -1.55, 1.15), (w1.flex - w0.flex) / hh);
      this.ref(targets, `a_polso_dev_${side}`, clamp(w0.dev, -0.38, 0.38), (w1.dev - w0.dev) / hh);
    }

    // --- Rilascio: velocità necessaria raggiunta entro la frazione di passo configurata ---
    const releaseReady =
      inp.phase === 'push' && v.z + Math.max(this.lastAcc, 0) * dt * j.releaseLeadSteps >= requiredSpeed;

    // --- Assistenza orizzontale limitata: servo sulla velocità orizzontale verso (vxr, vyr) ------
    let horizontalAssist: Vec3 = { x: 0, y: 0, z: 0 };
    if (pl && inContactPhase && !releaseReady) {
      // PD sul pallone verso il riferimento orizzontale (x è libera nella presa a due palmi).
      let fx = -j.assistKp * (p.x - pl.xr) - j.assistKd * (v.x - pl.vxr);
      let fy = -j.assistKp * (p.y - pl.yr) - j.assistKd * (v.y - pl.vyr);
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
