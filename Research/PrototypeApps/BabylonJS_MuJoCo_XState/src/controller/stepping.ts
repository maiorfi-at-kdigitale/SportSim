/**
 * Generatore di passo con appoggi ancorati nel mondo (funzioni pure, nessuno stato).
 *
 * Il passo è descritto da una fase integrata persistente φ [passi] (vedi `locomotionState.ts`): il
 * piede sinistro atterra a φ pari, il destro a φ dispari; per ciascun piede ψ ∈ [0, 1) è la fase sulla
 * falcata (2 passi) e il piede è in appoggio per ψ < `duty`. Con `duty` > 0,5 c'è doppio appoggio
 * (attesa, camminata); con `duty` < 0,5 c'è una fase di volo (corsa).
 *
 * - In appoggio la caviglia resta FERMA nel mondo nel punto di atterraggio: le gambe sono risolte con
 *   l'IK dalla posa del bacino, quindi il piede non segue il corpo (niente slittamento imposto).
 * - In oscillazione la caviglia va dal punto di stacco al punto d'atterraggio previsto: il bacino
 *   estrapolato a metà del prossimo appoggio (velocità, accelerazione e yaw del moto realizzato) più
 *   l'offset nominale del piede, così l'appoggio successivo resta simmetrico attorno all'anca.
 * - La cadenza cresce con la velocità realizzata finché l'escursione dell'appoggio resta raggiungibile.
 *
 * Coordinate del solver: piano XY, Z verticale; posa planare come in `planarMotion.ts`.
 */
import type { ArmAngles, GaitConfig } from '../model/config';
import { localToWorld, worldToLocal, wrapAngle, type PlanarPose, type PlanarVector } from '../locomotion/planarMotion';
import { ANKLE_HEIGHT, HIP_HALF_WIDTH, HIP_HEIGHT0, legIK, legLength, type GaitTargets, type LegTargets } from './gait';

export type FootSide = 'sx' | 'dx';
export const SIDES: readonly FootSide[] = ['sx', 'dx'];
const sideSign = (s: FootSide) => (s === 'sx' ? 1 : -1);

/** Appoggio di un piede nel mondo: posizione della caviglia e yaw del piede [m, rad]. */
export interface Foothold {
  x: number;
  y: number;
  yaw: number;
}

/** Stato discreto di un piede: in appoggio (ancorato) o in oscillazione (da `anchor` verso `target`). */
export interface FootState {
  phase: 'stance' | 'swing';
  /** Appoggio: punto fermo nel mondo. Oscillazione: punto di stacco. */
  anchor: Foothold;
  /** Oscillazione: punto d'atterraggio previsto (aggiornato a ogni tick fino all'atterraggio). */
  target: Foothold;
  /** Fase ψ allo stacco (avanzamento dell'oscillazione = (ψ - liftPsi)/(1 - liftPsi)). */
  liftPsi: number;
}

/** Pesi delle andature (attesa, corsa); la camminata è il complemento. */
export interface GaitWeights {
  ready: number;
  run: number;
}

/** Parametri del passo correnti, miscelati dalle andature e adattati alla velocità realizzata. */
export interface StepParams {
  /** Cadenza [passi/s]. */
  cadence: number;
  /** Frazione della falcata in appoggio per piede. */
  duty: number;
  swingHeight: number;
  crouch: number;
  bob: number;
  sway: number;
  /** Inclinazione in avanti del busto [rad] (positiva = avanti). */
  trunkLean: number;
  /** Semi-distanza laterale dei piedi e anticipo dei piedi rispetto al bacino [m]. */
  halfWidth: number;
  footForward: number;
  /** Peso della corsa (volo balistico, calcio del tallone, spinta di punta). */
  run: number;
  walk: number;
  ready: number;
}

const clamp = (x: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, x));
const lerp = (a: number, b: number, t: number) => a + (b - a) * t;
const smooth = (x: number) => {
  const u = clamp(x, 0, 1);
  return u * u * (3 - 2 * u);
};

/** Fase sulla falcata [0, 1) del piede `side` alla fase di passo φ (0 = atterraggio). */
export function footPsi(phi: number, side: FootSide): number {
  const u = side === 'sx' ? phi : phi + 1;
  return (((u % 2) + 2) % 2) / 2;
}

/**
 * Cadenza della camminata [passi/s] perché l'escursione dell'appoggio resti entro i limiti per la
 * velocità del bacino `v` (riferimento del corpo) e la rotazione `wz`. Escursione = |v|·tAppoggio con
 * tAppoggio = 2·duty/cadenza; limite ellittico (avanti/indietro, laterale) e sulla rotazione.
 */
export function walkCadence(cfg: GaitConfig, v: PlanarVector, wz: number, duty: number): number {
  const w = cfg.walk;
  const lx = v.x >= 0 ? w.sweepForward : w.sweepBackward;
  const need = Math.max(2 * duty * Math.hypot(v.x / lx, v.y / w.sweepLateral), (2 * duty * Math.abs(wz)) / w.sweepYaw);
  return clamp(Math.max(w.minCadence, need), w.minCadence, w.maxCadence);
}

/** Parametri del passo per i pesi delle andature e il moto realizzato (riferimento del corpo). */
export function stepParams(cfg: GaitConfig, weights: GaitWeights, v: PlanarVector, wz: number): StepParams {
  const run = clamp(weights.run, 0, 1);
  const ready = clamp(weights.ready, 0, 1 - run);
  const walk = 1 - run - ready;
  const speed = Math.hypot(v.x, v.y);
  // Quota laterale del moto (0 avanti/indietro, 1 di lato): appoggio più breve e bacino più basso.
  const lateral = speed > 1e-6 ? (v.y / speed) ** 2 : 0;
  const walkDuty = lerp(cfg.walk.duty, cfg.walk.lateralDuty, lateral);
  const fWalk = walkCadence(cfg, v, wz, walkDuty);
  const fRun = Math.min(cfg.run.maxCadence, cfg.run.cadence + cfg.run.cadencePerSpeed * Math.max(0, speed - cfg.walkRunThreshold));
  const mix = (r: number, w: number, c: number) => ready * r + walk * w + run * c;
  const lateralShare = clamp(speed / cfg.walkRunThreshold, 0, 1) * lateral;
  return {
    cadence: mix(cfg.ready.cadence, fWalk, fRun),
    duty: mix(cfg.ready.duty, walkDuty, cfg.run.duty),
    swingHeight: mix(cfg.ready.swingHeight, cfg.walk.swingHeight, cfg.run.swingHeight),
    crouch: mix(cfg.ready.crouch, cfg.walk.crouch + cfg.walk.lateralCrouch * lateralShare, cfg.run.crouch),
    bob: mix(cfg.ready.bob, cfg.walk.bob, 0),
    sway: mix(cfg.ready.sway, cfg.walk.sway, 0),
    trunkLean: mix(cfg.ready.trunkLean, cfg.walk.trunkLean, cfg.run.trunkLean),
    halfWidth: mix(cfg.stanceHalfWidth, cfg.stanceHalfWidth, HIP_HALF_WIDTH + 0.01),
    footForward: mix(cfg.footForward, cfg.footForward, 0),
    run,
    walk,
    ready,
  };
}

/** Offset nominale della caviglia nel riferimento del bacino a metà appoggio [m]. */
export function nominalFoot(cfg: GaitConfig, side: FootSide, p: StepParams, vy: number): PlanarVector {
  const tS = (2 * p.duty) / p.cadence;
  // Passi laterali: i piedi si allargano quanto serve perché l'appoggio non oltrepassi la linea mediana.
  const w = Math.max(p.halfWidth, cfg.innerFootY + (Math.abs(vy) * tS) / 2);
  return { x: p.footForward, y: sideSign(side) * Math.min(w, cfg.outerFootY) };
}

/**
 * Moto realizzato del bacino (mondo): velocità, velocità desiderata (dopo i limiti) verso cui converge
 * con accelerazione di modulo `accel`, velocità di yaw.
 */
export interface PelvisMotion {
  vx: number;
  vy: number;
  /** Velocità desiderata dall'integratore [m/s] e modulo dell'accelerazione corrente [m/s²]. */
  wantX: number;
  wantY: number;
  accel: number;
  wz: number;
}

/**
 * Posa del bacino estrapolata di `t` secondi: la velocità converge verso quella desiderata con
 * l'accelerazione corrente (una frenata si ferma a velocità nulla, un avvio accelera); lo yaw avanza di
 * wz·t limitato a ±`maxYaw`.
 */
export function extrapolatePelvis(pose: PlanarPose, m: PelvisMotion, t: number, maxYaw: number): PlanarPose {
  const n = 6;
  const h = t / n;
  let x = pose.x;
  let y = pose.y;
  let vx = m.vx;
  let vy = m.vy;
  for (let k = 0; k < n; k++) {
    let dx = m.wantX - vx;
    let dy = m.wantY - vy;
    const dv = Math.hypot(dx, dy);
    const max = Math.max(0, m.accel) * h;
    if (dv > max && dv > 0) {
      dx *= max / dv;
      dy *= max / dv;
    }
    const nvx = vx + dx;
    const nvy = vy + dy;
    x += 0.5 * (vx + nvx) * h;
    y += 0.5 * (vy + nvy) * h;
    vx = nvx;
    vy = nvy;
  }
  return { x, y, yaw: pose.yaw + clamp(m.wz * t, -maxYaw, maxYaw) };
}

/**
 * Punto d'atterraggio del piede: bacino estrapolato a metà del prossimo appoggio (tra `tToTouch` + tS/2)
 * più l'offset nominale ruotato con lo yaw previsto. Yaw del piede = yaw previsto del bacino.
 */
export function landingTarget(
  cfg: GaitConfig,
  side: FootSide,
  pose: PlanarPose,
  m: PelvisMotion,
  p: StepParams,
  tToTouch: number,
): Foothold {
  const tS = (2 * p.duty) / p.cadence;
  const mid = extrapolatePelvis(pose, m, Math.max(0, tToTouch) + tS / 2, cfg.walk.sweepYaw);
  const vLocal = worldToLocal({ x: m.vx, y: m.vy }, pose.yaw);
  const off = localToWorld(nominalFoot(cfg, side, p, vLocal.y), mid.yaw);
  return { x: mid.x + off.x, y: mid.y + off.y, yaw: mid.yaw };
}

/**
 * Profilo verticale dell'oscillazione: 16·u²(1-u)² con u = s^0,75 (picco al 40%: il piede si alza
 * presto e scende con calma; velocità verticale nulla allo stacco e all'atterraggio).
 */
export const swingLift = (s: number) => {
  const u = Math.pow(clamp(s, 0, 1), 0.75);
  return 16 * u * u * (1 - u) * (1 - u);
};

/**
 * Posa della caviglia in oscillazione all'avanzamento `s` ∈ [0, 1]: il piede si stacca, poi trasla e
 * ruota verso il bersaglio (profilo smoothstep tra il 10% e il 75%) e nell'ultimo quarto scende in
 * verticale sul bersaglio: tocca il suolo senza velocità orizzontale (niente strisciamento all'atterraggio).
 */
export function swingFoot(anchor: Foothold, target: Foothold, s: number, height: number): Foothold & { lift: number } {
  const h = smooth((s - 0.1) / 0.65);
  return {
    x: anchor.x + (target.x - anchor.x) * h,
    y: anchor.y + (target.y - anchor.y) * h,
    yaw: anchor.yaw + wrapAngle(target.yaw - anchor.yaw) * h,
    lift: height * swingLift(s),
  };
}

/** Distanza anca-caviglia oltre cui l'estensione satura e suo limite (coscia + tibia = 0,82 m) [m]. */
export const LEG_SOFT = 0.78;
export const LEG_MAX = 0.812;
/** Compenetrazione della caviglia d'appoggio nel suolo [m]: carica il piede (trasferimento del peso). */
export const STANCE_PRELOAD = 0.004;
/** Distanza orizzontale caviglia-punta del piede (box in athlete.xml: 0,05 + 0,12) [m]. */
const TOE = 0.17;
const clampAbd = (a: number) => clamp(a, -0.35, 0.55);
/** Entro i limiti di `caviglia_flex` in athlete.xml (-0,60…0,80) con margine. */
const clampAnkle = (a: number) => clamp(a, -0.55, 0.75);

/** Quota del bacino (riferimento di `root_z`) alla fase φ con i parametri `p` [m]. */
export function pelvisHeight(cfg: GaitConfig, phi: number, p: StepParams, g: number): number {
  // Andature a piedi: bacino abbassato, più alto a metà dell'appoggio singolo (φ ≡ duty mod 1).
  const zWalk = -p.crouch + p.bob * Math.cos(2 * Math.PI * (phi - p.duty));
  if (p.run <= 0) return zWalk;
  // Corsa: avvallamento sinusoidale in appoggio e parabola balistica in volo (velocità continua).
  const r = cfg.run;
  const T = 1 / p.cadence;
  const sigma = Math.min(0.95, 2 * r.duty);
  const tS = sigma * T;
  const tF = T - tS;
  const v0 = (g * tF) / 2;
  const dip = (v0 * tS) / Math.PI;
  const hTouch = legLength(r.touchdownKnee) + ANKLE_HEIGHT;
  const u = ((phi % 1) + 1) % 1;
  const tau = u * T;
  const hip = tau < tS ? hTouch - dip * Math.sin((Math.PI * tau) / tS) : hTouch + v0 * (tau - tS) - 0.5 * g * (tau - tS) ** 2;
  const zRun = hip - HIP_HEIGHT0 - r.crouch;
  return lerp(zWalk, zRun, p.run);
}

/** Spostamento laterale del bacino verso il piede d'appoggio (riferimento del corpo, +y = sinistra) [m]. */
export function pelvisSway(phi: number, p: StepParams): number {
  return p.sway * Math.cos(Math.PI * (phi - p.duty));
}

/** Piede espresso per l'IK: caviglia nel mondo, quota sopra il suolo, spinta di punta e oscillazione. */
export interface FootPose extends Foothold {
  /** Quota della caviglia [m]. */
  z: number;
  /** Flessione plantare della spinta di punta [rad]. */
  push: number;
  /** Avanzamento dell'oscillazione (null in appoggio). */
  swing: number | null;
}

/** Esito dell'IK di una gamba: riferimenti articolari e scarto imposto dai limiti d'escursione [m]. */
export interface LegSolution {
  leg: LegTargets;
  /** Distanza tra la caviglia richiesta e quella raggiungibile (0 = nessun limite attivo) [m]. */
  clamped: number;
}

/**
 * IK di una gamba dal piede nel mondo e dalla posa del bacino. La caviglia è limitata alla zona
 * raggiungibile (avanti/indietro, interno/esterno, lunghezza della gamba): lo scarto viene RESTITUITO
 * (non nascosto) perché la telemetria lo riporti accanto allo slittamento misurato nel solver.
 */
export function legFromFoot(
  cfg: GaitConfig,
  side: FootSide,
  foot: FootPose,
  pelvis: PlanarPose,
  rootZ: number,
  p: StepParams,
  extras: { kneeLift: number; hipSwing: number },
): LegSolution {
  const sgn = sideSign(side);
  const local = worldToLocal({ x: foot.x - pelvis.x, y: foot.y - pelvis.y }, pelvis.yaw);
  const ly = sgn * local.y; // lato esterno positivo per entrambe le gambe
  const cx = clamp(local.x, -cfg.reachBackward, cfg.reachForward);
  const cy = clamp(ly, cfg.innerFootY, cfg.outerFootY);
  let clamped = Math.hypot(cx - local.x, cy - ly);
  const yawRel = wrapAngle(foot.yaw - pelvis.yaw);
  const rot = clamp(yawRel, -cfg.maxHipRot, cfg.maxHipRot);
  clamped += Math.abs(rot - yawRel) * 0.1; // rotazione oltre il limite: arco a 10 cm dalla caviglia
  const hipZ = HIP_HEIGHT0 + rootZ;
  let d = hipZ - foot.z - TOE * Math.sin(foot.push);
  let x = cx;
  let y = cy - HIP_HALF_WIDTH;
  // Limite morbido dell'estensione: oltre LEG_SOFT la distanza anca-caviglia satura (tanh) verso
  // LEG_MAX < coscia + tibia, così il ginocchio non arriva mai alla singolarità (gamba tesa, IK
  // ipersensibile). Si accorcia la verticale (la caviglia si alza: tallone che si stacca) senza
  // spostare il piede in orizzontale; l'accorciamento è restituito come scarto.
  const reach = Math.hypot(x, y, d);
  if (reach > LEG_SOFT) {
    const r = LEG_SOFT + (LEG_MAX - LEG_SOFT) * Math.tanh((reach - LEG_SOFT) / (LEG_MAX - LEG_SOFT));
    const hz = Math.hypot(x, y);
    if (hz < r) d = Math.sqrt(r * r - hz * hz);
    else {
      const k = r / reach;
      x *= k;
      y *= k;
      d *= k;
    }
    clamped += reach - r;
  }
  // Gamba destra risolta come speculare della sinistra (y opposto, stessi angoli).
  // Problema speculare per la destra: anche lo yaw relativo del piede cambia segno.
  const ik = legIK(x, y, -d, sgn * rot);
  let hip = ik.hip;
  let knee = ik.knee;
  if (foot.swing !== null && p.run > 0) {
    // Corsa: calcio del tallone e risalita della coscia nell'oscillazione (nulli a stacco e atterraggio).
    const s = foot.swing;
    const lift = smooth(s / 0.3) * (1 - smooth((s - 0.6) / 0.4));
    knee += extras.kneeLift * lift * p.run;
    hip += extras.hipSwing * Math.sin(Math.PI * s) ** 2 * p.run;
  }
  const abd = clampAbd(ik.abd);
  // Suola parallela al suolo con anca flessa, abdotta e ruotata (meno la spinta di punta).
  const flat = flatFootAnkle(hip, abd, sgn * rot, knee);
  const ankle = clampAnkle(flat.flex - foot.push);
  return { leg: { hip, knee, ankle, abd, rot: sgn * rot, inv: clamp(flat.inv, -0.28, 0.28) }, clamped };
}

/**
 * Angoli di caviglia (flessione, inversione) che tengono la suola orizzontale data la catena della
 * gamba sinistra (o la speculare per la destra): anca flessione (asse −Y) → abduzione (X) → rotazione
 * (Z) → ginocchio (Y) → caviglia flessione (−Y) → inversione (X), come in athlete.xml.
 */
export function flatFootAnkle(hip: number, abd: number, rot: number, knee: number): { flex: number; inv: number } {
  // Verticale del mondo nel riferimento della tibia: v = (Ry(−hip)·Rx(abd)·Rz(rot)·Ry(knee))ᵀ·ez.
  let v: [number, number, number] = [0, 0, 1];
  const ry = (a: number, [x, y, z]: [number, number, number]): [number, number, number] => [x * Math.cos(a) - z * Math.sin(a), y, x * Math.sin(a) + z * Math.cos(a)];
  const rx = (a: number, [x, y, z]: [number, number, number]): [number, number, number] => [x, y * Math.cos(a) + z * Math.sin(a), -y * Math.sin(a) + z * Math.cos(a)];
  const rz = (a: number, [x, y, z]: [number, number, number]): [number, number, number] => [x * Math.cos(a) + y * Math.sin(a), -x * Math.sin(a) + y * Math.cos(a), z];
  // Trasposte applicate in ordine dalla radice: Ry(−hip)ᵀ, Rx(abd)ᵀ, Rz(rot)ᵀ, Ry(knee)ᵀ.
  v = ry(-hip, v);
  v = rx(abd, v);
  v = rz(rot, v);
  v = ry(knee, v);
  // Piede: Ry(−flex)·Rx(inv)·ez = v  →  inv = asin(−v_y), −flex = atan2(v_x, v_z).
  const inv = Math.asin(clamp(-v[1], -1, 1));
  const flex = -Math.atan2(v[0], v[2]);
  return { flex, inv };
}

/** Braccia della postura reattiva/corsa: angoli e velocità del braccio sinistro (destro speculare). */
export interface ArmReference {
  q: ArmAngles;
  qd: ArmAngles;
}

/**
 * Braccia dell'andatura: postura reattiva (davanti, leggermente flesse) con piccola oscillazione in
 * camminata, braccia da corsa (gomito flesso, oscillazione ampia) in corsa. Il braccio oscilla in
 * opposizione alla gamba dello stesso lato.
 */
export function gaitArms(cfg: GaitConfig, side: FootSide, phi: number, p: StepParams): ArmReference {
  const a = cfg.arms;
  const base = (k: keyof ArmAngles) => lerp(a.ready[k], a.run[k], p.run);
  const amp = p.walk * a.walkSwing + p.run * a.runSwing;
  const stride = phi / 2;
  const u = 2 * Math.PI * (stride - 0.16 - (side === 'sx' ? 0 : 0.5));
  const uRate = Math.PI * p.cadence; // 2π · (passi/s)/2
  const q: ArmAngles = {
    abd: base('abd'),
    flex: base('flex') + amp * Math.cos(u),
    rot: base('rot'),
    elbow: base('elbow'),
    wristFlex: base('wristFlex'),
    wristDev: base('wristDev'),
  };
  const qd: ArmAngles = { abd: 0, flex: -amp * Math.sin(u) * uRate, rot: 0, elbow: 0, wristFlex: 0, wristDev: 0 };
  return { q, qd };
}

/**
 * Riferimenti di gambe e bacino da piedi e posa del bacino (una valutazione; il controllore ne usa
 * due a distanza `h` per il feedforward di velocità).
 */
export function gaitTargetsFrom(
  cfg: GaitConfig,
  feet: Record<FootSide, FootPose>,
  pelvis: PlanarPose,
  phi: number,
  p: StepParams,
  g: number,
): GaitTargets & { clamped: Record<FootSide, number> } {
  const rootZ = pelvisHeight(cfg, phi, p, g);
  const extras = { kneeLift: cfg.run.kneeLift, hipSwing: cfg.run.hipSwing };
  const L = legFromFoot(cfg, 'sx', feet.sx, pelvis, rootZ, p, extras);
  const R = legFromFoot(cfg, 'dx', feet.dx, pelvis, rootZ, p, extras);
  const inL = feet.sx.swing === null;
  const inR = feet.dx.swing === null;
  const support: GaitTargets['support'] = inL && inR ? 'both' : inL ? 'sx' : inR ? 'dx' : null;
  const psiS = footPsi(phi, support === 'dx' ? 'dx' : 'sx');
  return {
    left: L.leg,
    right: R.leg,
    rootZ,
    rootZVel: 0,
    support,
    stanceProgress: support === 'sx' || support === 'dx' ? clamp(psiS / p.duty, 0, 1) : null,
    flightProgress: support === null ? 0 : null,
    stridePhase: footPsi(phi, 'sx'),
    clamped: { sx: L.clamped, dx: R.clamped },
  };
}

/**
 * Appoggio bipodale fermo nella postura d'attesa (piedi nella posa nominale rispetto al bacino), per
 * chi usa il controllore senza stato locomotorio (test del fondamentale in isolamento).
 */
export function standingGait(config: { locomotion: { gait: GaitConfig }; gravity: number }): GaitTargets {
  const cfg = config.locomotion.gait;
  const p = stepParams(cfg, { ready: 1, run: 0 }, { x: 0, y: 0 }, 0);
  const pelvis: PlanarPose = { x: 0, y: 0, yaw: 0 };
  const foot = (side: FootSide): FootPose => ({ ...nominalFoot(cfg, side, p, 0), yaw: 0, z: ANKLE_HEIGHT - STANCE_PRELOAD, push: 0, swing: null });
  // Fase a metà doppio appoggio: oscillazione verticale nulla rispetto alla media.
  const t = gaitTargetsFrom(cfg, { sx: foot('sx'), dx: foot('dx') }, pelvis, p.duty + 0.25, { ...p, bob: 0 }, config.gravity);
  return { ...t, support: 'both', stanceProgress: null };
}
