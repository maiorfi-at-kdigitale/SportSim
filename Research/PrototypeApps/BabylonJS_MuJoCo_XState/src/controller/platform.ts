import type { BagherDefinition } from '../fundamentals/bagher';
import type { PlanarVector } from '../locomotion/planarMotion';
import type { Vec3 } from '../physics/engine';
import { ANKLE_HEIGHT, HIP_HALF_WIDTH, HIP_HEIGHT0, legIK, legLength, type LegTargets } from './gait';
import type { ArmPose } from './gestureState';
import { clamp, FOREARM, toBodyFrame, UPPER_ARM, type V3 } from './kinematics';
import { flatFootAnkle } from './stepping';

/**
 * Piano del bagher: geometria di avambracci e spalle, legge del rimbalzo e profilo del colpo.
 * Funzioni pure, unità SI, mondo Z-up. Il pallone non è mai comandato: il controllore orienta il piano e
 * gli dà velocità, il contatto nel solver produce l'uscita.
 */

/** Quote della catena bacino–tronco–spalla in athlete.xml [m]. */
const TORSO_ABOVE_PELVIS = 0.05;
const SHOULDER_ABOVE_TORSO = 0.45;
const SHOULDER_HALF_WIDTH = 0.19;
/** Compenetrazione dei piedi d'appoggio che li mantiene carichi [m]. */
const STANCE_PRELOAD = 0.004;

const dot = (a: V3, b: V3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a: V3, b: V3): V3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const lin = (a: number, x: V3, b: number, y: V3): V3 => [a * x[0] + b * y[0], a * x[1] + b * y[1], a * x[2] + b * y[2]];
const unit = (a: V3): V3 => {
  const n = Math.hypot(...a) || 1;
  return [a[0] / n, a[1] / n, a[2] / n];
};

/** Orientamento del piano: normale (verso il pallone), direzione degli avambracci, lato sinistro. */
export interface PlatformFrame {
  n: V3;
  d: V3;
  l: V3;
}

/** Riferimento del piano da normale e yaw del corpo (gli avambracci puntano in avanti nel piano). */
export function platformFrame(n: V3, yaw: number): PlatformFrame {
  const f: V3 = [Math.cos(yaw), Math.sin(yaw), 0];
  const d = unit(lin(1, f, -dot(f, n), n));
  return { n, d, l: cross(n, d) };
}

/** Rotazione del piano attorno al suo asse laterale: `angle` > 0 abbassa le mani. */
export function pitchPlatform(p: PlatformFrame, angle: number): PlatformFrame {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  return { n: lin(c, p.n, s, p.d), d: lin(c, p.d, -s, p.n), l: p.l };
}

export interface Rebound {
  /** Normale del piano nel mondo. */
  n: V3;
  /** Velocità del piano lungo la normale all'impatto [m/s]. */
  speed: number;
  /** Normale o velocità limitate: l'uscita richiesta non è esattamente realizzabile. */
  limited: boolean;
}

/** Uscita da un piano senza attrito: v' = v − (1 + e)·(v·n − u)·n. */
export function reboundVelocity(v: Vec3, n: V3, speed: number, e: number): Vec3 {
  const j = (1 + e) * (v.x * n[0] + v.y * n[1] + v.z * n[2] - speed);
  return { x: v.x - j * n[0], y: v.y - j * n[1], z: v.z - j * n[2] };
}

/**
 * Inversione del rimbalzo: normale e velocità del piano che trasformano `vIn` in `vOut`. Senza attrito
 * la variazione di velocità è parallela alla normale, quindi la direzione d'uscita è decisa solo
 * dall'orientamento del piano. I limiti d'inclinazione sono nel riferimento del corpo; con la normale
 * limitata si conserva la velocità verticale d'uscita (quota del rilancio).
 */
export function solveRebound(vIn: Vec3, vOut: Vec3, yaw: number, limits: BagherDefinition['params']['platform']): Rebound {
  const dz = Math.max(vOut.z - vIn.z, 1e-3);
  const f: V3 = [Math.cos(yaw), Math.sin(yaw), 0];
  const l: V3 = [-Math.sin(yaw), Math.cos(yaw), 0];
  const dv: V3 = [vOut.x - vIn.x, vOut.y - vIn.y, dz];
  const forward = Math.atan2(dot(dv, f), dz);
  const lateral = Math.atan2(dot(dv, l), dz);
  const a = clamp(forward, -limits.maxBackwardTilt, limits.maxForwardTilt);
  const b = clamp(lateral, -limits.maxLateralTilt, limits.maxLateralTilt);
  const n = unit([Math.tan(a) * f[0] + Math.tan(b) * l[0], Math.tan(a) * f[1] + Math.tan(b) * l[1], 1]);
  const j = dz / n[2];
  const raw = vIn.x * n[0] + vIn.y * n[1] + vIn.z * n[2] + j / (1 + limits.restitution);
  const speed = clamp(raw, limits.minSpeed, limits.maxSpeed);
  return { n, speed, limited: a !== forward || b !== lateral || speed !== raw };
}

/** Riferimenti di un braccio nel piano: angoli del braccio più adduzione orizzontale della spalla. */
export interface PlatformArm {
  q: ArmPose;
  add: number;
}

/**
 * Braccia che realizzano il piano: gli assi dei due avambracci giacciono nel piano (normale `n`),
 * convergono verso le mani giunte e hanno la faccia rivolta lungo `n`; la distanza di ciascuna spalla
 * dal piano è assorbita dalla flessione del gomito. Soluzione esatta in forma chiusa.
 * `R` = orientamento del tronco (3×3 per righe, corpo→mondo).
 */
export function platformArms(
  frame: PlatformFrame,
  shoulders: readonly [Vec3, Vec3],
  R: ArrayLike<number>,
  def: BagherDefinition,
): [PlatformArm, PlatformArm] {
  const { platform: p, posture } = def.params;
  const { n, d, l } = frame;
  const half: V3 = [
    (shoulders[0].x - shoulders[1].x) / 2,
    (shoulders[0].y - shoulders[1].y) / 2,
    (shoulders[0].z - shoulders[1].z) / 2,
  ];
  // La spalla più vicina al piano resta comunque sopra di `shoulderAbove`: nessun gomito iperesteso.
  const above = p.shoulderAbove + Math.abs(dot(half, n));
  const nt = toBodyFrame(R, n);
  return ([1, -1] as const).map((sgn) => {
    const elbow = Math.asin(clamp((above + sgn * dot(half, n)) / UPPER_ARM, 0, 0.9));
    const reach = UPPER_ARM * Math.cos(elbow) + FOREARM;
    const sin = clamp((sgn * p.wristHalfSpacing - sgn * dot(half, l)) / reach, -0.7, 0.7);
    const a = lin(Math.sqrt(1 - sin * sin), d, sin, l);
    const u = lin(Math.cos(elbow), a, -Math.sin(elbow), n);
    // Riferimento del tronco; il braccio destro è speculare in y.
    const ut = toBodyFrame(R, u);
    const at = toBodyFrame(R, a);
    ut[1] *= sgn;
    at[1] *= sgn;
    const nm: V3 = [nt[0], sgn * nt[1], nt[2]];
    // R = Rz(ψ)·R−y(flex)·Rz(rot): omero lungo u, asse del gomito y = −a × n.
    const psi = Math.atan2(ut[1], ut[0]);
    const flex = Math.acos(clamp(-ut[2], -1, 1));
    const y = cross(at, nm);
    const h: V3 = [-y[0], -y[1], -y[2]];
    const hx = h[0] * Math.cos(psi) + h[1] * Math.sin(psi);
    const hy = -h[0] * Math.sin(psi) + h[1] * Math.cos(psi);
    const vx = hx * Math.cos(flex) + h[2] * Math.sin(flex);
    return {
      add: -psi,
      q: { abd: 0, flex, rot: Math.atan2(-vx, hy), elbow, wristFlex: -posture.wristDown, wristDev: posture.wristClasp },
    };
  }) as [PlatformArm, PlatformArm];
}

/** Distanza nel piano tra l'asse delle spalle e il centro del piano, per un piano orizzontale [m]. */
export function platformReach(def: BagherDefinition): number {
  const p = def.params.platform;
  const cosE = Math.sqrt(1 - (p.shoulderAbove / UPPER_ARM) ** 2);
  const sin = (SHOULDER_HALF_WIDTH - p.wristHalfSpacing) / (UPPER_ARM * cosE + FOREARM);
  return (UPPER_ARM * cosE + p.centerFromElbow) * Math.sqrt(1 - sin * sin);
}

/** Quota dell'anca in appoggio a gamba quasi tesa (stessa di corsa e salto) [m]. */
const standHip = (touchdownKnee: number) => legLength(touchdownKnee) + ANKLE_HEIGHT;

/** Inclinazione laterale delle spalle (lombare_lat) per il piano `n` [rad]. */
export function shoulderTilt(n: V3, yaw: number, def: BagherDefinition): number {
  const lateral = Math.atan2(-Math.sin(yaw) * n[0] + Math.cos(yaw) * n[1], n[2]);
  return clamp(-def.params.posture.shoulderTilt * lateral, -0.28, 0.28);
}

/**
 * Centro del pallone all'impatto rispetto al bacino nel piano del suolo (riferimento del corpo) e quota nel
 * mondo, con la postura prevista dallo storyboard (piegata all'impatto, busto in avanti, spalle inclinate).
 */
export function contactGeometry(
  n: V3,
  yaw: number,
  def: BagherDefinition,
  ballRadius: number,
  touchdownKnee: number,
): { offset: PlanarVector; height: number } {
  const { platform: p, posture, legs } = def.params;
  const nb: V3 = [n[0] * Math.cos(yaw) + n[1] * Math.sin(yaw), -n[0] * Math.sin(yaw) + n[1] * Math.cos(yaw), n[2]];
  const { d } = platformFrame(nb, 0);
  const tilt = shoulderTilt(n, yaw, def);
  // Tronco: Ry(inclinazione)·Rx(inclinazione laterale).
  const up: V3 = [
    Math.sin(posture.trunkLean) * Math.cos(tilt),
    -Math.sin(tilt),
    Math.cos(posture.trunkLean) * Math.cos(tilt),
  ];
  const side: V3 = [Math.sin(posture.trunkLean) * Math.sin(tilt), Math.cos(tilt), Math.cos(posture.trunkLean) * Math.sin(tilt)];
  const pelvis = 0.95 + standHip(touchdownKnee) - HIP_HEIGHT0 - legs.contactDepth;
  const above = p.shoulderAbove + SHOULDER_HALF_WIDTH * Math.abs(dot(side, nb));
  const r = platformReach(def);
  const lift = p.faceOffset + ballRadius - above;
  const at = (k: 0 | 1 | 2) => SHOULDER_ABOVE_TORSO * up[k] + r * d[k] + lift * nb[k];
  return { offset: { x: at(0), y: at(1) }, height: pelvis + TORSO_ABOVE_PELVIS + at(2) };
}

/** Piano di ricezione in bagher: dove, quando e con quale piano colpire il pallone. */
export interface BagherPlan {
  /** Istante simulato dell'impatto previsto [s]. */
  time: number;
  /** Centro del pallone all'impatto: quota [m] e scostamento dal bacino nel riferimento del corpo [m]. */
  height: number;
  offset: PlanarVector;
  /** Velocità del pallone all'impatto e uscita richiesta [m/s]. */
  incoming: Vec3;
  outgoing: Vec3;
  rebound: Rebound;
  /** Quota target del rilancio [m]. */
  target: number;
}

/** Contributi di gambe e spalle alla velocità del piano. */
export interface StrikeSpeeds {
  /** Velocità verticale del bacino all'impatto [m/s]. */
  lift: number;
  /** Velocità di rotazione delle braccia attorno alle spalle all'impatto [rad/s]. */
  swing: number;
}

export function strikeSpeeds(rebound: Rebound, def: BagherDefinition): StrikeSpeeds {
  const { legs } = def.params;
  const lift = clamp(legs.speedShare * rebound.speed, -legs.maxLiftSpeed, legs.maxLiftSpeed);
  return { lift, swing: (rebound.speed - lift * rebound.n[2]) / platformReach(def) };
}

/** Spazio percorso dal profilo a velocità finale unitaria: accelerazione costante, mantenimento, frenata. */
export function strokeAt(t: number, accel: number, hold: number, brake: number): number {
  if (t <= -accel) return -accel / 2;
  if (t <= 0) return ((t + accel) * (t + accel)) / (2 * accel) - accel / 2;
  if (t <= hold) return t;
  const y = Math.min(1, (t - hold) / brake);
  return hold + brake * (y - (y * y) / 2);
}

export interface StrikePose {
  /** Elevazione del bacino rispetto all'appoggio a gamba quasi tesa [m]. */
  lift: number;
  /** Rotazione del piano rispetto alla posa d'impatto (> 0 mani più basse) [rad]. */
  pitch: number;
}

/**
 * Colpo in funzione del tempo rispetto all'impatto previsto (t < 0 prima): posa pronta, accelerazione
 * costante per `strikeDuration`, velocità mantenuta per `holdDuration`, frenata dell'accompagnamento.
 */
export function strikePose(t: number, v: StrikeSpeeds, def: BagherDefinition): StrikePose {
  const { timing: tm, legs, follow } = def.params;
  const brakeFor = (speed: number, room: number) =>
    Math.abs(speed) < 1e-6 ? tm.brakeDuration : clamp((2 * (room - Math.abs(speed) * tm.holdDuration)) / Math.abs(speed), 0.03, tm.brakeDuration);
  const swing = strokeAt(t, tm.strikeDuration, tm.holdDuration, brakeFor(v.swing, follow.maxSwing));
  const lift = strokeAt(t, tm.strikeDuration, tm.holdDuration, brakeFor(v.lift, legs.contactDepth - legs.endDepth));
  return { pitch: -v.swing * swing, lift: -legs.contactDepth + v.lift * lift };
}

/** Appoggio largo e sfalsato con i piedi a terra e il bacino a quota `lift` rispetto alla gamba quasi tesa. */
export function stanceLegs(lift: number, def: BagherDefinition, touchdownKnee: number): { left: LegTargets; right: LegTargets; rootZ: number } {
  const { footHalfWidth, footStagger } = def.params.legs;
  const hip = standHip(touchdownKnee) + lift;
  const down = -(hip - ANKLE_HEIGHT + STANCE_PRELOAD);
  const leg = (x: number): LegTargets => {
    const ik = legIK(x, footHalfWidth - HIP_HALF_WIDTH, down);
    const foot = flatFootAnkle(ik.hip, ik.abd, 0, ik.knee);
    return { hip: ik.hip, knee: ik.knee, abd: ik.abd, rot: 0, ankle: clamp(foot.flex, -0.55, 0.75), inv: clamp(foot.inv, -0.28, 0.28) };
  };
  // Piede destro avanti (come nel video), sinistro indietro.
  return { left: leg(-footStagger), right: leg(footStagger), rootZ: hip - HIP_HEIGHT0 };
}
