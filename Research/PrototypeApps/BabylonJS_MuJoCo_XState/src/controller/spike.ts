import type { SpikeArm, SpikeDefinition } from '../fundamentals/spike';
import { wrapAngle, type PlanarPose, type PlanarVector } from '../locomotion/planarMotion';
import type { Vec3 } from '../physics/engine';
import { ANKLE_HEIGHT, HIP_HEIGHT0, legLength } from './gait';
import type { JumpShape } from './jump';
import { clamp, FOREARM, HAND_PALM, HAND_PALM_INWARD, UPPER_ARM, type V3 } from './kinematics';

/**
 * Geometria, impatto ed estrazioni della schiacciata. Funzioni pure, unità SI, mondo Z-up, riferimento
 * del corpo +x avanti, +y sinistra. Il braccio che colpisce è il destro.
 */

/** Quote della catena bacino–tronco–spalla in athlete.xml [m]. */
const PELVIS_Z = 0.95;
const TORSO_ABOVE_PELVIS = 0.05;
const SHOULDER_ABOVE_TORSO = 0.45;
const SHOULDER_HALF_WIDTH = 0.19;

export function spikeJumpShape(def: SpikeDefinition): JumpShape {
  const t = def.params.timing;
  const j = def.params.jump;
  return {
    params: {
      timing: { loadDuration: t.loadDuration, airTime: t.airTime, landDuration: t.landDuration, legBlend: 0.2 },
      jump: { loadDepth: j.loadDepth, descentFraction: j.descentFraction, toePush: j.toePush },
    },
  };
}

/** Tempo dall'avvio della piegata al contatto [s]. */
export function spikeContactDelay(def: SpikeDefinition): number {
  const t = def.params.timing;
  return t.loadDuration + t.airTime / 2 - def.params.jump.contactBeforeApex;
}

/** Elevazione del bacino all'istante del contatto [m]. */
export function spikeContactLift(def: SpikeDefinition, g: number): number {
  const c = def.params.jump.contactBeforeApex;
  return (g * def.params.timing.airTime ** 2) / 8 - 0.5 * g * c * c;
}

/** Anticipi [s] sull'impatto previsto con cui partono rincorsa, stacco, caricamento del braccio e colpo. */
export function spikeLeads(def: SpikeDefinition, swingDuration: number = def.params.timing.swingDurationSlow) {
  const t = def.params.timing;
  return { approach: t.approachLead, takeoff: spikeContactDelay(def), cock: t.airTime / 2, swing: swingDuration };
}

const rotX = (a: number, [x, y, z]: V3): V3 => [x, y * Math.cos(a) - z * Math.sin(a), y * Math.sin(a) + z * Math.cos(a)];
const rotNegY = (f: number, [x, y, z]: V3): V3 => [x * Math.cos(f) - z * Math.sin(f), y, x * Math.sin(f) + z * Math.cos(f)];
const rotZ = (r: number, [x, y, z]: V3): V3 => [x * Math.cos(r) - y * Math.sin(r), x * Math.sin(r) + y * Math.cos(r), z];

/** Centro della mano destra rispetto alla spalla destra, nel riferimento del tronco (athlete.xml). */
export function hittingHand(a: SpikeArm): V3 {
  // Catena del braccio sinistro speculare: il destro si ottiene invertendo y.
  const hand = rotNegY(a.wristFlex, [0, -HAND_PALM_INWARD, -HAND_PALM]);
  const fore = rotZ(a.rot, rotNegY(a.elbow, [hand[0], hand[1], hand[2] - FOREARM]));
  const p = rotZ(-a.add, rotX(a.abd, rotNegY(a.flex, [fore[0], fore[1], fore[2] - UPPER_ARM])));
  return [p[0], -p[1], p[2]];
}

/**
 * Centro della mano che colpisce, nella posa di contatto, rispetto al bacino (riferimento del corpo) e
 * sua quota nel mondo all'istante di contatto in volo.
 */
export function spikeHandAtContact(def: SpikeDefinition, touchdownKnee: number, g: number): { x: number; y: number; z: number } {
  const trunk = def.params.trunk.contact;
  const h = hittingHand(def.params.poses.contact.hit);
  const local: V3 = [h[0], h[1] - SHOULDER_HALF_WIDTH, h[2] + SHOULDER_ABOVE_TORSO];
  // Tronco: inclinazione all'indietro `trunk` = lombare_flex −trunk (asse +Y).
  const c = Math.cos(-trunk);
  const s = Math.sin(-trunk);
  const pelvis = PELVIS_Z + legLength(touchdownKnee) + ANKLE_HEIGHT - HIP_HEIGHT0 + spikeContactLift(def, g);
  return { x: local[0] * c + local[2] * s, y: local[1], z: pelvis + TORSO_ABOVE_PELVIS - local[0] * s + local[2] * c };
}

/** La mano tocca la palla leggermente dietro e sotto il centro: la spinta è in avanti. */
const BALL_AHEAD = 0.12;
const BALL_ABOVE = 0.07;

/** Centro del pallone all'impatto: scostamento dal bacino (riferimento del corpo) e quota. */
export function spikeContactPoint(def: SpikeDefinition, touchdownKnee: number, g: number): { offset: PlanarVector; height: number } {
  const hand = spikeHandAtContact(def, touchdownKnee, g);
  return { offset: { x: hand.x + BALL_AHEAD, y: hand.y }, height: hand.z + BALL_ABOVE };
}

/** Variante senza rincorsa: corpo già sotto la palla e palla quasi verticale. */
export function isStandingSpike(distance: number, horizontalSpeed: number, def: SpikeDefinition): boolean {
  return distance <= def.params.approach.standingDistance && horizontalSpeed <= def.params.approach.standingSpeed;
}

export type Rng = () => number;

/** Normale standard troncata a ±`k`σ (Box–Muller con rigetto). */
export function gaussian(rng: Rng, k = 3): number {
  for (let i = 0; i < 64; i++) {
    const u = Math.max(rng(), 1e-12);
    const z = Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * rng());
    if (Math.abs(z) <= k) return z;
  }
  return 0;
}

/** Velocità media del pallone per l'angolo verticale `elevation` (0 → 30 km/h, −60° → 130 km/h) [m/s]. */
export function spikeSpeed(elevation: number, def: SpikeDefinition): number {
  const s = def.params.shot;
  return s.speedFlat + (s.speedSteep - s.speedFlat) * clamp(elevation / s.elevationMin, 0, 1);
}

/** Angolo verticale che porta il pallone alla quota di ricezione alla distanza `d`, partendo da quota `z`. */
export function spikeElevation(z: number, d: number, g: number, def: SpikeDefinition): number {
  const s = def.params.shot;
  const heightAt = (el: number) => {
    const c = Math.cos(el);
    return z + d * Math.tan(el) - (g * d * d) / (2 * spikeSpeed(el, def) ** 2 * c * c);
  };
  if (heightAt(0) <= s.receiveHeight) return 0;
  if (heightAt(s.elevationMin) >= s.receiveHeight) return s.elevationMin;
  let lo = s.elevationMin;
  let hi = 0;
  for (let i = 0; i < 40; i++) {
    const mid = (lo + hi) / 2;
    if (heightAt(mid) > s.receiveHeight) hi = mid;
    else lo = mid;
  }
  return (lo + hi) / 2;
}

export interface SpikeShot {
  /** Angolo orizzontale rispetto allo sguardo (> 0 a destra) [rad]. */
  azimuth: number;
  /** Angolo verticale (0 parallelo al terreno, negativo verso il basso) [rad]. */
  elevation: number;
  /** Velocità del pallone alla partenza dalla mano [m/s]. */
  speed: number;
}

export interface SpikeTarget {
  id: number;
  x: number;
  y: number;
}

/** Angolo di `to` rispetto allo sguardo `yaw` visto da `from` (> 0 a destra) [rad]. */
export function relativeBearing(from: PlanarVector, yaw: number, to: PlanarVector): number {
  return wrapAngle(yaw - Math.atan2(to.y - from.y, to.x - from.x));
}

/**
 * Bersaglio fra gli uomini entro l'arco visivo (±60°), estratto a caso; null se non ce n'è nessuno.
 */
export function pickSpikeTarget(
  from: PlanarVector,
  yaw: number,
  candidates: readonly SpikeTarget[],
  def: SpikeDefinition,
  rng: Rng,
): SpikeTarget | null {
  const seen = candidates.filter((c) => Math.abs(relativeBearing(from, yaw, c)) <= def.params.shot.targetArc);
  return seen.length ? seen[Math.min(seen.length - 1, Math.floor(rng() * seen.length))] : null;
}

/**
 * Colpo voluto: direzione verso il bersaglio (o dritto avanti) più la casualità gaussiana. L'angolo
 * orizzontale resta entro ±45° dallo sguardo; verticale e velocità sono estratti attorno ai valori nominali.
 */
export function drawShot(
  from: Vec3,
  yaw: number,
  target: PlanarVector | null,
  g: number,
  def: SpikeDefinition,
  rng: Rng,
): SpikeShot {
  const s = def.params.shot;
  const aim = target ? relativeBearing(from, yaw, target) : 0;
  let azimuth = NaN;
  for (let i = 0; i < 64 && !(Math.abs(azimuth) <= s.azimuthMax); i++) azimuth = aim + s.azimuthSigma * gaussian(rng);
  if (!(Math.abs(azimuth) <= s.azimuthMax)) azimuth = clamp(aim, -s.azimuthMax, s.azimuthMax);
  const distance = target ? Math.hypot(target.x - from.x, target.y - from.y) : 5;
  const nominal = spikeElevation(from.z, distance, g, def);
  const elevation = clamp(nominal + s.elevationSigma * gaussian(rng), s.elevationMin, 0);
  const speed = Math.max(spikeSpeed(elevation, def) + s.speedSigma * gaussian(rng), s.speedFlat / 2);
  return { azimuth, elevation, speed };
}

/** Durata del colpo: più potente è il tiro, più veloce è il braccio. */
export function swingDuration(speed: number, def: SpikeDefinition): number {
  const s = def.params.shot;
  const t = def.params.timing;
  const u = clamp((speed - s.speedFlat) / (s.speedSteep - s.speedFlat), 0, 1);
  return t.swingDurationSlow + (t.swingDurationFast - t.swingDurationSlow) * u;
}

/** Piano del colpo scelto prima dell'impatto. */
export interface SpikeImpactPlan {
  /** Direzione nel mondo del piano di movimento del braccio [rad]. */
  planeYaw: number;
  elevation: number;
  speed: number;
}

/** Decentramento della palla rispetto al centro della mano, di lato al piano del braccio (> 0 a destra) [m]. */
export function offCentre(ball: PlanarVector, hand: PlanarVector, planeYaw: number): number {
  return (ball.x - hand.x) * Math.sin(planeYaw) - (ball.y - hand.y) * Math.cos(planeYaw);
}

/**
 * Legge d'impatto: la palla parte nella direzione del piano del braccio, deviata dalla parte verso cui è
 * decentrata rispetto alla mano; angolo verticale e velocità sono quelli dati dalla mano e dal braccio.
 */
export function spikeImpact(plan: SpikeImpactPlan, decentre: number, def: SpikeDefinition): Vec3 {
  const yaw = plan.planeYaw - def.params.shot.offCentreGain * clamp(decentre, -0.15, 0.15);
  const h = plan.speed * Math.cos(plan.elevation);
  return { x: h * Math.cos(yaw), y: h * Math.sin(yaw), z: plan.speed * Math.sin(plan.elevation) };
}

/** Piano della schiacciata in preparazione. */
export interface SpikePlan {
  /** Istante simulato dell'impatto previsto [s] e centro del pallone in quell'istante. */
  time: number;
  contact: Vec3;
  /** Orientamento del corpo al colpo (= sguardo, 0° del tiro) [rad]. */
  yaw: number;
  standing: boolean;
  shot: SpikeShot;
  /** Uscita voluta nel mondo [m/s]. */
  outgoing: Vec3;
  target: number | null;
}

/** Posizione del bacino che porta la mano sul pallone. */
export function spikeBodyTarget(contact: PlanarVector, yaw: number, offset: PlanarVector): PlanarPose {
  return {
    x: contact.x - (offset.x * Math.cos(yaw) - offset.y * Math.sin(yaw)),
    y: contact.y - (offset.x * Math.sin(yaw) + offset.y * Math.cos(yaw)),
    yaw,
  };
}
