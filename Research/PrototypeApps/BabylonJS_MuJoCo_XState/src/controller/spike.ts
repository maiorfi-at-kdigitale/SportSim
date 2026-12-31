import type { SpikeArm, SpikeDefinition, SpikeKey, SpikeLegs, SpikeLegStage, SpikeLegStyle, SpikeParams } from '../fundamentals/spike';
import { deepFreeze } from '../fundamentals/contract';
import { wrapAngle, type PlanarPose, type PlanarVector } from '../locomotion/planarMotion';
import type { Vec3 } from '../physics/engine';
import { ANKLE_HEIGHT, HIP_HEIGHT0, legLength } from './gait';
import type { JumpShape } from './jump';
import { clamp, FOREARM, HAND_PALM, HAND_PALM_INWARD, UPPER_ARM, type V3 } from './kinematics';

/**
 * Geometria, impatto ed estrazioni della schiacciata. Funzioni pure, unità SI, mondo Z-up, riferimento
 * del corpo +x avanti, +y sinistra. Le pose descrivono il braccio destro; per un mancino si specchiano.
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

/** Tempo dall'avvio della piegata al contatto, che cade all'apice del salto [s]. */
export function spikeContactDelay(def: SpikeDefinition): number {
  const t = def.params.timing;
  return t.loadDuration + t.airTime / 2;
}

/** Elevazione del bacino all'istante del contatto [m]. */
export function spikeContactLift(def: SpikeDefinition, g: number): number {
  return (g * def.params.timing.airTime ** 2) / 8;
}

/** Anticipi [s] sull'impatto previsto con cui partono rincorsa, stacco, caricamento del braccio e colpo. */
export function spikeLeads(def: SpikeDefinition, swingDuration: number = def.params.timing.swingDurationSlow) {
  const t = def.params.timing;
  return { approach: t.approachLead, takeoff: spikeContactDelay(def), cock: t.airTime / 2, swing: swingDuration };
}

export type Handedness = 'right' | 'left';

/** Quota di destrorsi fra i giocatori creati. */
export const RIGHT_HANDED_SHARE = 0.75;
export const drawHandedness = (rng: () => number): Handedness => (rng() < RIGHT_HANDED_SHARE ? 'right' : 'left');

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
export function spikeHandAtContact(def: SpikeDefinition, touchdownKnee: number, g: number, side: Handedness = 'right'): { x: number; y: number; z: number } {
  const trunk = def.params.trunk.contact;
  const h = hittingHand(def.params.poses.contact.hit);
  // La catena è calcolata per il destro: per il mancino l'inclinazione laterale si specchia.
  const lateral = (side === 'right' ? 1 : -1) * def.params.style.trunkSide.contact;
  const local = rotX(lateral, [h[0], h[1] - SHOULDER_HALF_WIDTH, h[2] + SHOULDER_ABOVE_TORSO]);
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
export function spikeContactPoint(def: SpikeDefinition, touchdownKnee: number, g: number, side: Handedness = 'right'): { offset: PlanarVector; height: number } {
  const hand = spikeHandAtContact(def, touchdownKnee, g, side);
  const { aim } = def.params.style;
  return { offset: { x: hand.x + BALL_AHEAD + aim.x, y: (side === 'right' ? hand.y : -hand.y) + aim.y }, height: hand.z + BALL_ABOVE };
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

const DEG = Math.PI / 180;

/** Deviazioni standard fra un'esecuzione e l'altra (radianti, secondi, metri o frazioni). */
export const SPIKE_SPREAD = {
  arm: { abd: 0.09, flex: 0.11, rot: 0.11, elbow: 0.11, wristFlex: 0.12, add: 0.06 },
  /** Frustata e impatto del braccio che colpisce variano molto meno, o la mano arriva tardi sul pallone. */
  strikeArm: 0.3,
  trunk: 0.06,
  trunkSide: 0.06,
  neck: 0.06,
  hip: 0.11,
  knee: 0.16,
  hipAbd: 0.06,
  airTime: 0.022,
  loadDuration: 0.025,
  loadDepth: 0.1,
  stagger: 0.07,
  swingDuration: 0.08,
  shift: 0.015,
  runUp: 0.15,
  leapSpeed: 0.15,
  approachAngle: 11 * DEG,
  bodyYaw: 4 * DEG,
  aim: 0.02,
} as const;

/**
 * Esecuzione irripetibile dello stesso gesto: coordinare tempo, rincorsa, salto e mira non riesce mai due
 * volte allo stesso modo. Ogni grandezza è gaussiana attorno al riferimento, troncata a 2σ. Il punto di
 * contatto si calcola poi sulla variante, così la mano arriva comunque sul pallone.
 */
export function varySpike(def: SpikeDefinition, rng: Rng): SpikeDefinition {
  const s = SPIKE_SPREAD;
  const n = (sigma: number) => sigma * gaussian(rng, 2);
  const scale = (value: number, sigma: number) => value * (1 + n(sigma));
  const p = structuredClone(def.params) as SpikeParams;
  const keys = Object.keys(p.poses) as SpikeKey[];
  for (const key of keys) {
    for (const role of ['hit', 'guide'] as const) {
      const arm = p.poses[key][role];
      const k = role === 'hit' && (key === 'cock' || key === 'whip' || key === 'contact') ? s.strikeArm : 1;
      for (const j of ARM_JOINTS) arm[j] += n(k * s.arm[j]);
      // Entro le corse articolari di athlete.xml, con un margine per l'inseguimento.
      arm.flex = clamp(arm.flex, -1.18, 3.05);
      arm.rot = clamp(arm.rot, -1.75, 1.75);
      arm.abd = Math.min(1.58, arm.abd);
      arm.elbow = Math.max(0, arm.elbow);
    }
    p.trunk[key] += n(s.trunk);
    p.style.trunkSide[key] += n(s.trunkSide);
    p.style.neck[key] += n(s.neck);
  }
  for (const stage of Object.keys(p.style.legs) as SpikeLegStage[]) {
    for (const leg of Object.values(p.style.legs[stage])) {
      leg.hip += n(s.hip);
      leg.abd += n(s.hipAbd);
      // Alla ricaduta le ginocchia restano quelle dell'atterraggio: variano solo gli appoggi dei piedi.
      if (stage !== 'landing') leg.knee += n(s.knee);
    }
  }
  for (const k of Object.keys(p.style.shift) as (keyof SpikeParams['style']['shift'])[]) p.style.shift[k] += n(s.shift);
  p.style.approachAngle += n(s.approachAngle);
  p.style.bodyYaw += n(s.bodyYaw);
  p.style.aim.x += n(s.aim);
  p.style.aim.y += n(s.aim);
  p.timing.airTime += n(s.airTime);
  p.timing.loadDuration += n(s.loadDuration);
  const tempo = 1 + n(s.swingDuration);
  p.timing.swingDurationFast *= tempo;
  p.timing.swingDurationSlow *= tempo;
  p.jump.loadDepth = scale(p.jump.loadDepth, s.loadDepth);
  p.jump.stagger += n(s.stagger);
  p.approach.runUp = scale(p.approach.runUp, s.runUp);
  p.approach.leapSpeed = scale(p.approach.leapSpeed, s.leapSpeed);
  return deepFreeze({ ...def, params: p }) as SpikeDefinition;
}

/**
 * Velocità media del pallone per l'angolo verticale `elevation` [m/s]: 30 km/h (0°) → 130 km/h (−60°) dal
 * solo braccio, aumentate di `trunkPower` dalla chiusura del busto.
 */
export function spikeSpeed(elevation: number, def: SpikeDefinition): number {
  const s = def.params.shot;
  return (1 + s.trunkPower) * (s.speedFlat + (s.speedSteep - s.speedFlat) * clamp(elevation / s.elevationMin, 0, 1));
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
 * I due uomini «di fronte» allo schiacciatore: i più vicini alla direzione dello sguardo entro l'arco visivo
 * (±60°); a parità di angolo decide il caso.
 */
export function frontReceivers(
  from: PlanarVector,
  yaw: number,
  candidates: readonly SpikeTarget[],
  def: SpikeDefinition,
  rng: Rng,
): SpikeTarget[] {
  return candidates
    .map((c) => ({ c, off: Math.round(Math.abs(relativeBearing(from, yaw, c)) * 100), tie: rng() }))
    .filter((x) => x.off <= Math.round(def.params.shot.targetArc * 100))
    .sort((a, b) => a.off - b.off || a.tie - b.tie)
    .slice(0, 2)
    .map((x) => x.c);
}

/**
 * Colpo voluto. L'angolo orizzontale è gaussiano attorno allo sguardo (media 0°, σ 30°, troncato a 3σ); il
 * ricevitore atteso è quello, fra `receivers`, più vicino a quella direzione, e l'angolo verticale mira alla
 * sua distanza. Verticale e velocità sono estratti attorno ai valori nominali.
 */
export function drawShot(
  from: Vec3,
  yaw: number,
  receivers: readonly SpikeTarget[],
  g: number,
  def: SpikeDefinition,
  rng: Rng,
): { shot: SpikeShot; target: SpikeTarget | null } {
  const s = def.params.shot;
  const azimuth = clamp(s.azimuthSigma * gaussian(rng), -s.azimuthMax, s.azimuthMax);
  const off = (t: SpikeTarget) => Math.abs(relativeBearing(from, yaw, t) - azimuth);
  const target = receivers.reduce<SpikeTarget | null>((best, t) => (!best || off(t) < off(best) ? t : best), null);
  const distance = target ? Math.hypot(target.x - from.x, target.y - from.y) : 5;
  const nominal = spikeElevation(from.z, distance, g, def);
  const elevation = clamp(nominal + s.elevationSigma * gaussian(rng), s.elevationMin, 0);
  const speed = Math.max(spikeSpeed(elevation, def) + s.speedSigma * gaussian(rng), s.speedFlat / 2);
  return { shot: { azimuth, elevation, speed }, target };
}

/** Distanza orizzontale a cui il colpo scende alla quota di ricezione [m]. */
export function spikeReach(z: number, shot: SpikeShot, g: number, def: SpikeDefinition): number {
  const vz = shot.speed * Math.sin(shot.elevation);
  const drop = Math.max(0, z - def.params.shot.receiveHeight);
  return shot.speed * Math.cos(shot.elevation) * ((vz + Math.sqrt(vz * vz + 2 * g * drop)) / g);
}

/**
 * Posti dei due difensori: il primo (`expected`) sulla direzione del colpo, dove il pallone scende al piano
 * del bagher; il secondo copre l'altro lato. Ci si avvicina soltanto: mai oltre la distanza di partenza
 * (salvo il minimo di sicurezza). Entrambi guardano il punto d'impatto.
 */
export function defenceSpots(
  contact: Vec3,
  yaw: number,
  shot: SpikeShot,
  homes: readonly PlanarVector[],
  g: number,
  def: SpikeDefinition,
): PlanarPose[] {
  const d = def.params.defence;
  const reach = spikeReach(contact.z, shot, g, def);
  const other = shot.azimuth >= 0 ? -1 : 1;
  return homes.map((home, i) => {
    const bearing = shot.azimuth + (i === 0 ? 0 : other * d.coverAngle);
    const far = Math.max(d.minDistance, Math.hypot(home.x - contact.x, home.y - contact.y) - d.platformReach);
    const r = clamp(reach, d.minDistance, far) + d.platformReach;
    const a = yaw - bearing;
    return { x: contact.x + r * Math.cos(a), y: contact.y + r * Math.sin(a), yaw: wrapAngle(a + Math.PI) };
  });
}

/** Durata del colpo: più potente è il tiro, più veloce è il braccio. */
export function swingDuration(speed: number, def: SpikeDefinition): number {
  const s = def.params.shot;
  const t = def.params.timing;
  const u = clamp((speed - spikeSpeed(0, def)) / (spikeSpeed(s.elevationMin, def) - spikeSpeed(0, def)), 0, 1);
  return t.swingDurationSlow + (t.swingDurationFast - t.swingDurationSlow) * u;
}

const ARM_JOINTS = ['abd', 'flex', 'rot', 'elbow', 'wristFlex', 'add'] as const;

/** Velocità della mano richiesta per far partire il pallone a `ballSpeed` [m/s]. */
export function spikeHandSpeed(ballSpeed: number, def: SpikeDefinition): number {
  const s = def.params.swing;
  return clamp(ballSpeed / s.ballToHand, s.handSpeedMin, s.handSpeedMax);
}

/** Velocità angolari del braccio che colpisce all'impatto, tali da dare alla mano la velocità richiesta. */
export function spikeContactRates(handSpeed: number, def: SpikeDefinition): Partial<SpikeArm> {
  const pose = def.params.poses.contact.hit;
  const d = def.params.swing.direction;
  const h = 1e-4;
  const a = hittingHand(pose);
  const b = hittingHand({ ...pose, flex: pose.flex + d.flex * h, elbow: pose.elbow + d.elbow * h, wristFlex: pose.wristFlex + d.wristFlex * h });
  const nominal = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) / h;
  const k = clamp((handSpeed - def.params.swing.carriedSpeed) / nominal, 0.05, 1.7);
  return { flex: d.flex * k, elbow: d.elbow * k, wristFlex: d.wristFlex * k };
}

interface Knot {
  t: number;
  v: number;
  /** Tangente imposta; assente = dai nodi vicini, senza sorpassi. */
  m?: number;
}

/** Spline cubica di Hermite monotona a tratti: velocità continua e nessun sorpasso delle pose chiave. */
function hermite(knots: readonly Knot[], t: number): number {
  const n = knots.length;
  if (t <= knots[0].t) return knots[0].v;
  if (t >= knots[n - 1].t) return knots[n - 1].v;
  let i = 0;
  while (t > knots[i + 1].t) i++;
  const tangent = (k: number) => {
    const p = knots[k];
    if (p.m !== undefined) return p.m;
    if (k === 0 || k === n - 1) return 0;
    const before = (p.v - knots[k - 1].v) / (p.t - knots[k - 1].t);
    const after = (knots[k + 1].v - p.v) / (knots[k + 1].t - p.t);
    return before * after <= 0 ? 0 : (2 * before * after) / (before + after);
  };
  const a = knots[i];
  const b = knots[i + 1];
  const h = b.t - a.t;
  const u = (t - a.t) / h;
  const u2 = u * u;
  const u3 = u2 * u;
  return (2 * u3 - 3 * u2 + 1) * a.v + (u3 - 2 * u2 + u) * h * tangent(i) + (-2 * u3 + 3 * u2) * b.v + (u3 - u2) * h * tangent(i + 1);
}

/** Istanti delle pose chiave rispetto all'impatto [s]. */
export function spikeKeyTimes(def: SpikeDefinition, swing: number): Record<SpikeKey, number> {
  const t = def.params.timing;
  const plant = -spikeContactDelay(def);
  const leave = plant + t.loadDuration;
  return {
    ready: plant - t.backswingDuration,
    backswing: plant,
    drive: plant + t.loadDuration * def.params.jump.descentFraction,
    reach: leave,
    cock: Math.max(leave + 0.08, -swing - 0.05 + def.params.style.shift.cock),
    whip: -0.5 * swing + def.params.style.shift.whip,
    contact: 0,
    through: 0.11 + def.params.style.shift.through,
    finish: 0.34 + def.params.style.shift.finish,
  };
}

export interface SpikeFrame {
  hit: SpikeArm;
  guide: SpikeArm;
  trunk: number;
  /** Inclinazione all'indietro della testa voluta e peso con cui prevale sullo sguardo. */
  head: { back: number; weight: number };
  legs: SpikeLegs;
  /** Sfalsamento dei piedi ancora presente in volo (1 allo stacco, 0 al contatto). */
  stagger: number;
  /** Variabilità dell'esecuzione: busto di lato, collo e singole gambe. */
  trunkSide: number;
  neck: number;
  sides: { sx: SpikeLegStyle; dx: SpikeLegStyle };
}

/** Corpo al tempo `tau` dall'impatto: braccia, tronco e scostamento delle gambe in volo. */
export function spikeFrame(def: SpikeDefinition, tau: number, swing: number, ballSpeed: number): SpikeFrame {
  const { poses, trunk, legs } = def.params;
  const times = spikeKeyTimes(def, swing);
  const keys = Object.keys(times) as SpikeKey[];
  const rates = spikeContactRates(spikeHandSpeed(ballSpeed, def), def);
  const arm = (side: 'hit' | 'guide'): SpikeArm => {
    const out = {} as SpikeArm;
    for (const j of ARM_JOINTS) {
      const knots = keys.map((k): Knot => ({
        t: k === 'cock' && side === 'hit' ? Math.min(times.cock, times.reach + def.params.windDelay) : times[k],
        v: poses[k][side][j],
        ...(k === 'contact' && side === 'hit' ? { m: rates[j] } : {}),
      }));
      out[j] = hermite(knots, tau);
    }
    out.elbow = Math.max(0, out.elbow);
    return out;
  };
  const leave = times.reach;
  const landing = leave + def.params.timing.airTime;
  const leg = (j: keyof SpikeLegs) =>
    hermite(
      [
        { t: leave, v: 0 },
        { t: times.cock, v: legs.cock[j] },
        { t: 0, v: legs.contact[j] },
        { t: 0.16, v: legs.through[j] },
        { t: landing - 0.04, v: 0 },
      ],
      tau,
    );
  const { style } = def.params;
  const overKeys = (v: Readonly<Record<SpikeKey, number>>) => hermite(keys.map((k) => ({ t: times[k], v: v[k] })), tau);
  const side = (name: 'sx' | 'dx'): SpikeLegStyle => {
    const out = {} as SpikeLegStyle;
    for (const j of ['hip', 'knee', 'abd'] as const) {
      out[j] = hermite(
        [
          { t: leave, v: 0 },
          { t: times.cock, v: style.legs.cock[name][j] },
          { t: 0, v: style.legs.contact[name][j] },
          { t: 0.16, v: style.legs.through[name][j] },
          { t: landing - 0.04, v: style.legs.landing[name][j] },
          { t: landing + 0.04, v: style.legs.landing[name][j] },
          { t: landing + 0.22, v: 0 },
        ],
        tau,
      );
    }
    return out;
  };
  return {
    trunkSide: overKeys(style.trunkSide),
    neck: overKeys(style.neck),
    sides: { sx: side('sx'), dx: side('dx') },
    hit: arm('hit'),
    guide: arm('guide'),
    trunk: hermite(keys.map((k) => ({ t: times[k], v: trunk[k] })), tau),
    legs: { hip: leg('hip'), knee: leg('knee') },
    stagger: hermite([{ t: leave, v: 1 }, { t: 0, v: 0 }], tau),
    head: {
      back: hermite([{ t: times.cock, v: def.params.head.cock }, { t: 0, v: def.params.head.contact }, { t: times.through, v: def.params.head.through }], tau),
      weight: hermite([{ t: leave - 0.1, v: 0 }, { t: leave + 0.1, v: 1 }, { t: times.through, v: 1 }, { t: times.finish + 0.1, v: 0 }], tau),
    },
  };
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
  /** Punto del bacino allo stacco (con la rincorsa è arretrato rispetto a quello d'impatto). */
  takeoff: PlanarVector;
  shot: SpikeShot;
  /** Variante del gesto di questa esecuzione. */
  def: SpikeDefinition;
  /** Uscita voluta nel mondo [m/s]. */
  outgoing: Vec3;
  target: number | null;
  /** Scostamento pallone–bacino, se diverso da quello nominale del gesto. */
  offset?: PlanarVector;
}

/** Posizione del bacino che porta la mano sul pallone. */
export function spikeBodyTarget(contact: PlanarVector, yaw: number, offset: PlanarVector): PlanarPose {
  return {
    x: contact.x - (offset.x * Math.cos(yaw) - offset.y * Math.sin(yaw)),
    y: contact.y - (offset.x * Math.sin(yaw) + offset.y * Math.cos(yaw)),
    yaw,
  };
}
