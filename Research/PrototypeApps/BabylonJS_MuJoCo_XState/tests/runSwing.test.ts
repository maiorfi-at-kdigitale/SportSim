import { describe, expect, it } from 'vitest';
import { ANKLE_HEIGHT, HIP_HEIGHT0, legFK } from '../src/controller/gait';
import {
  gaitArms,
  legFromFoot,
  pelvisHeight,
  RUN_SWING,
  runSwingAngles,
  STANCE_PRELOAD,
  stepParams,
  type FootPose,
  type StepParams,
} from '../src/controller/stepping';
import { DEFAULT_CONFIG } from '../src/model/config';

/**
 * Gamba libera e braccia della corsa dal video di riferimento (KDP-75): forma del ciclo, continuità allo
 * stacco e all'atterraggio, margine dal suolo e miscela continua con le andature a piedi.
 */
const gc = DEFAULT_CONFIG.locomotion.gait;
const g = DEFAULT_CONFIG.gravity;
const ground = ANKLE_HEIGHT - STANCE_PRELOAD;
const pelvis = { x: 0, y: 0, yaw: 0 };
const run = (speed = 2.5): StepParams => stepParams(gc, { ready: 0, run: 1 }, { x: speed, y: 0 }, 0);
// Stacco 0,3 m dietro e atterraggio 0,2 m davanti al bacino (lato sinistro), come nella corsa a 2,5 m/s.
const from = { x: -0.3, y: 0.1 };
const to = { x: 0.2, y: 0.1 };
const swingFoot = (s: number): FootPose => ({ x: from.x + (to.x - from.x) * s, y: 0.1, yaw: 0, z: ground, push: 0, swing: s, from, to });
const solve = (foot: FootPose, p: StepParams, rootZ = pelvisHeight(gc, 0.5, p, g)) => legFromFoot(gc, 'sx', foot, pelvis, rootZ, p).leg;
const ankleZ = (foot: FootPose, p: StepParams) => {
  const rootZ = pelvisHeight(gc, 0.5, p, g);
  const l = solve(foot, p, rootZ);
  return HIP_HEIGHT0 + rootZ + legFK(l.hip, l.abd, l.rot, l.knee)[2];
};
const maxDiff = (a: Record<string, number>, b: Record<string, number>) => Math.max(...Object.keys(a).map((k) => Math.abs(a[k] - b[k])));

describe('gamba libera della corsa (video di riferimento)', () => {
  it('picco di flessione del ginocchio (richiamo del tallone) prima del picco d’anca (spinta del ginocchio)', () => {
    let kneeMax = { s: 0, v: -Infinity };
    let hipMax = { s: 0, v: -Infinity };
    for (let i = 0; i <= 1000; i++) {
      const s = i / 1000;
      const a = runSwingAngles(gc, s, 1);
      if (a.knee > kneeMax.v) kneeMax = { s, v: a.knee };
      if (a.hip > hipMax.v) hipMax = { s, v: a.hip };
    }
    expect(kneeMax.s).toBeGreaterThan(0.35);
    expect(kneeMax.s).toBeLessThan(0.55);
    expect(hipMax.s).toBeGreaterThan(kneeMax.s + 0.2);
    expect(kneeMax.v).toBeCloseTo(gc.run.swingKneePeak, 1);
    expect(hipMax.v).toBeCloseTo(gc.run.swingHipPeak, 1);
    // Stacco con l'anca estesa, atterraggio con la gamba quasi distesa davanti.
    expect(runSwingAngles(gc, 0, 1).hip).toBeLessThan(-0.2);
    expect(runSwingAngles(gc, 1, 1).knee).toBeLessThan(0.4);
    // Appena sopra la soglia l'ampiezza si riduce ma resta la stessa forma.
    expect(runSwingAngles(gc, 0.45, 0).knee).toBeLessThan(runSwingAngles(gc, 0.45, 1).knee);
    expect(runSwingAngles(gc, 0.45, 0).knee).toBeGreaterThan(1.2);
    expect(RUN_SWING[0][0]).toBe(0);
    expect(RUN_SWING[RUN_SWING.length - 1][0]).toBe(1);
  });

  it('continua allo stacco e all’atterraggio: coincide con la gamba d’appoggio sul punto di stacco e sul bersaglio', () => {
    const p = run();
    const stanceAt = (pt: { x: number; y: number }) => solve({ x: pt.x, y: pt.y, yaw: 0, z: ground, push: 0, swing: null }, p);
    expect(maxDiff(solve(swingFoot(0), p) as never, stanceAt(from) as never)).toBeLessThan(1e-9);
    expect(maxDiff(solve(swingFoot(1), p) as never, stanceAt(to) as never)).toBeLessThan(1e-9);
  });

  it('riferimenti articolari continui lungo l’oscillazione e piede sollevato dal suolo', () => {
    const p = run();
    let prev = solve(swingFoot(0), p);
    let maxStep = 0;
    let minLift = Infinity;
    for (let i = 1; i <= 1000; i++) {
      const s = i / 1000;
      const l = solve(swingFoot(s), p);
      maxStep = Math.max(maxStep, maxDiff(l as never, prev as never));
      prev = l;
      if (s > 0.1 && s < 0.85) minLift = Math.min(minLift, ankleZ(swingFoot(s), p) - ground);
    }
    // 1 ms di oscillazione (~0,45 s) per passo: nessun salto oltre 0,02 rad.
    expect(maxStep).toBeLessThan(0.02);
    expect(minLift).toBeGreaterThan(0.05);
  });

  it('miscela continua con la camminata: peso della corsa che tende a zero', () => {
    const p0 = stepParams(gc, { ready: 0, run: 0 }, { x: 1.1, y: 0 }, 0);
    const pe = stepParams(gc, { ready: 0, run: 1e-4 }, { x: 1.1, y: 0 }, 0);
    for (const s of [0.1, 0.4, 0.7, 0.95]) {
      const a = solve({ ...swingFoot(s), z: ground + 0.05 }, p0);
      const b = solve({ ...swingFoot(s), z: ground + 0.05 }, pe);
      expect(maxDiff(a as never, b as never)).toBeLessThan(5e-3);
    }
  });
});

describe('braccia della corsa (video di riferimento)', () => {
  it('gomito dietro il busto quando la coscia dello stesso lato spinge in avanti; mano al petto quando va avanti', () => {
    const p = run();
    let back = { phi: 0, flex: Infinity, elbow: 0 };
    let front = { phi: 0, flex: -Infinity, elbow: 0 };
    for (let i = 0; i < 2000; i++) {
      const phi = (2 * i) / 2000;
      const a = gaitArms(gc, 'sx', phi, p).q;
      if (a.flex < back.flex) back = { phi, flex: a.flex, elbow: a.elbow };
      if (a.flex > front.flex) front = { phi, flex: a.flex, elbow: a.elbow };
    }
    // Braccio sinistro tutto indietro a ψ ≈ 0,87 (massima flessione d'anca sinistra in oscillazione).
    expect(Math.abs(back.phi / 2 - 0.87)).toBeLessThan(0.03);
    expect(back.flex).toBeLessThan(-0.45);
    expect(front.flex).toBeGreaterThan(0.25);
    // Il gomito si chiude davanti e si apre dietro.
    expect(front.elbow - back.elbow).toBeGreaterThan(0.3);
  });

  it('braccio destro in opposizione al sinistro', () => {
    const p = run();
    for (const phi of [0, 0.4, 0.9, 1.3]) {
      const l = gaitArms(gc, 'sx', phi, p).q.flex - gc.arms.run.flex;
      const r = gaitArms(gc, 'dx', phi, p).q.flex - gc.arms.run.flex;
      expect(l + r).toBeCloseTo(0, 6);
    }
  });
});
