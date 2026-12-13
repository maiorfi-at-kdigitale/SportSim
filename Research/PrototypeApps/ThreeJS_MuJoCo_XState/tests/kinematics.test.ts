import { describe, expect, it } from 'vitest';
import { armFK, armFK4, armIK, armIKSwivel, wristForVerticalHand, UPPER_ARM, FOREARM } from '../src/controller/kinematics';
import { gaitAt, HIP_HEIGHT0, legVerticalExtent } from '../src/controller/gait';
import { DEFAULT_CONFIG, releaseSpeed } from '../src/model/config';

describe('cinematica del braccio', () => {
  it.each([
    [0, 0, 0.45, 1],
    [0.05, -0.02, 0.3, 1],
    [-0.05, 0.03, 0.5, -1],
    [0.1, 0, -0.4, -1],
  ] as const)('IK/FK coerenti per (%f, %f, %f) lato %i', (dx, dy, dz, side) => {
    const a = armIK(dx, dy, dz, side);
    expect(a.clamped).toBe(false);
    const [x, y, z] = armFK(a, side);
    expect(x).toBeCloseTo(dx, 9);
    expect(y).toBeCloseTo(dy, 9);
    expect(z).toBeCloseTo(dz, 9);
    expect(a.flex + a.elbow + a.wrist).toBeCloseTo(Math.PI, 12);
  });

  it.each([
    [0.15, 0, 0.45, 1],
    [0.1, 0.03, 0.35, -1],
    [0.2, -0.02, 0.5, 1],
  ] as const)('gomiti aperti (swivel): il polso resta sul bersaglio (%f, %f, %f) lato %i', (dx, dy, dz, side) => {
    const base = armIK(dx, dy, dz, side);
    const s0 = armIKSwivel(dx, dy, dz, side, 0);
    expect(s0.rot).toBe(0);
    expect(s0.abd).toBeCloseTo(base.abd, 12);
    const a = armIKSwivel(dx, dy, dz, side, 0.4);
    const [x, y, z] = armFK4(a, side);
    expect(x).toBeCloseTo(dx, 9);
    expect(y).toBeCloseTo(dy, 9);
    expect(z).toBeCloseTo(dz, 9);
    // Gomito più esterno rispetto alla soluzione planare (lato sinistro = +Y nel riferimento speculare).
    const elbowOut = (abd: number, flex: number) => Math.cos(flex) * Math.sin(abd) * UPPER_ARM;
    expect(elbowOut(a.abd, a.flex)).toBeGreaterThan(elbowOut(base.abd, base.flex) + 0.03);
    expect(Math.abs(a.rot)).toBeLessThan(1);
  });

  it('polso: mano verticale; senza rotazione coincide con π - (flessione + gomito)', () => {
    const w = wristForVerticalHand({ abd: 0, flex: 2.2, rot: 0, elbow: 1.1 });
    expect(w.flex).toBeCloseTo(Math.PI - 3.3, 12);
    expect(w.dev).toBeCloseTo(0, 12);
    const r = wristForVerticalHand(armIKSwivel(0.15, 0, 0.45, 1, 0.4));
    expect(r.flex).toBeGreaterThan(-1.6);
    expect(r.flex).toBeLessThan(1.2);
    expect(Math.abs(r.dev)).toBeLessThan(0.4);
  });

  it('bersaglio fuori portata viene avvicinato e segnalato', () => {
    const a = armIK(0, 0, 2, 1);
    expect(a.clamped).toBe(true);
    const [, , z] = armFK(a, 1);
    expect(z).toBeLessThanOrEqual(UPPER_ARM + FOREARM);
  });
});

describe('corsa e balistica', () => {
  it('corsa saltellata: appoggi alternati separati da fasi di volo, oscillazione limitata', () => {
    const T = 1 / DEFAULT_CONFIG.athlete.stepFrequency;
    let lo = Infinity;
    let hi = -Infinity;
    const seq: string[] = [];
    let flight = 0;
    let n = 0;
    for (let t = 0; t < 4 * T; t += T / 200) {
      const g = gaitAt(t, DEFAULT_CONFIG.athlete);
      lo = Math.min(lo, g.rootZ);
      hi = Math.max(hi, g.rootZ);
      const s = g.support ?? '--';
      if (seq[seq.length - 1] !== s) seq.push(s);
      if (!g.support) {
        flight++;
        // In volo nessuna gamba raggiunge il suolo (tolleranza: precarico di 4 mm agli istanti di atterraggio/stacco).
        const hipZ = g.rootZ + HIP_HEIGHT0;
        expect(legVerticalExtent(g.left)).toBeLessThan(hipZ + 5e-3);
        expect(legVerticalExtent(g.right)).toBeLessThan(hipZ + 5e-3);
      }
      n++;
    }
    expect(seq.slice(0, 8)).toEqual(['sx', '--', 'dx', '--', 'sx', '--', 'dx', '--']);
    expect(flight / n).toBeCloseTo(1 - DEFAULT_CONFIG.athlete.stanceFraction, 1);
    expect(hi - lo).toBeGreaterThan(0.04);
    expect(hi - lo).toBeLessThan(0.1);
    const g = gaitAt(0.1, DEFAULT_CONFIG.athlete);
    expect(g.left.hip).not.toBeCloseTo(g.right.hip, 2);
  });

  it('velocità di rilascio: circa 8,40 m/s da 1,80 m verso 5,40 m', () => {
    expect(releaseSpeed(9.81, 5.4, 1.8)).toBeCloseTo(8.404, 3);
    expect(releaseSpeed(9.81, 5.4, 6)).toBe(0);
  });
});
