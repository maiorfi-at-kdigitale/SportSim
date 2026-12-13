import { describe, expect, it } from 'vitest';
import { armFK, armIK, UPPER_ARM, FOREARM } from '../src/controller/kinematics';
import { gaitAt, legVerticalExtent } from '../src/controller/gait';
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

  it('bersaglio fuori portata viene avvicinato e segnalato', () => {
    const a = armIK(0, 0, 2, 1);
    expect(a.clamped).toBe(true);
    const [, , z] = armFK(a, 1);
    expect(z).toBeLessThanOrEqual(UPPER_ARM + FOREARM);
  });
});

describe('corsa e balistica', () => {
  it('bacino: oscillazione verticale limitata e gambe alternate', () => {
    let lo = Infinity;
    let hi = -Infinity;
    for (let t = 0; t < 2; t += 0.005) {
      const g = gaitAt(t, DEFAULT_CONFIG.athlete);
      lo = Math.min(lo, g.rootZ);
      hi = Math.max(hi, g.rootZ);
      expect(legVerticalExtent(g.left) + legVerticalExtent(g.right)).toBeGreaterThan(1.2);
    }
    expect(hi - lo).toBeGreaterThan(0.005);
    expect(hi - lo).toBeLessThan(0.08);
    const g = gaitAt(0.1, DEFAULT_CONFIG.athlete);
    expect(g.left.hip).not.toBeCloseTo(g.right.hip, 2);
  });

  it('velocità di rilascio: circa 8,40 m/s da 1,80 m verso 5,40 m', () => {
    expect(releaseSpeed(9.81, 5.4, 1.8)).toBeCloseTo(8.404, 3);
    expect(releaseSpeed(9.81, 5.4, 6)).toBe(0);
  });
});
