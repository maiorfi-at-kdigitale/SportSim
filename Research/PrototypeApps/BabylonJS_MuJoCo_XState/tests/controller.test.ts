import { describe, expect, it } from 'vitest';
import { armFK4, armIKSwivel, feasibleSwivel, SWIVEL_ABD_MIN, SWIVEL_ROT_LIMIT, toBodyFrame } from '../src/controller/kinematics';
import { mulberry32, TargetSampler } from '../src/controller/targets';
import { gaitAt } from '../src/controller/gait';
import { DEFAULT_CONFIG } from '../src/model/config';
import { ballisticTimeTo } from '../src/sim/simulation';

describe('quota target gaussiana per rilancio', () => {
  it('σ = 1/3 m, troncata a ±1 m (3σ), media sul nominale', () => {
    const j = DEFAULT_CONFIG.palleggio.params.target;
    expect(j.sigma * 3).toBeCloseTo(j.maxDeviation, 12);
    const s = new TargetSampler(5.4, j.sigma, j.maxDeviation, 7);
    const xs = Array.from({ length: 20000 }, () => s.next() - 5.4);
    const mean = xs.reduce((a, b) => a + b, 0) / xs.length;
    const sd = Math.sqrt(xs.reduce((a, b) => a + (b - mean) ** 2, 0) / xs.length);
    expect(Math.max(...xs.map(Math.abs))).toBeLessThanOrEqual(1);
    expect(Math.abs(mean)).toBeLessThan(0.01);
    // Troncamento a 3σ: deviazione standard ≈ 0,986·σ.
    expect(sd).toBeGreaterThan(0.315);
    expect(sd).toBeLessThan(0.335);
    // Circa il 68 % entro ±σ.
    const within = xs.filter((x) => Math.abs(x) <= 1 / 3).length / xs.length;
    expect(within).toBeGreaterThan(0.66);
    expect(within).toBeLessThan(0.7);
  });

  it('riproducibile: stessa sequenza dopo reset con lo stesso seme', () => {
    const s = new TargetSampler(5.4, 1 / 3, 1, 123);
    const a = [s.next(), s.next(), s.next()];
    s.reset();
    expect([s.next(), s.next(), s.next()]).toEqual(a);
    expect(mulberry32(1)()).not.toBe(mulberry32(2)());
    expect(new TargetSampler(5.4, 0, 1, 1).next()).toBe(5.4);
  });
});

describe('braccia con schiena inclinata', () => {
  it('toBodyFrame: Rᵀ·v per una rotazione attorno a Y', () => {
    const a = -0.18; // tronco inclinato all'indietro
    const R = [Math.cos(a), 0, Math.sin(a), 0, 1, 0, -Math.sin(a), 0, Math.cos(a)];
    const [x, y, z] = toBodyFrame(R, [0, 0, 1]);
    // Il verticale del mondo, visto dal tronco inclinato indietro, punta in avanti.
    expect(x).toBeCloseTo(-Math.sin(a), 12);
    expect(y).toBe(0);
    expect(z).toBeCloseTo(Math.cos(a), 12);
  });

  it('apertura dei gomiti ridotta solo quanto serve a restare nei limiti della spalla', () => {
    const sw = DEFAULT_CONFIG.palleggio.params.posture.elbowSwivel;
    // Bersaglio sopra la spalla (come senza inclinazione): apertura piena.
    expect(feasibleSwivel(0.05, 0, 0.5, 1, sw)).toBe(sw);
    // Bersaglio molto in avanti: l'apertura piena chiederebbe troppa rotazione dell'omero.
    const far = [0.35, 0, 0.3] as const;
    const full = armIKSwivel(...far, 1, sw);
    expect(Math.abs(full.rot) > SWIVEL_ROT_LIMIT || full.abd < SWIVEL_ABD_MIN).toBe(true);
    const s = feasibleSwivel(...far, 1, sw);
    expect(s).toBeGreaterThan(0);
    expect(s).toBeLessThan(sw);
    const a = armIKSwivel(...far, 1, s);
    expect(Math.abs(a.rot)).toBeLessThanOrEqual(SWIVEL_ROT_LIMIT);
    expect(a.abd).toBeGreaterThanOrEqual(SWIVEL_ABD_MIN);
    // Il polso resta sul bersaglio.
    const w = armFK4(a, 1);
    far.forEach((v, k) => expect(w[k]).toBeCloseTo(v, 6));
  });
});

describe('tempi', () => {
  it('tempo balistico fino alla quota di presa', () => {
    const g = 9.81;
    expect(ballisticTimeTo(2.08, 0, 2.08, g)).toBe(0);
    expect(ballisticTimeTo(5.4, 0, 2.08, g)).toBeCloseTo(Math.sqrt((2 * 3.32) / g), 12);
    // Lanciato verso l'alto: salita + discesa.
    const v = 8;
    expect(ballisticTimeTo(2.08, v, 2.08, g)).toBeCloseTo((2 * v) / g, 12);
    expect(ballisticTimeTo(1.5, -3, 2.08, g)).toBe(Infinity);
  });

  it('fase del passo: progresso d\'appoggio, volo e falcata coerenti', () => {
    const a = DEFAULT_CONFIG.athlete;
    const T = 1 / a.stepFrequency;
    const g0 = gaitAt(0, a);
    expect(g0.support).toBe('sx');
    expect(g0.stanceProgress).toBe(0);
    expect(g0.stridePhase).toBe(0);
    const mid = gaitAt(a.stanceFraction * T * 0.5, a);
    expect(mid.stanceProgress).toBeCloseTo(0.5, 9);
    const fl = gaitAt(T * (a.stanceFraction + (1 - a.stanceFraction) / 2), a);
    expect(fl.support).toBeNull();
    expect(fl.flightProgress).toBeCloseTo(0.5, 9);
    expect(gaitAt(T * 1.0001, a).support).toBe('dx');
    expect(gaitAt(T, a).stridePhase).toBeCloseTo(0.5, 9);
  });
});
