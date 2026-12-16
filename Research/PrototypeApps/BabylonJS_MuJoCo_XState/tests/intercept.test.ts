import { describe, expect, it } from 'vitest';
import { descendingRootTime, planIntercept, type InterceptInput } from '../src/controller/intercept';
import { DriftSampler } from '../src/controller/targets';
import { gaitAt, legIK, MAX_FOOT_LATERAL, SHIN, THIGH } from '../src/controller/gait';
import { DEFAULT_CONFIG } from '../src/model/config';

const LIM = DEFAULT_CONFIG.locomotion.policies.run.limits;
const base = (o: Partial<InterceptInput> = {}): InterceptInput => ({
  ballPosition: { x: 0.5, y: 0.2, z: 4 },
  ballVelocity: { x: 0.2, y: -0.1, z: 0 },
  catchHeight: 2.08,
  gravity: 9.81,
  pose: { x: 0, y: 0, yaw: 0 },
  idealOffset: { x: 0.03, y: 0 },
  limits: LIM,
  arriveRadius: 0.01,
  ...o,
});

describe('controllore di intercettazione', () => {
  it('radice futura discendente alla quota di ricezione', () => {
    // Da 4 m, fermo: t = √(2·1,92/9,81).
    expect(descendingRootTime(4, 0, 2.08, 9.81)).toBeCloseTo(Math.sqrt((2 * 1.92) / 9.81), 12);
    // In salita: la radice valida è quella della discesa, non quella passata.
    const t = descendingRootTime(2.5, 6, 2.08, 9.81);
    expect(2.5 + 6 * t - 0.5 * 9.81 * t * t).toBeCloseTo(2.08, 9);
    expect(6 - 9.81 * t).toBeLessThan(0);
    // Sotto la quota e in discesa, o dati non finiti: nessuna previsione.
    expect(descendingRootTime(1.5, -2, 2.08, 9.81)).toBe(Infinity);
    expect(descendingRootTime(Number.NaN, 0, 2.08, 9.81)).toBe(Infinity);
  });

  it('bersaglio = punto previsto meno offset ideale trasformato con lo yaw corrente', () => {
    const yaw = 1.0;
    const plan = planIntercept(base({ pose: { x: 0.1, y: -0.2, yaw }, idealOffset: { x: 0.3, y: 0.05 } }));
    const t = plan.timeToCatch;
    const cp = { x: 0.5 + 0.2 * t, y: 0.2 - 0.1 * t };
    expect(plan.catchPoint!.x).toBeCloseTo(cp.x, 12);
    expect(plan.catchPoint!.y).toBeCloseTo(cp.y, 12);
    const off = { x: Math.cos(yaw) * 0.3 - Math.sin(yaw) * 0.05, y: Math.sin(yaw) * 0.3 + Math.cos(yaw) * 0.05 };
    expect(plan.bodyTarget!.x).toBeCloseTo(cp.x - off.x, 12);
    expect(plan.bodyTarget!.y).toBeCloseTo(cp.y - off.y, 12);
    expect(plan.status).toBe('tracking');
    // Intenzione: raggiungi il bersaglio senza voltarti (orientamento mantenuto).
    expect(plan.intent).toMatchObject({ kind: 'goTo', heading: { mode: 'hold' } });
  });

  it('tempo insufficiente: irraggiungibile ma inseguito al meglio; nessuna previsione: arresto', () => {
    const far = planIntercept(base({ ballPosition: { x: 0, y: 0, z: 2.3 }, ballVelocity: { x: 6, y: 0, z: -1 } }));
    expect(far.status).toBe('unreachable');
    expect(far.travelTime).toBeGreaterThan(far.timeToCatch);
    expect(far.intent.kind).toBe('goTo');
    const none = planIntercept(base({ ballPosition: { x: 0, y: 0, z: 1.5 }, ballVelocity: { x: 0, y: 0, z: -3 } }));
    expect(none.status).toBe('noPrediction');
    expect(none.intent.kind).toBe('stop');
    const nan = planIntercept(base({ ballVelocity: { x: Number.NaN, y: 0, z: 0 } }));
    expect(nan.status).toBe('noPrediction');
    expect(nan.intent.kind).toBe('stop');
  });
});

describe('deriva orizzontale per rilancio', () => {
  it('riproducibile con il seme, modulo troncato, statistica coerente con σ', () => {
    const d = new DriftSampler(0.12, 0.3, 42);
    const a = Array.from({ length: 4000 }, () => d.next());
    for (const v of a) expect(Math.hypot(v.x, v.y)).toBeLessThanOrEqual(0.3);
    const sx = Math.sqrt(a.reduce((s, v) => s + v.x * v.x, 0) / a.length);
    expect(sx).toBeGreaterThan(0.1);
    expect(sx).toBeLessThan(0.13);
    d.reset();
    expect(d.next()).toEqual(a[0]);
    expect(new DriftSampler(0, 0.3, 1).next()).toEqual({ x: 0, y: 0 });
  });
});

/** Cinematica diretta della caviglia sinistra rispetto all'anca (catena di athlete.xml). */
function legFK(hip: number, abd: number, rot: number, knee: number): [number, number, number] {
  const shank = [-SHIN * Math.sin(knee), 0, -SHIN * Math.cos(knee)];
  let v = [shank[0], shank[1], shank[2] - THIGH];
  v = [v[0] * Math.cos(rot) - v[1] * Math.sin(rot), v[0] * Math.sin(rot) + v[1] * Math.cos(rot), v[2]];
  v = [v[0], v[1] * Math.cos(abd) - v[2] * Math.sin(abd), v[1] * Math.sin(abd) + v[2] * Math.cos(abd)];
  return [v[0] * Math.cos(hip) - v[2] * Math.sin(hip), v[1], v[0] * Math.sin(hip) + v[2] * Math.cos(hip)];
}

describe('passo con il bacino in moto', () => {
  it('IK 3D della gamba: la cinematica diretta ritrova la caviglia richiesta', () => {
    for (const [x, y, z, rot] of [
      [0, 0, -0.78, 0],
      [0.25, 0, -0.75, 0],
      [-0.2, 0.06, -0.74, 0.3],
      [0.1, -0.05, -0.7, -0.4],
    ]) {
      const s = legIK(x, y, z, rot);
      const p = legFK(s.hip, s.abd, rot, s.knee);
      expect(p[0]).toBeCloseTo(x, 9);
      expect(p[1]).toBeCloseTo(y, 9);
      expect(p[2]).toBeCloseTo(z, 9);
    }
  });

  it('in appoggio il piede arretra alla velocità del bacino (nessuno strisciamento ideale)', () => {
    const a = DEFAULT_CONFIG.athlete;
    const T = 1 / a.stepFrequency;
    const tS = a.stanceFraction * T;
    const v = { vx: 1.2, vy: 0.3, wz: 0 };
    // Caviglia sinistra rispetto all'anca, in due istanti dell'appoggio sinistro.
    const foot = (t: number) => {
      const l = gaitAt(t, a, v).left;
      return legFK(l.hip, l.abd, l.rot, l.knee);
    };
    const t1 = 0.3 * tS;
    const t2 = 0.5 * tS;
    const dx = foot(t2)[0] - foot(t1)[0];
    const dy = foot(t2)[1] - foot(t1)[1];
    expect(dx / (t2 - t1)).toBeCloseTo(-1.2, 1);
    // Spostamento laterale limitato (piedi che non si incrociano): saturato a ±MAX_FOOT_LATERAL.
    expect(Math.abs(foot(0.01)[1])).toBeLessThanOrEqual(MAX_FOOT_LATERAL + 1e-6);
    expect(Math.abs(dy)).toBeLessThan(0.1);
    // Fermo: stessa corsa sul posto di prima (abduzione e rotazione nulle).
    const still = gaitAt(0.1, a);
    expect(still.left.abd).toBeCloseTo(0, 12);
    expect(still.left.rot).toBe(0);
  });
});
