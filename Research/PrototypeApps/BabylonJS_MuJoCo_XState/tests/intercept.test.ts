import { describe, expect, it } from 'vitest';
import { descendingRootTime, planIntercept, type InterceptInput } from '../src/controller/intercept';
import { DriftSampler } from '../src/controller/targets';
import { HIP_HALF_WIDTH, HIP_HEIGHT0, legFK, legIK } from '../src/controller/gait';
import { AthleteLocomotion } from '../src/controller/locomotionState';
import { BodyMotionController, bodyId, worldToLocal } from '../src/locomotion/planarMotion';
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

  it('in appoggio la caviglia resta ferma nel mondo mentre il bacino avanza (IK verificata con la FK)', () => {
    // Bacino che cammina a 1,0 m/s in diagonale con yaw 0,7: l'atleta segue il riferimento esattamente
    // (posa misurata = riferimento), quindi la FK delle gambe comandate dà la caviglia nel mondo.
    const cfg = DEFAULT_CONFIG;
    const yaw = 0.7;
    const motion = new BodyMotionController(bodyId('t'), { x: 0, y: 0, yaw });
    const loco = new AthleteLocomotion(cfg, { x: 0, y: 0, yaw });
    const policy = cfg.locomotion.policies.run;
    const dt = cfg.dt;
    const world = (side: 'sx' | 'dx', leg: { hip: number; abd: number; rot: number; knee: number }, pose: { x: number; y: number; yaw: number }) => {
      const sgn = side === 'sx' ? 1 : -1;
      const p = legFK(leg.hip, leg.abd, sgn * leg.rot, leg.knee);
      const lx = p[0];
      const ly = sgn * (p[1] + HIP_HALF_WIDTH);
      return { x: pose.x + Math.cos(pose.yaw) * lx - Math.sin(pose.yaw) * ly, y: pose.y + Math.sin(pose.yaw) * lx + Math.cos(pose.yaw) * ly, z: p[2] };
    };
    let anchored = 0;
    let maxDrift = 0;
    let prev: Record<string, { x: number; y: number } | null> = { sx: null, dx: null };
    for (let tick = 0; tick < 3000; tick++) {
      const pose = motion.output?.pose ?? { x: 0, y: 0, yaw };
      const frame = loco.advance(tick, dt, motion.output, pose);
      for (const side of ['sx', 'dx'] as const) {
        const leg = side === 'sx' ? frame.now.left : frame.now.right;
        const w = world(side, leg, pose);
        const st = loco.footStates[side];
        if (st.phase === 'stance' && frame.now.clamped[side] === 0) {
          // La caviglia della FK coincide con l'appoggio e non si muove nel mondo tra due tick.
          expect(Math.hypot(w.x - st.anchor.x, w.y - st.anchor.y)).toBeLessThan(1e-6);
          if (prev[side]) maxDrift = Math.max(maxDrift, Math.hypot(w.x - prev[side]!.x, w.y - prev[side]!.y));
          prev[side] = { x: w.x, y: w.y };
          // Quota: la caviglia è alla quota d'appoggio (suolo + altezza della caviglia − precarico).
          expect(HIP_HEIGHT0 + frame.now.rootZ + w.z).toBeCloseTo(0.076, 6);
          anchored++;
        } else prev[side] = null;
      }
      const plan = loco.plan({ kind: 'move', direction: -Math.PI / 4, frame: 'local', speed: 1.0, heading: { mode: 'hold' } }, policy, motion.reference, Math.hypot(motion.velocity.vx, motion.velocity.vy));
      motion.update(tick, motion.reference, plan.intent, plan.limits, dt);
    }
    expect(anchored).toBeGreaterThan(2000);
    expect(maxDrift).toBeLessThan(1e-6);
    // Il corpo si è spostato a 45° a destra del suo avanti (−π/4 nel riferimento locale), senza voltarsi.
    const end = motion.reference;
    const d = worldToLocal({ x: end.x, y: end.y }, yaw);
    expect(Math.atan2(d.y, d.x)).toBeCloseTo(-Math.PI / 4, 2);
    expect(end.yaw).toBeCloseTo(yaw, 9);
  });
});
