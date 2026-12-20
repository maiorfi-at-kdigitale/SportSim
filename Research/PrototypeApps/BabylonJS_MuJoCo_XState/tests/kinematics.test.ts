import { describe, expect, it } from 'vitest';
import { armFK, armFK4, armIK, armIKSwivel, wristForVerticalHand, UPPER_ARM, FOREARM } from '../src/controller/kinematics';
import { HIP_HEIGHT0, legVerticalExtent } from '../src/controller/gait';
import { AthleteLocomotion } from '../src/controller/locomotionState';
import { BodyMotionController, bodyId } from '../src/locomotion/planarMotion';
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
  it('attesa: passi piccoli alternati con doppio appoggio, mai volo, bacino basso e quasi fermo', () => {
    const cfg = DEFAULT_CONFIG;
    const loco = new AthleteLocomotion(cfg, { x: 0, y: 0, yaw: 0 });
    const pose = { x: 0, y: 0, yaw: 0 };
    let lo = Infinity;
    let hi = -Infinity;
    const seq: string[] = [];
    let maxLift = 0;
    for (let tick = 0; tick < 4000; tick++) {
      const f = loco.advance(tick, cfg.dt, null, pose);
      lo = Math.min(lo, f.now.rootZ);
      hi = Math.max(hi, f.now.rootZ);
      const s = f.now.support ?? '--';
      if (seq[seq.length - 1] !== s) seq.push(s);
      expect(loco.mode).toBe('ready');
      // In appoggio la gamba arriva al suolo; la gamba libera si alza di pochi centimetri.
      const hipZ = f.now.rootZ + HIP_HEIGHT0;
      for (const [side, leg] of [['sx', f.now.left], ['dx', f.now.right]] as const) {
        const lift = hipZ - legVerticalExtent(leg);
        if (loco.footStates[side].phase === 'swing') maxLift = Math.max(maxLift, lift);
      }
    }
    expect(seq).not.toContain('--');
    expect(seq.slice(1, 9)).toEqual(['sx', 'both', 'dx', 'both', 'sx', 'both', 'dx', 'both'].slice(seq[1] === 'sx' ? 0 : 1, (seq[1] === 'sx' ? 0 : 1) + 8));
    // Postura leggermente seduta (bacino ~7 cm più basso), oscillazione verticale di pochi millimetri.
    expect(hi).toBeLessThan(-0.05);
    expect(hi - lo).toBeLessThan(0.015);
    expect(maxLift).toBeGreaterThan(0.025);
    expect(maxLift).toBeLessThan(0.06);
  });

  it('corsa: appoggi alternati separati da fasi di volo; le gambe in volo non toccano il suolo', () => {
    const cfg = DEFAULT_CONFIG;
    const motion = new BodyMotionController(bodyId('r'), { x: 0, y: 0, yaw: 0 });
    const loco = new AthleteLocomotion(cfg, { x: 0, y: 0, yaw: 0 });
    const policy = cfg.locomotion.policies.run;
    const seq: string[] = [];
    let flight = 0;
    let n = 0;
    for (let tick = 0; tick < 4000; tick++) {
      const pose = motion.output?.pose ?? { x: 0, y: 0, yaw: 0 };
      const f = loco.advance(tick, cfg.dt, motion.output, pose);
      if (tick > 1500) {
        expect(loco.mode).toBe('running');
        const s = f.now.support ?? '--';
        if (seq[seq.length - 1] !== s) seq.push(s);
        if (!f.now.support) {
          flight++;
          const hipZ = f.now.rootZ + HIP_HEIGHT0;
          expect(legVerticalExtent(f.now.left)).toBeLessThan(hipZ + 5e-3);
          expect(legVerticalExtent(f.now.right)).toBeLessThan(hipZ + 5e-3);
        }
        n++;
      }
      const plan = loco.plan({ kind: 'move', direction: 0, frame: 'local', speed: 2.5, heading: { mode: 'hold' } }, policy, motion.reference, Math.hypot(motion.velocity.vx, motion.velocity.vy));
      motion.update(tick, motion.reference, plan.intent, plan.limits, cfg.dt);
    }
    expect(seq.join(' ')).toMatch(/sx -- dx -- sx -- dx|dx -- sx -- dx -- sx/);
    expect(flight / n).toBeGreaterThan(0.15);
    expect(flight / n).toBeLessThan(0.5);
  });

  it('velocità di rilascio: circa 8,40 m/s da 1,80 m verso 5,40 m', () => {
    expect(releaseSpeed(9.81, 5.4, 1.8)).toBeCloseTo(8.404, 3);
    expect(releaseSpeed(9.81, 5.4, 6)).toBe(0);
  });
});
