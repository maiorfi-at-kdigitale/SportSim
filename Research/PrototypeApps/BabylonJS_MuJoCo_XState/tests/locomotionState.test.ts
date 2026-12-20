import { describe, expect, it } from 'vitest';
import { AthleteLocomotion, type LocomotionMode } from '../src/controller/locomotionState';
import { footPsi } from '../src/controller/stepping';
import { BodyMotionController, bodyId, worldToLocal, wrapAngle, type MotionIntent, type MotionPolicy, type PlanarPose } from '../src/locomotion/planarMotion';
import { DEFAULT_CONFIG } from '../src/model/config';

/**
 * Stato locomotorio deterministico (senza solver): l'atleta insegue esattamente il riferimento
 * dell'integratore generico (posa misurata = riferimento). Le misure nel solver sono in
 * `gaitSolver.test.ts`.
 */
const cfg = DEFAULT_CONFIG;
const THR = cfg.locomotion.gait.walkRunThreshold;
const RUN: MotionPolicy = cfg.locomotion.policies.run;
const dt = cfg.dt;

class Athlete {
  readonly motion: BodyMotionController;
  readonly loco: AthleteLocomotion;
  tick = 0;
  constructor(pose: PlanarPose = { x: 0, y: 0, yaw: 0 }) {
    this.motion = new BodyMotionController(bodyId('t'), pose);
    this.loco = new AthleteLocomotion(cfg, pose);
  }
  get pose(): PlanarPose {
    return this.motion.reference;
  }
  get speed(): number {
    const v = this.motion.velocity;
    return Math.hypot(v.vx, v.vy);
  }
  /** Un tick come nel simulatore: stato locomotorio dal moto realizzato, poi pianificazione e integrazione. */
  step(intent: MotionIntent, policy: MotionPolicy = RUN): void {
    this.loco.advance(this.tick, dt, this.motion.output, this.pose);
    const plan = this.loco.plan(intent, policy, this.motion.reference, this.speed);
    this.motion.update(this.tick, this.motion.reference, plan.intent, plan.limits, dt);
    this.tick++;
  }
  run(intent: MotionIntent, seconds: number, each?: (a: Athlete) => void, policy: MotionPolicy = RUN): void {
    for (let i = 0; i < Math.round(seconds / dt); i++) {
      this.step(intent, policy);
      each?.(this);
    }
  }
}

const move = (direction: number, speed: number, frame: 'local' | 'world' = 'local', heading: MotionIntent['heading'] = { mode: 'hold' }): MotionIntent => ({
  kind: 'move',
  direction,
  frame,
  speed,
  heading,
});
const STOP: MotionIntent = { kind: 'stop', heading: { mode: 'hold' } };

describe('attesa reattiva', () => {
  it('passi piccoli alternati sul posto: spostamento netto nullo, appoggi che tornano negli stessi punti', () => {
    const a = new Athlete({ x: 1, y: -2, yaw: 0.8 });
    const first = a.loco.footStates;
    let swings = 0;
    let prev = 'stance';
    let swayMax = 0;
    let swaySum = 0;
    let n = 0;
    a.run(STOP, 10, (b) => {
      const f = b.loco.frame!;
      expect(b.loco.mode).toBe('ready');
      expect(f.now.support).not.toBeNull();
      swayMax = Math.max(swayMax, Math.hypot(f.sway.x, f.sway.y));
      swaySum += f.sway.y;
      n++;
      const st = b.loco.footStates.sx.phase;
      if (st === 'swing' && prev === 'stance') swings++;
      prev = st;
    });
    // ~2,2 passi/s → ~11 oscillazioni del sinistro in 10 s; il corpo non si è mosso.
    expect(swings).toBeGreaterThan(9);
    expect(Math.hypot(a.pose.x - 1, a.pose.y + 2)).toBe(0);
    // Ogni piede riatterra nel punto nominale (entro 1 mm), nessuna deriva accumulata dei piedi.
    const last = a.loco.footStates;
    for (const side of ['sx', 'dx'] as const) {
      const nominal = side === 'sx' ? 1 : -1;
      const local = worldToLocal({ x: last[side].anchor.x - 1, y: last[side].anchor.y + 2 }, 0.8);
      expect(Math.abs(local.y - nominal * cfg.locomotion.gait.stanceHalfWidth)).toBeLessThan(1e-3);
      expect(Math.abs(local.x - cfg.locomotion.gait.footForward)).toBeLessThan(1e-3);
      void first;
    }
    // Trasferimento del peso: oscillazione laterale del bacino di ~1 cm a media (quasi) nulla.
    expect(swayMax).toBeGreaterThan(0.008);
    expect(swayMax).toBeLessThan(0.02);
    expect(Math.abs(swaySum / n)).toBeLessThan(1e-3);
  });

  it('postura: busto in avanti, braccia davanti e leggermente flesse', () => {
    const a = new Athlete();
    a.run(STOP, 1);
    const p = a.loco.frame!.posture;
    expect(p.trunkLean).toBeCloseTo(cfg.locomotion.gait.ready.trunkLean, 6);
    for (const arm of p.arms) {
      expect(arm.q.flex).toBeGreaterThan(0.2); // davanti al corpo
      expect(arm.q.elbow).toBeGreaterThan(0.5); // gomito flesso
      expect(arm.q.elbow).toBeLessThan(1.2);
    }
  });
});

describe('camminata ≤ 4 km/h e soglia della corsa', () => {
  it('soglia esatta: ≤ 4 km/h camminata (velocità limitata alla soglia), oltre corsa', () => {
    for (const [speed, run] of [
      [THR - 0.01, false],
      [THR - 1e-9, false],
      [THR, false],
      [THR + 1e-9, true],
      [THR + 0.01, true],
      [2.0, true],
    ] as const) {
      const a = new Athlete();
      const plan = a.loco.plan(move(0, speed), RUN, a.pose, 0);
      expect(plan.run).toBe(run);
      if (!run) expect(plan.limits.maxSpeed).toBeLessThanOrEqual(THR);
    }
    // A 4 km/h esatti l'atleta cammina a regime (nessun ciclo di corsa, mai volo).
    const a = new Athlete();
    a.run(move(0, THR), 4, (b) => {
      expect(['ready', 'walking']).toContain(b.loco.mode);
      expect(b.loco.frame!.now.support).not.toBeNull();
    });
    expect(a.speed).toBeCloseTo(THR, 9);
    expect(a.loco.gaitWeights.run).toBe(0);
  });

  it('otto direzioni con yaw non nullo: direzione continua nel riferimento locale, nessuna rotazione', () => {
    const yaw = 1.1;
    for (let k = 0; k < 8; k++) {
      const dir = -Math.PI + (k * Math.PI) / 4;
      const a = new Athlete({ x: 0, y: 0, yaw });
      a.run(move(dir, 1.0), 3, (b) => expect(b.loco.mode === 'turning' || b.loco.mode === 'running').toBe(false));
      const p = a.pose;
      // Il corpo non ruota (camminata: orientamento dell'intenzione = mantieni).
      expect(p.yaw).toBeCloseTo(yaw, 12);
      const local = worldToLocal({ x: p.x, y: p.y }, yaw);
      expect(wrapAngle(Math.atan2(local.y, local.x) - dir)).toBeCloseTo(0, 6);
      expect(Math.hypot(p.x, p.y)).toBeGreaterThan(2.5);
    }
    // 45° a destra visti dall'alto = −π/4 nel riferimento locale.
    const r = new Athlete({ x: 0, y: 0, yaw: 0 });
    r.run(move(-Math.PI / 4, 1.0), 1);
    expect(r.pose.x).toBeGreaterThan(0);
    expect(r.pose.y).toBeLessThan(0);
    expect(r.pose.y).toBeCloseTo(-r.pose.x, 9);
  });

  it('passo laterale e all\'indietro: piedi che non si incrociano, appoggi ancorati, cadenza adattata', () => {
    for (const dir of [Math.PI / 2, -Math.PI / 2, Math.PI]) {
      const a = new Athlete({ x: 0, y: 0, yaw: -0.4 });
      let minGap = Infinity;
      let cadence = 0;
      let clampStart = 0;
      let clampSteady = 0;
      a.run(move(dir, THR), 3, (b) => {
        const f = b.loco.footStates;
        const l = worldToLocal({ x: f.sx.anchor.x - b.pose.x, y: f.sx.anchor.y - b.pose.y }, b.pose.yaw);
        const r = worldToLocal({ x: f.dx.anchor.x - b.pose.x, y: f.dx.anchor.y - b.pose.y }, b.pose.yaw);
        if (b.tick > 1000 && f.sx.phase === 'stance' && f.dx.phase === 'stance') minGap = Math.min(minGap, l.y - r.y);
        cadence = b.loco.frame!.params.cadence;
        const c = b.loco.frame!.stanceClamp;
        if (b.tick > 1000) clampSteady = Math.max(clampSteady, c);
        else clampStart = Math.max(clampStart, c);
      });
      // A regime: piedi in doppio appoggio sempre separati (sinistro a sinistra del destro), appoggi entro
      // l'escursione raggiungibile (scarto < 2 cm). Avvio da fermo a 3 m/s²: scarto transitorio < 8 cm.
      expect(minGap).toBeGreaterThan(0.1);
      expect(clampSteady).toBeLessThan(0.02);
      expect(clampStart).toBeLessThan(0.08);
      expect(cadence).toBeGreaterThan(cfg.locomotion.gait.walk.minCadence);
      expect(cadence).toBeLessThanOrEqual(cfg.locomotion.gait.walk.maxCadence);
    }
  });

  it('direzione locale durante una rotazione: in camminata la traslazione segue lo yaw istante per istante', () => {
    const a = new Athlete({ x: 0, y: 0, yaw: 0 });
    const intent = move(Math.PI / 2, 0.8, 'local', { mode: 'rate', rate: 0.6 });
    a.run(intent, 1.5);
    for (let k = 0; k < 3; k++) {
      a.run(intent, 0.5);
      const v = a.motion.velocity;
      // Velocità a sinistra del corpo (entro il ritardo dell'accelerazione limitata).
      expect(Math.abs(wrapAngle(Math.atan2(v.vy, v.vx) - (a.pose.yaw + Math.PI / 2)))).toBeLessThan(0.15);
      expect(a.motion.velocity.wz).toBeCloseTo(0.6, 6);
    }
    expect(a.loco.mode).not.toBe('running');
  });
});

describe('corsa orientata', () => {
  it('prima il ri-orientamento verso la direzione di viaggio (traslazione frenata), poi la corsa', () => {
    const a = new Athlete({ x: 0, y: 0, yaw: 0 });
    const modes: LocomotionMode[] = [];
    let maxSpeedMisaligned = 0;
    a.run(move(Math.PI, 2.5, 'world'), 4, (b) => {
      const err = Math.abs(wrapAngle(Math.PI - b.pose.yaw));
      if (err > cfg.locomotion.gait.alignExit) maxSpeedMisaligned = Math.max(maxSpeedMisaligned, b.speed);
      if (modes[modes.length - 1] !== b.loco.mode) modes.push(b.loco.mode);
      // Mai di lato o all'indietro oltre la soglia: oltre 4 km/h il corpo guarda dove va.
      if (b.speed > THR + 1e-6) {
        const v = b.motion.velocity;
        expect(Math.abs(wrapAngle(Math.atan2(v.vy, v.vx) - b.pose.yaw))).toBeLessThan(cfg.locomotion.gait.alignExit);
      }
    });
    expect(modes.slice(0, 3)).toEqual(['ready', 'turning', 'running']);
    expect(maxSpeedMisaligned).toBeLessThanOrEqual(THR + 1e-9);
    expect(wrapAngle(a.pose.yaw - Math.PI)).toBeCloseTo(0, 3);
    expect(a.speed).toBeCloseTo(2.5, 6);
    expect(a.loco.gaitWeights.run).toBe(1);
  });

  it('comando locale e yaw che cambia: nessun inseguimento circolare della direzione', () => {
    const a = new Athlete({ x: 0, y: 0, yaw: 0.3 });
    const intent = move(Math.PI / 2, 2.0); // «a sinistra» a 2 m/s
    a.run(intent, 4);
    // Direzione agganciata al comando: si gira di 90° una sola volta e si corre in quella direzione.
    expect(wrapAngle(a.pose.yaw - (0.3 + Math.PI / 2))).toBeCloseTo(0, 3);
    const v = a.motion.velocity;
    expect(wrapAngle(Math.atan2(v.vy, v.vx) - (0.3 + Math.PI / 2))).toBeCloseTo(0, 3);
    expect(Math.abs(a.motion.velocity.wz)).toBeLessThan(1e-6);
    // Lo stesso comando ripetuto (anche dopo una fase in cui la postura impone l'arresto) non si riaggancia.
    const hold = cfg.locomotion.policies.hold;
    a.run(intent, 0.5, undefined, hold);
    a.run(intent, 2);
    expect(wrapAngle(a.pose.yaw - (0.3 + Math.PI / 2))).toBeCloseTo(0, 3);
  });

  it('frenata e arrivo: goTo lontano corso e fermato senza sorpasso, poi ritorno all\'orientamento iniziale', () => {
    const a = new Athlete({ x: 0, y: 0, yaw: 0.5 });
    const target = { x: -3, y: 2.5 };
    const intent: MotionIntent = { kind: 'goTo', target, arriveRadius: 0.01, heading: { mode: 'hold' } };
    const modes: LocomotionMode[] = [];
    let closest = Infinity;
    a.run(intent, 8, (b) => {
      if (modes[modes.length - 1] !== b.loco.mode) modes.push(b.loco.mode);
      const d = Math.hypot(b.pose.x - target.x, b.pose.y - target.y);
      closest = Math.min(closest, d);
    });
    expect(modes).toContain('turning');
    expect(modes).toContain('running');
    expect(modes).toContain('braking');
    expect(modes[modes.length - 1]).toBe('ready');
    expect(Math.hypot(a.pose.x - target.x, a.pose.y - target.y)).toBeLessThan(0.02);
    expect(a.speed).toBe(0);
    // Orientamento del fondamentale (mantieni = quello di prima della corsa) ripristinato camminando.
    expect(wrapAngle(a.pose.yaw - 0.5)).toBeCloseTo(0, 2);
  });

  it('piccoli riposizionamenti con goTo senza velocità: si cammina, niente giro e corsa per 40 cm', () => {
    const a = new Athlete({ x: 0, y: 0, yaw: 0 });
    a.run({ kind: 'goTo', target: { x: 0, y: -0.4 }, heading: { mode: 'hold' } }, 2, (b) => {
      expect(['ready', 'walking']).toContain(b.loco.mode);
    });
    expect(a.pose.yaw).toBe(0);
    expect(a.pose.y).toBeCloseTo(-0.4, 2);
  });
});

describe('continuità, reset, pausa e indipendenza', () => {
  it('fase integrata persistente: nessun salto quando la velocità (e la cadenza) cambia', () => {
    const a = new Athlete();
    let prev = a.loco.stepPhase;
    const steps = [STOP, move(0, 0.5), move(0, THR), move(2, 2.5), STOP];
    for (const intent of steps) {
      a.run(intent, 1.2, (b) => {
        const d = b.loco.stepPhase - prev;
        expect(d).toBeGreaterThan(0);
        expect(d).toBeLessThan(2.5 * cfg.locomotion.gait.walk.maxCadence * dt + 1e-9); // cadenza × accelerazione massima della fase
        prev = b.loco.stepPhase;
      });
    }
  });

  it('riferimenti continui da ogni stato: attesa, camminata, rotazione, corsa, frenata', () => {
    const a = new Athlete();
    let last: number[] | null = null;
    let maxStep = 0;
    const seq: MotionIntent[] = [STOP, move(0.3, 0.9), move(-2.5, 2.4, 'world'), { kind: 'stop', heading: { mode: 'rate', rate: 1.5 } }, move(1.2, THR), STOP];
    for (const intent of seq) {
      a.run(intent, 1.5, (b) => {
        const f = b.loco.frame!.now;
        const q = [f.left.hip, f.left.knee, f.left.ankle, f.left.abd, f.left.rot, f.right.hip, f.right.knee, f.right.ankle, f.right.abd, f.right.rot, f.rootZ];
        for (const x of q) expect(Number.isFinite(x)).toBe(true);
        if (last) q.forEach((x, k) => (maxStep = Math.max(maxStep, Math.abs(x - last![k]))));
        last = q;
      });
    }
    // Nessun salto di riferimento: al più qualche centesimo di radiante per tick (1 ms).
    expect(maxStep).toBeLessThan(0.05);
  });

  it('reset deterministico e pausa (nessun aggiornamento = nessun cambiamento)', () => {
    const trace = (a: Athlete) => {
      const out: number[] = [];
      a.run(move(0.7, 1.5), 1.5, (b) => out.push(b.loco.stepPhase, b.loco.frame!.now.left.hip, b.pose.x));
      return out;
    };
    const a = new Athlete();
    const t1 = trace(a);
    a.motion.reset({ x: 0, y: 0, yaw: 0 });
    a.loco.reset({ x: 0, y: 0, yaw: 0 });
    a.tick = 0;
    const t2 = trace(a);
    expect(t2).toEqual(t1);
    // Pausa: lo stato resta identico finché non si riprende; ripetere lo stesso tick non integra due volte.
    const before = a.loco.footStates;
    const phi = a.loco.stepPhase;
    a.loco.advance(a.tick - 1, dt, a.motion.output, a.pose);
    expect(a.loco.stepPhase).toBe(phi);
    expect(a.loco.footStates).toEqual(before);
  });

  it('due atleti indipendenti: nessuno stato condiviso', () => {
    const a = new Athlete({ x: 0, y: 0, yaw: 0 });
    const b = new Athlete({ x: 3, y: 0, yaw: Math.PI });
    const solo = new Athlete({ x: 0, y: 0, yaw: 0 });
    for (let i = 0; i < 3000; i++) {
      a.step(move(0, 2.0));
      b.step(i < 1500 ? STOP : move(1, THR, 'world'));
      solo.step(move(0, 2.0));
    }
    // L'atleta A è identico a quello che si muove da solo; B ha il proprio stato.
    expect(a.pose).toEqual(solo.pose);
    expect(a.loco.stepPhase).toBe(solo.loco.stepPhase);
    expect(a.loco.footStates).toEqual(solo.loco.footStates);
    expect(b.loco.mode).toBe('walking');
    expect(a.loco.mode).toBe('running');
    expect(footPsi(a.loco.stepPhase, 'sx')).not.toBe(footPsi(b.loco.stepPhase, 'sx'));
  });

  it('ripresa della camminata dopo le gambe del fondamentale: mai entrambi i piedi in oscillazione', () => {
    // Il fondamentale (salto) riancora gli appoggi ai piedi misurati con la fase ferma; alla ripresa un
    // piede può staccarsi in anticipo (fuori portata) nello stesso tick in cui l'altro raggiunge la fine
    // dell'appoggio. Piedi riancorati arretrati di 25 cm (fuori portata), ripresa a ogni fase del passo.
    const want = move(0, THR);
    let walkingTicks = 0;
    for (let k = 0; k < 12; k++) {
      const a = new Athlete();
      a.run(want, 1 + k * 0.037);
      const held = a.loco.footStates;
      const back = (s: 'sx' | 'dx') => ({ x: held[s].anchor.x - 0.25, y: held[s].anchor.y, yaw: held[s].anchor.yaw });
      const feet = { sx: back('sx'), dx: back('dx') };
      for (let i = 0; i < 40; i++) {
        a.loco.advance(a.tick, dt, a.motion.output, a.pose, true, false, feet);
        a.motion.update(a.tick, a.motion.reference, want, RUN.limits, dt);
        a.tick++;
      }
      a.run(want, 1.5, (b) => {
        if (b.loco.mode !== 'walking' && b.loco.mode !== 'ready') return;
        walkingTicks++;
        expect(b.loco.frame!.now.support).not.toBeNull();
      });
    }
    expect(walkingTicks).toBeGreaterThan(1000);
  });
});
