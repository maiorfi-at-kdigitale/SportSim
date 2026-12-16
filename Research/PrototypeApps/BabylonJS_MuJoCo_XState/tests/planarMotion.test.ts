import { describe, expect, it } from 'vitest';
import {
  applyPolicy,
  BodyMotionController,
  BodyMotionSystem,
  bodyId,
  bodyPointToWorld,
  localToWorld,
  minTravelTime,
  worldToLocal,
  wrapAngle,
  type MotionIntent,
  type MotionLimits,
  type MotionOutput,
  type PlanarPose,
} from '../src/locomotion/planarMotion';

const DT = 0.001;
const LIM: MotionLimits = { maxSpeed: 2, maxAcceleration: 4, maxDeceleration: 6, maxYawRate: 3, maxYawAcceleration: 12 };

/** Esegue n tick con un'intenzione costante; la posa misurata coincide con il riferimento (inseguimento ideale). */
function run(c: BodyMotionController, intent: MotionIntent, seconds: number, from = 0, limits = LIM): MotionOutput[] {
  const out: MotionOutput[] = [];
  const n = Math.round(seconds / DT);
  for (let i = 0; i < n; i++) out.push(c.update(from + i, c.reference, intent, limits, DT));
  return out;
}

const origin: PlanarPose = { x: 0, y: 0, yaw: 0 };
const dir = (o: MotionOutput) => Math.atan2(o.twist.vy, o.twist.vx);
const speed = (o: MotionOutput) => Math.hypot(o.twist.vx, o.twist.vy);

describe('modulo generico di moto nel piano', () => {
  it.each([
    ['avanti', 0],
    ['indietro', Math.PI],
    ['sinistra', Math.PI / 2],
    ['destra', -Math.PI / 2],
    ['diagonale avanti-sinistra', Math.PI / 4],
    ['diagonale indietro-destra', (-3 * Math.PI) / 4],
    ['angolo non cardinale 37°', (37 * Math.PI) / 180],
    ['angolo non cardinale 253°', (253 * Math.PI) / 180],
  ])('%s: velocità a regime nella direzione richiesta, senza voltarsi', (_name, angle) => {
    const c = new BodyMotionController(bodyId('a'), origin);
    const out = run(c, { kind: 'move', direction: angle, frame: 'local', speed: 1.5 }, 1.5);
    const last = out[out.length - 1];
    expect(speed(last)).toBeCloseTo(1.5, 9);
    expect(wrapAngle(dir(last) - angle)).toBeCloseTo(0, 9);
    // Orientamento mantenuto: passi indietro e laterali non obbligano a girarsi.
    expect(last.pose.yaw).toBe(0);
    // Spostamento coerente con la direzione.
    expect(wrapAngle(Math.atan2(last.pose.y, last.pose.x) - angle)).toBeCloseTo(0, 6);
  });

  it('riferimento locale e mondo con yaw non nullo', () => {
    const yaw = 1.1;
    const local = new BodyMotionController(bodyId('l'), { x: 0, y: 0, yaw });
    const world = new BodyMotionController(bodyId('w'), { x: 0, y: 0, yaw });
    const a = 0.4;
    const l = run(local, { kind: 'move', direction: a, frame: 'local', speed: 1 }, 1).pop()!;
    const w = run(world, { kind: 'move', direction: a, frame: 'world', speed: 1 }, 1).pop()!;
    expect(wrapAngle(dir(l) - (a + yaw))).toBeCloseTo(0, 9);
    expect(wrapAngle(dir(w) - a)).toBeCloseTo(0, 9);
    // Conversioni di riferimento inverse l'una dell'altra.
    const v = { x: 0.3, y: -0.7 };
    const back = localToWorld(worldToLocal(v, yaw), yaw);
    expect(back.x).toBeCloseTo(v.x, 12);
    expect(back.y).toBeCloseTo(v.y, 12);
    const p = bodyPointToWorld({ x: 1, y: 2, yaw: Math.PI / 2 }, { x: 0.5, y: 0 });
    expect(p.x).toBeCloseTo(1, 12);
    expect(p.y).toBeCloseTo(2.5, 12);
  });

  it('accelerazione e frenata limitate, arresto e inversione continui', () => {
    const c = new BodyMotionController(bodyId('a'), origin);
    const acc = run(c, { kind: 'move', direction: 0, frame: 'world', speed: 2 }, 1);
    // Velocità massima raggiunta in vmax/amax = 0,5 s, mai superata.
    expect(speed(acc[499])).toBeCloseTo(2, 9);
    expect(speed(acc[249])).toBeCloseTo(1, 9);
    for (const o of acc) {
      expect(Math.hypot(o.accel.ax, o.accel.ay)).toBeLessThanOrEqual(LIM.maxAcceleration + 1e-9);
      expect(speed(o)).toBeLessThanOrEqual(LIM.maxSpeed + 1e-12);
    }
    // Arresto: decelerazione limitata, velocità continua (nessun salto tra tick).
    const stop = run(c, { kind: 'stop' }, 0.5, 1000);
    let prev = acc[acc.length - 1];
    for (const o of stop) {
      expect(Math.hypot(o.twist.vx - prev.twist.vx, o.twist.vy - prev.twist.vy)).toBeLessThanOrEqual(LIM.maxDeceleration * DT + 1e-12);
      prev = o;
    }
    expect(speed(stop[stop.length - 1])).toBe(0);
    // Inversione di marcia: passa per lo zero con continuità.
    run(c, { kind: 'move', direction: 0, frame: 'world', speed: 2 }, 1, 2000);
    const rev = run(c, { kind: 'move', direction: Math.PI, frame: 'world', speed: 2 }, 1.5, 3000);
    const vxs = rev.map((o) => o.twist.vx);
    for (let i = 1; i < vxs.length; i++) expect(Math.abs(vxs[i] - vxs[i - 1])).toBeLessThanOrEqual(LIM.maxAcceleration * DT + 1e-12);
    expect(vxs[vxs.length - 1]).toBeCloseTo(-2, 9);
  });

  it('goTo rallenta in prossimità del bersaglio e si ferma senza sorpasso', () => {
    const c = new BodyMotionController(bodyId('a'), origin);
    const target = { x: 1.2, y: -0.9 };
    const out = run(c, { kind: 'goTo', target, arriveRadius: 0.005 }, 3);
    const last = out[out.length - 1];
    expect(Math.hypot(last.pose.x - target.x, last.pose.y - target.y)).toBeLessThan(0.01);
    expect(speed(last)).toBeLessThan(1e-3);
    // Nessun sorpasso: la distanza dal bersaglio non cresce mai.
    let d0 = Infinity;
    for (const o of out) {
      const d = Math.hypot(o.pose.x - target.x, o.pose.y - target.y);
      expect(d).toBeLessThanOrEqual(d0 + 1e-9);
      d0 = d;
    }
    // Tempo minimo teorico coerente con il profilo trapezoidale.
    // Istante di arresto (velocità < 1 mm/s) rispetto al minimo teorico partendo e arrivando da fermi.
    const tMin = minTravelTime(1.5, LIM);
    const reached = out.findIndex((o, k) => k > 10 && speed(o) < 1e-3) * DT;
    expect(reached).toBeGreaterThanOrEqual(tMin - 0.02);
    expect(reached).toBeLessThan(tMin + 0.3);
  });

  it('rotazione limitata lungo il percorso angolare breve, indipendente dalla traslazione', () => {
    const c = new BodyMotionController(bodyId('a'), { x: 0, y: 0, yaw: 3.0 });
    // Da 3,0 rad a -3,0 rad: il percorso breve attraversa ±π (0,28 rad), non 6 rad all'indietro.
    const out = run(c, { kind: 'move', direction: 0, frame: 'world', speed: 1, heading: { mode: 'yaw', yaw: -3.0 } }, 1);
    const last = out[out.length - 1];
    expect(wrapAngle(last.pose.yaw - -3.0)).toBeCloseTo(0, 3);
    expect(last.pose.yaw).toBeGreaterThan(3.0); // ha girato in senso antiorario
    for (const o of out) {
      expect(Math.abs(o.twist.wz)).toBeLessThanOrEqual(LIM.maxYawRate + 1e-9);
      expect(Math.abs(o.accel.alpha)).toBeLessThanOrEqual(LIM.maxYawAcceleration + 1e-9);
    }
    // La traslazione resta nella direzione del mondo richiesta mentre il corpo ruota.
    expect(wrapAngle(dir(last))).toBeCloseTo(0, 9);
    // Velocità angolare costante richiesta: limitata e raggiunta con accelerazione limitata.
    const spin = run(c, { kind: 'stop', heading: { mode: 'rate', rate: 10 } }, 1, 5000);
    expect(spin[spin.length - 1].twist.wz).toBeCloseTo(LIM.maxYawRate, 9);
    // Guardare nella direzione di marcia o verso un punto.
    const t = new BodyMotionController(bodyId('t'), origin);
    const tr = run(t, { kind: 'move', direction: 2, frame: 'world', speed: 1, heading: { mode: 'travel' } }, 2).pop()!;
    expect(wrapAngle(tr.pose.yaw - 2)).toBeCloseTo(0, 3);
    const p = new BodyMotionController(bodyId('p'), origin);
    const pt = run(p, { kind: 'stop', heading: { mode: 'point', point: { x: -1, y: -1 } } }, 2).pop()!;
    expect(wrapAngle(pt.pose.yaw - Math.atan2(-1, -1))).toBeCloseTo(0, 3);
  });

  it('due istanze indipendenti (nessuno stato condiviso) e sistema senza singleton', () => {
    const sys = new BodyMotionSystem();
    const a = sys.add(bodyId('atleta_1'), origin);
    const b = sys.add(bodyId('atleta_2'), { x: 3, y: 0, yaw: Math.PI });
    expect(() => sys.add(bodyId('atleta_1'), origin)).toThrow(/già registrato/);
    run(a, { kind: 'move', direction: 0, frame: 'local', speed: 1 }, 1);
    expect(b.reference).toEqual({ x: 3, y: 0, yaw: Math.PI });
    run(b, { kind: 'move', direction: 0, frame: 'local', speed: 1 }, 1);
    // Avanti locale di b (yaw π) = -X del mondo; a non è influenzato.
    expect(b.reference.x).toBeLessThan(3);
    expect(a.reference.x).toBeGreaterThan(0);
    expect(sys.ids()).toEqual(['atleta_1', 'atleta_2']);
    expect(new BodyMotionSystem().has(bodyId('atleta_1'))).toBe(false);
  });

  it('una sola integrazione per tick; pausa (nessun tick) e reset deterministici', () => {
    const c = new BodyMotionController(bodyId('a'), origin);
    const i: MotionIntent = { kind: 'move', direction: 0.3, frame: 'world', speed: 1 };
    const o1 = c.update(7, c.reference, i, LIM, DT);
    const o2 = c.update(7, c.reference, { kind: 'move', direction: 2, frame: 'world', speed: 2 }, LIM, DT);
    expect(o2).toBe(o1); // ricalcolo nello stesso tick: nessuna seconda integrazione
    run(c, i, 0.5, 8);
    const paused = c.reference;
    // In pausa non si chiama update: lo stato resta invariato.
    expect(c.reference).toEqual(paused);
    const trace = () => run(c, i, 0.3, 100000).map((o) => [o.pose.x, o.pose.y, o.pose.yaw]);
    c.reset(origin);
    const t1 = trace();
    c.reset(origin);
    const t2 = trace();
    expect(t2).toEqual(t1);
    expect(c.velocity).not.toEqual({ vx: 0, vy: 0, wz: 0 });
    c.reset(origin);
    expect(c.velocity).toEqual({ vx: 0, vy: 0, wz: 0 });
    expect(c.output).toBeNull();
  });

  it('ingressi non validi e corpo bloccato: niente NaN, riferimento contenuto vicino alla posa misurata', () => {
    const c = new BodyMotionController(bodyId('a'), origin, { positionLeash: 0.1 });
    const o = c.update(0, origin, { kind: 'move', direction: Number.NaN, frame: 'world', speed: 1 }, LIM, DT);
    expect([o.pose.x, o.pose.y, o.pose.yaw, o.twist.vx]).toEqual([0, 0, 0, 0]);
    const g = c.update(1, origin, { kind: 'goTo', target: { x: Number.POSITIVE_INFINITY, y: 0 } }, LIM, DT);
    expect(Number.isFinite(g.pose.x)).toBe(true);
    // Il corpo reale resta fermo nell'origine: il riferimento non fugge oltre la tolleranza.
    let last!: MotionOutput;
    for (let k = 2; k < 2000; k++) last = c.update(k, origin, { kind: 'move', direction: 0, frame: 'world', speed: 2 }, LIM, DT);
    expect(last.leashed).toBe(true);
    expect(Math.hypot(last.pose.x, last.pose.y)).toBeLessThanOrEqual(0.1 + 1e-12);
  });

  it('la politica dello stato attivo può vietare traslazione o rotazione', () => {
    const move: MotionIntent = { kind: 'move', direction: 1, frame: 'world', speed: 1, heading: { mode: 'yaw', yaw: 1 } };
    expect(applyPolicy(move, { limits: LIM, translate: false, rotate: true })).toEqual({ kind: 'stop', heading: { mode: 'yaw', yaw: 1 } });
    expect(applyPolicy(move, { limits: LIM, translate: true, rotate: false }).heading).toEqual({ mode: 'hold' });
    expect(minTravelTime(0, LIM)).toBe(0);
    expect(minTravelTime(1, { ...LIM, maxSpeed: 0 })).toBe(Infinity);
    expect(wrapAngle(3 * Math.PI)).toBeCloseTo(Math.PI, 12);
    expect(wrapAngle(-Math.PI)).toBeCloseTo(Math.PI, 12);
  });
});
