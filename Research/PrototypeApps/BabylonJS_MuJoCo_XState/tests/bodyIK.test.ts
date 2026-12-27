import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { loadSolver, MODEL_XML, PALLEGGIO_ONLY } from './helpers';
import { PhysicsEngine, type Vec3 } from '../src/physics/engine';
import { BodyIK, JOINT_GROUPS, solveSPD } from '../src/ik/bodyIK';
import { DEFAULT_CONFIG } from '../src/model/config';
import { restArmJoints, Simulation } from '../src/sim/simulation';
import { BodyIKArmSolver } from '../src/ik/bodyIntents';

let mj: MainModule;
let e: PhysicsEngine;
let ik: BodyIK;
beforeAll(async () => {
  mj = await loadSolver();
  e = new PhysicsEngine(mj, MODEL_XML);
  ik = new BodyIK(e);
});
afterAll(() => {
  ik.dispose();
  e.dispose();
});

const dist = (a: Vec3, b: Vec3) => Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);

function freshPose(): void {
  e.reset(DEFAULT_CONFIG.ball.initialHeight, 3, 0);
  e.setInitialPose(restArmJoints(DEFAULT_CONFIG));
  ik.reset();
}

describe('cinematica inversa generica del corpo (solver reale)', () => {
  it('solveSPD risolve un sistema simmetrico definito positivo', () => {
    const A = Float64Array.from([4, 1, 0, 1, 3, 1, 0, 1, 2]);
    const x = solveSPD(A, Float64Array.from([1, 2, 3]), 3);
    expect(4 * x[0] + x[1]).toBeCloseTo(1, 10);
    expect(x[0] + 3 * x[1] + x[2]).toBeCloseTo(2, 10);
    expect(x[1] + 2 * x[2]).toBeCloseTo(3, 10);
  });

  it('sorveglia le coppie di segmenti che il modello fa collidere, escluso il pallone', () => {
    const pairs = ik.monitoredPairs.map((p) => p.join('|'));
    expect(pairs).toContain('g_mano_sx|g_mano_dx');
    expect(pairs.some((p) => p.includes('g_mano_sx') && p.includes('g_coscia_sx'))).toBe(true);
    expect(pairs.some((p) => p.includes('pallone') || p.includes('pavimento'))).toBe(false);
    // Coppie escluse per costruzione (sovrapposte attorno all'anca).
    expect(pairs.some((p) => p.includes('g_tronco') && p.includes('g_coscia'))).toBe(false);
  });

  it('porta il palmo su un bersaglio raggiungibile senza toccare lo stato del solver', () => {
    freshPose();
    const before = Float64Array.from(e.qpos());
    const target = { x: 0.3, y: 0.15, z: 1.75 };
    const sol = ik.solve({ tick: 0, intents: [{ node: 'palmo_sx', position: target }] });
    expect(sol.feasible).toBe(true);
    expect(sol.intents[0].positionError).toBeLessThan(0.002);
    expect(Object.keys(sol.joints).every((j) => JOINT_GROUPS.braccio_sx.includes(j) || JOINT_GROUPS.schiena.includes(j) || j === 'root_z')).toBe(true);
    // Riferimenti entro i limiti articolari del modello.
    const m = e.model;
    const range = m.jnt_range as Float64Array;
    for (const [name, r] of Object.entries(sol.joints)) {
      const j = e.jointId(name);
      expect(r.q).toBeGreaterThanOrEqual(range[j * 2]);
      expect(r.q).toBeLessThanOrEqual(range[j * 2 + 1]);
    }
    // Lo stato fisico non è stato modificato.
    expect(Array.from(e.qpos())).toEqual(Array.from(before));
  });

  it('il corpo fisico raggiunge il bersaglio solo tramite attuatori, gravità e contatti del solver', () => {
    freshPose();
    const target = { x: 0.32, y: 0.12, z: 1.7 };
    const palm = e.siteId('palmo_sx');
    let sol = null;
    for (let t = 0; t < 1200; t++) {
      sol = ik.solve({ tick: e.tick, intents: [{ node: 'palmo_sx', position: target }], joints: ['braccio_sx'], feedforward: 'gravity' });
      e.applyActuation({ tick: e.tick, jointTargets: sol.jointTargets });
      e.step();
    }
    expect(sol?.feasible).toBe(true);
    e.mj.mj_forward(e.model, e.data);
    expect(dist(e.sitePosition(palm), target)).toBeLessThan(0.02);
  });

  it('dichiara non realizzabile un bersaglio fuori portata, senza valori non finiti', () => {
    freshPose();
    const sol = ik.solve({ tick: 0, intents: [{ node: 'palmo_dx', position: { x: 0.2, y: -0.2, z: 3.2 } }], joints: ['braccio_dx'] });
    expect(sol.feasible).toBe(false);
    expect(sol.intents[0].issues.length).toBeGreaterThan(0);
    expect(sol.intents[0].positionError).toBeGreaterThan(0.5);
    for (const r of Object.values(sol.joints)) expect(Number.isFinite(r.q) && Number.isFinite(r.qd)).toBe(true);
  });

  it('non accetta pose compenetranti: il palmo non entra nella coscia', () => {
    freshPose();
    // Bersaglio raggiungibile ma dentro la coscia sinistra (asse a y = 0,09, da 0,90 a 0,50 m).
    const sol = ik.solve({
      tick: 0,
      intents: [{ node: 'palmo_sx', position: { x: 0, y: 0.09, z: 0.82 } }],
      joints: ['braccio_sx'],
      clearance: 0.01,
    });
    expect(sol.feasible).toBe(false);
    expect(sol.intents[0].issues).toContain('contatto');
    expect(sol.minClearance).toBeGreaterThan(-0.005);
  });

  it('le due mani non si compenetrano anche se richieste nello stesso punto', () => {
    freshPose();
    const p = { x: 0.35, y: 0, z: 1.6 };
    const sol = ik.solve({
      tick: 0,
      intents: [
        { node: 'palmo_sx', position: p },
        { node: 'palmo_dx', position: p },
      ],
      joints: ['braccio_sx', 'braccio_dx'],
    });
    expect(sol.feasible).toBe(false);
    expect(sol.minClearance).toBeGreaterThan(-0.005);
  });

  it('volontà di velocità: J·q̇* riproduce la velocità richiesta', () => {
    freshPose();
    const v = { x: 0.2, y: 0, z: 0.4 };
    const sol = ik.solve({
      tick: 0,
      intents: [{ node: 'palmo_sx', position: { x: 0.3, y: 0.15, z: 1.5 }, velocity: v }],
      joints: ['braccio_sx'],
    });
    // Differenza finita sulla soluzione: posa q* + q̇*·h.
    const h = 1e-4;
    const q = e.qpos();
    const saved = Float64Array.from(q);
    const palm = e.siteId('palmo_sx');
    for (const [name, r] of Object.entries(sol.joints)) q[e.model.jnt_qposadr[e.jointId(name)]] = r.q;
    mj.mj_kinematics(e.model, e.data);
    const p0 = e.sitePosition(palm);
    for (const [name, r] of Object.entries(sol.joints)) q[e.model.jnt_qposadr[e.jointId(name)]] = r.q + r.qd * h;
    mj.mj_kinematics(e.model, e.data);
    const p1 = e.sitePosition(palm);
    q.set(saved);
    mj.mj_forward(e.model, e.data);
    expect((p1.x - p0.x) / h).toBeCloseTo(v.x, 2);
    expect((p1.y - p0.y) / h).toBeCloseTo(v.y, 2);
    expect((p1.z - p0.z) / h).toBeCloseTo(v.z, 2);
  });

  it('volontà di sola accelerazione: il riferimento è integrato una volta per tick', () => {
    freshPose();
    const a = { x: 0, y: 0, z: 2 };
    const first = ik.solve({ tick: 10, intents: [{ node: 'palmo_sx', acceleration: a }], joints: ['braccio_sx'] });
    const p0 = first.intents[0].targetPosition!;
    let last = first;
    for (let t = 11; t <= 110; t++) {
      last = ik.solve({ tick: t, intents: [{ node: 'palmo_sx', acceleration: a }], joints: ['braccio_sx'] });
      // Ricalcolo nello stesso tick: nessuna doppia integrazione.
      if (t === 50) last = ik.solve({ tick: t, intents: [{ node: 'palmo_sx', acceleration: a }], joints: ['braccio_sx'] });
    }
    const T = 100 * e.timestep;
    const p = last.intents[0].targetPosition!;
    const v = last.intents[0].targetVelocity!;
    expect(v.z).toBeCloseTo(a.z * T, 6);
    expect(p.z - p0.z).toBeCloseTo(0.5 * a.z * T * T, 3);
    expect(Object.values(last.joints).some((r) => r.qdd !== 0)).toBe(true);
  });

  it('allineamento di un asse: lo sguardo (asse +X della testa) verso un punto', () => {
    freshPose();
    const head = e.bodyPosition(e.bodyId('testa'));
    const look = { x: 0.6, y: 0, z: 0.4 }; // ~34° verso l'alto, entro il limite di estensione del collo
    const sol = ik.solve({ tick: 0, intents: [{ node: 'testa', axis: { local: { x: 1, y: 0, z: 0 }, toward: look } }], joints: ['collo'] });
    expect(sol.intents[0].axisError).toBeLessThan(0.05);
    expect(sol.joints.collo_flex.q).toBeLessThan(-0.3);
    void head;
  });

  it('un giunto al limite viene fermato e segnalato', () => {
    freshPose();
    // Palmo dietro la schiena e in alto: chiede rotazioni oltre i limiti di spalla e gomito.
    const sol = ik.solve({ tick: 0, intents: [{ node: 'palmo_sx', position: { x: -0.45, y: 0.2, z: 1.75 } }], joints: ['braccio_sx'] });
    expect(sol.limitedJoints.length).toBeGreaterThan(0);
    expect(sol.feasible).toBe(false);
    expect(sol.intents[0].issues).toContain('limiteArticolare');
  });

  it('bersaglio dello sguardo in movimento: feedforward di velocità angolare del collo', () => {
    freshPose();
    const toward = { x: 1, y: 0, z: 0.5 };
    const still = ik.solve({ tick: 0, intents: [{ node: 'testa', axis: { local: { x: 1, y: 0, z: 0 }, toward } }], joints: ['collo'] });
    // Il bersaglio sale: la testa deve estendersi (collo_flex negativo = sguardo verso l'alto).
    const moving = ik.solve({
      tick: 1,
      intents: [{ node: 'testa', axis: { local: { x: 1, y: 0, z: 0 }, toward, towardRate: { x: 0, y: 0, z: 1 } } }],
      joints: ['collo'],
    });
    expect(Math.abs(still.joints.collo_flex.qd)).toBeLessThan(1e-6);
    // ω = t × ṫ / |t|² = 0,8 rad/s attorno a -Y; collo_flex ha asse +Y.
    expect(moving.joints.collo_flex.qd).toBeCloseTo(-0.8, 2);
  });

  it('carichi esterni: il feedforward compensa −Jᵀ·f della reazione sul nodo', () => {
    freshPose();
    const base = { tick: 0, intents: [{ node: 'palmo_sx', position: { x: 0.3, y: 0.12, z: 1.7 } }], joints: ['braccio_sx'], feedforward: 'gravity' as const };
    const a = ik.solve(base);
    const f = { x: 0, y: 0, z: -60 };
    const b = ik.solve({ ...base, tick: 1, loads: [{ node: 'palmo_sx', force: f }] });
    // Jacobiano del palmo calcolato sulla posa risolta.
    const q = e.qpos();
    const saved = Float64Array.from(q);
    for (const [name, r] of Object.entries(a.joints)) q[e.model.jnt_qposadr[e.jointId(name)]] = r.q;
    mj.mj_kinematics(e.model, e.data);
    mj.mj_comPos(e.model, e.data);
    const nv = e.model.nv;
    const jp = new mj.DoubleBuffer(3 * nv);
    const jr = new mj.DoubleBuffer(3 * nv);
    mj.mj_jacSite(e.model, e.data, jp, jr, e.siteId('palmo_sx'));
    const J = Float64Array.from(jp.GetView() as Float64Array);
    jp.delete();
    jr.delete();
    q.set(saved);
    mj.mj_forward(e.model, e.data);
    for (const [name, r] of Object.entries(b.joints)) {
      const dof = e.model.jnt_dofadr[e.jointId(name)];
      const expected = -(J[dof] * f.x + J[nv + dof] * f.y + J[2 * nv + dof] * f.z);
      expect(r.tau - a.joints[name].tau).toBeCloseTo(expected, 6);
    }
  });

  it('braccia come volontà sui palmi (modalità sperimentale): pose realizzabili e senza compenetrazioni', () => {
    freshPose();
    const arms = new BodyIKArmSolver(ik, { clearance: 0.01, preferredArm: DEFAULT_CONFIG.ik.preferredArm });
    const z = DEFAULT_CONFIG.palleggio.params.reception.catchHeight - DEFAULT_CONFIG.palleggio.params.reception.palmBelowBall;
    const [l, r] = arms.solve(0, [{ x: 0.03, y: 0.1, z }, { x: 0.03, y: -0.1, z }], 0, 0);
    expect(arms.last?.feasible).toBe(true);
    expect(arms.last?.minClearance).toBeGreaterThan(0.005);
    // Ramo con i gomiti aperti (rotazione dell'omero negativa) e bracci speculari.
    expect(l.q.rot).toBeLessThan(0);
    expect(l.q.flex).toBeCloseTo(r.q.flex, 3);
    expect(l.q.abd).toBeCloseTo(r.q.abd, 3);
  });

  it('nella simulazione completa lo sguardo è una volontà IK e i segmenti non si compenetrano', () => {
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
    sim.start();
    const seen = new Set<string>();
    let worst = 0;
    for (let i = 0; i < 3000; i++) {
      expect(sim.tick()).toBe(true);
      const st = sim.status();
      seen.add(st.gaze);
      worst = Math.max(worst, st.selfPenetration);
    }
    expect(seen.has('off')).toBe(true);
    expect(seen.has('ok') || seen.has('limit')).toBe(true);
    expect(worst).toBeLessThan(0.03);
    sim.dispose();
  });
});
