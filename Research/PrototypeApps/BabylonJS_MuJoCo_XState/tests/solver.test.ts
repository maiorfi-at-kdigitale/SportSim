import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { loadSolver, MODEL_XML } from './helpers';
import { PhysicsEngine } from '../src/physics/engine';
import { DEFAULT_CONFIG } from '../src/model/config';
import { Simulation } from '../src/sim/simulation';

let mj: MainModule;
beforeAll(async () => {
  mj = await loadSolver();
});

describe('modello MJCF compilato dal solver reale', () => {
  let e: PhysicsEngine;
  beforeAll(() => {
    e = new PhysicsEngine(mj, MODEL_XML);
  });
  afterAll(() => e.dispose());

  it('masse, dimensioni e passo coerenti con la configurazione', () => {
    const m = e.model;
    const mass = m.body_mass as Float64Array;
    let total = 0;
    for (let b = 1; b < m.nbody; b++) {
      expect(mass[b]).toBeGreaterThan(0);
      if (b !== e.ballBodyId) total += mass[b];
    }
    expect(total).toBeCloseTo(DEFAULT_CONFIG.athlete.nominalMass, 2);
    expect(mass[e.ballBodyId]).toBeCloseTo(DEFAULT_CONFIG.ball.mass, 6);
    expect((m.geom_size as Float64Array)[e.ballGeomId * 3]).toBeCloseTo(DEFAULT_CONFIG.ball.radius, 6);
    expect(e.timestep).toBe(DEFAULT_CONFIG.dt);
    // Sommità della testa in posa eretta = altezza nominale.
    e.reset();
    expect(e.headTop().z).toBeCloseTo(DEFAULT_CONFIG.athlete.nominalHeight, 6);
  });

  it('inerzie positive, giunti limitati e smorzati, attuatori a forza finita', () => {
    const m = e.model;
    const inertia = m.body_inertia as Float64Array;
    for (let i = 3; i < inertia.length; i++) expect(inertia[i]).toBeGreaterThan(0);
    const limited = m.jnt_limited as Uint8Array;
    const type = Int32Array.from(m.jnt_type as Int32Array);
    const damping = m.dof_damping as Float64Array;
    const dofadr = m.jnt_dofadr as Int32Array;
    const yaw = e.jointId('root_yaw');
    for (let j = 0; j < m.njnt; j++) {
      if (type[j] === 0) continue; // giunto libero del pallone
      // Unica eccezione dichiarata: lo yaw del bacino gira liberamente (360°) attorno alla verticale.
      expect(limited[j]).toBe(j === yaw ? 0 : 1);
      expect(damping[dofadr[j]]).toBeGreaterThan(0);
    }
    // Root planare assistito: traslazioni X/Y e yaw attuati, con forza limitata.
    for (const a of ['a_root_x', 'a_root_y', 'a_root_z', 'a_root_yaw']) expect(e.actuatorNames()).toContain(a);
    const flim = m.actuator_forcelimited as Uint8Array;
    const frange = m.actuator_forcerange as Float64Array;
    for (let a = 0; a < m.nu; a++) {
      expect(flim[a]).toBe(1);
      expect(Number.isFinite(frange[a * 2]) && Number.isFinite(frange[a * 2 + 1])).toBe(true);
    }
    // Pallone: nessuno smorzamento sul giunto libero (volo balistico).
    const ballDof = e.ballDofAdr;
    for (let k = 0; k < 6; k++) expect(damping[ballDof + k]).toBe(0);
  });

  it('identificatori risolti per nome, non indici presunti', () => {
    expect(() => e.bodyId('inesistente')).toThrow(/assente/);
    expect(e.bodyNames).toContain('mano_sx');
    expect(e.actuatorNames()).toHaveLength(e.model.nu);
  });
});

describe('dinamica reale', () => {
  it('volo balistico: senza mani né assistenze il pallone segue g = 9,81 m/s²', () => {
    const e = new PhysicsEngine(mj, MODEL_XML);
    e.reset(4);
    const q = e.qpos();
    const v = e.qvel();
    q[e.ballQposAdr] = 1.5; // lontano dall'atleta
    v[e.ballDofAdr + 2] = 6;
    v[e.ballDofAdr] = 0.3;
    mj.mj_forward(e.model, e.data);
    const z0 = 4;
    const n = 800;
    for (let i = 0; i < n; i++) {
      e.step();
      expect(e.ballExternalForce()).toEqual({ x: 0, y: 0, z: 0 });
    }
    const t = n * e.timestep;
    expect(e.time).toBeCloseTo(t, 9); // passo fisso
    // Integratore semi-implicito: errore O(dt) rispetto alla soluzione analitica.
    expect(e.ballPosition().z).toBeCloseTo(z0 + 6 * t - 0.5 * 9.81 * t * t, 2);
    expect(e.ballVelocity().z).toBeCloseTo(6 - 9.81 * t, 6);
    expect(e.ballPosition().x).toBeCloseTo(1.5 + 0.3 * t, 6);
    e.dispose();
    expect(e.isDisposed).toBe(true);
  });

  it('NaN/Inf rilevati con diagnostica', () => {
    const e = new PhysicsEngine(mj, MODEL_XML);
    expect(e.findNonFinite()).toBeNull();
    e.qvel()[5] = Number.NaN;
    expect(e.findNonFinite()).toMatch(/qvel\[5\]/);
    e.dispose();
  });
});

describe('simulazione completa con solver reale', () => {
  it('palleggio: rilanci consecutivi nei limiti, nessuna assistenza in volo, limiti articolari rispettati', () => {
    const sim = new Simulation(mj, MODEL_XML);
    const e = sim.engine;
    const m = e.model;
    const range = Float64Array.from(m.jnt_range as Float64Array);
    const qadr = Int32Array.from(m.jnt_qposadr as Int32Array);
    const type = Int32Array.from(m.jnt_type as Int32Array);
    const lim = Uint8Array.from(m.jnt_limited as Uint8Array);
    let worstLimit = 0;
    let flightAssist = 0;
    sim.start();
    const ticks = Math.round(20 / sim.config.dt);
    for (let i = 0; i < ticks; i++) {
      expect(sim.tick()).toBe(true);
      const q = e.qpos();
      for (let j = 0; j < m.njnt; j++) {
        if (type[j] === 0 || !lim[j]) continue;
        const x = q[qadr[j]];
        worstLimit = Math.max(worstLimit, range[j * 2] - x, x - range[j * 2 + 1]);
      }
      const ph = sim.phase;
      if (ph !== 'contact' && ph !== 'push') {
        const f = e.ballExternalForce();
        if (f.x || f.y || f.z || e.gripActive) flightAssist++;
      }
    }
    const cycles = sim.telemetry.cycles.toArray();
    expect(cycles.length).toBeGreaterThanOrEqual(10);
    // Configurazione predefinita: deriva casuale a ogni rilancio, inseguita dalla locomozione.
    expect(sim.status().losses).toBe(0);
    for (const c of cycles) {
      expect(c.lost).toBe(false);
      expect(Math.abs(c.apexError)).toBeLessThanOrEqual(0.25);
      // Pallone ricevuto vicino al punto ideale (che segue il corpo), non su un asse fisso.
      expect(c.horizontalError).toBeLessThanOrEqual(0.1);
      expect(Math.hypot(c.drift.x, c.drift.y)).toBeLessThanOrEqual(sim.config.juggle.drift.max + 1e-12);
      expect(c.contactDuration).toBeLessThanOrEqual(0.2);
      expect(c.flightAssistTicks).toBe(0);
    }
    expect(flightAssist).toBe(0);
    expect(sim.flightAssistViolations).toBe(0);
    // Target diversi a ogni rilancio, entro ±1 m dal nominale; apice valutato sul proprio target.
    const targets = cycles.map((c) => c.target);
    expect(new Set(targets.map((t) => t.toFixed(3))).size).toBeGreaterThan(cycles.length / 2);
    for (const t of targets) expect(Math.abs(t - sim.nominalTargetZ)).toBeLessThanOrEqual(1);
    // Braccia a riposo lungo i fianchi in ogni volo e pronte in ricezione con margine.
    for (const c of cycles) {
      expect(c.restReached).toBe(true);
      expect(c.minPalmZ).toBeLessThan(1.0);
      expect(c.readyLead).toBeGreaterThanOrEqual(sim.config.juggle.prepMargin);
    }
    // Registro delle transizioni: corsa e braccia attraversano tutti i propri stati.
    const entered = new Set(sim.telemetry.transitions.toArray().map((t) => `${t.region}:${t.to}`));
    for (const s of ['leftStance.absorb', 'leftStance.pushOff', 'flightAfterLeft', 'rightStance.absorb', 'rightStance.pushOff', 'flightAfterRight'])
      expect(entered).toContain(`locomotion:${s}`);
    for (const s of ['lowering', 'rest', 'raising', 'anticipate', 'handling.contact', 'handling.push', 'handling.release'])
      expect(entered).toContain(`arms:${s}`);
    for (const s of ['rising', 'falling', 'held']) expect(entered).toContain(`ball:${s}`);
    // Penetrazione nei limiti articolari (vincoli soft): al più qualche centesimo di radiante.
    expect(worstLimit).toBeLessThan(0.05);
    sim.dispose();
  });

  it('pausa ferma il tempo; reset ripetuto riporta allo stesso stato iniziale (determinismo)', () => {
    const sim = new Simulation(mj, MODEL_XML);
    const run = (n: number) => {
      for (let i = 0; i < n; i++) sim.tick();
      return { t: sim.engine.time, p: sim.engine.ballPosition(), q: Array.from(sim.engine.qpos()) };
    };
    sim.start();
    const a = run(1500);
    sim.pause();
    expect(sim.state).toBe('paused');
    const tPaused = sim.engine.time;
    expect(sim.tick()).toBe(false);
    expect(sim.engine.time).toBe(tPaused);
    sim.start();
    expect(sim.state).toBe('running');
    run(10);
    for (let k = 0; k < 3; k++) {
      sim.reset();
      expect(sim.state).toBe('ready');
      expect(sim.engine.time).toBe(0);
      expect(sim.telemetry.samples.size).toBe(0);
      sim.start();
      const b = run(1500);
      expect(b.t).toBeCloseTo(a.t, 12);
      expect(b.q).toEqual(a.q);
    }
    sim.dispose();
  });

  it('pallone perso: recupero senza arresto né reset occulto; target irraggiungibile ferma; timeout = palla persa', () => {
    // Pallone lasciato cadere troppo lontano per essere raggiunto in tempo -> perso, a terra, nuova palla.
    const miss = new Simulation(mj, MODEL_XML);
    miss.engine.qpos()[miss.engine.ballQposAdr] = 1.6;
    mj.mj_forward(miss.engine.model, miss.engine.data);
    miss.start();
    for (let i = 0; i < 6000; i++) expect(miss.tick()).toBe(true);
    const st = miss.status();
    expect(miss.state).toBe('running');
    expect(st.fault).toBeNull();
    expect(st.losses).toBe(1);
    expect(st.respawns).toBe(1);
    expect(st.ballGeneration).toBe(2);
    expect(miss.engine.time).toBeCloseTo(6, 9); // tempo globale mai azzerato
    expect(miss.telemetry.cycles.size).toBeGreaterThanOrEqual(1); // la nuova palla viene rilanciata
    expect(miss.flightAssistViolations).toBe(0);
    miss.reset();
    expect(miss.state).toBe('ready');
    expect(miss.status().ballGeneration).toBe(1);
    miss.dispose();

    const cfg = structuredClone(DEFAULT_CONFIG);
    cfg.juggle.targetHeadMultiple = 10; // ~ 19,8 m (+1 m): oltre la velocità massima di rilascio
    const far = new Simulation(mj, MODEL_XML, cfg);
    far.start();
    expect(far.state).toBe('halted');
    expect(far.status().fault).toBe('targetUnreachable');
    far.dispose();

    // Contatto oltre il timeout: rilancio fallito, la presa viene rilasciata e la palla è persa.
    const cfg2 = structuredClone(DEFAULT_CONFIG);
    cfg2.juggle.contactTimeout = 0.01;
    const slow = new Simulation(mj, MODEL_XML, cfg2);
    slow.start();
    for (let i = 0; i < 5000; i++) expect(slow.tick()).toBe(true);
    expect(slow.lossCounts.contactTimeout).toBeGreaterThanOrEqual(1);
    expect(slow.status().fault).toBeNull();
    expect(slow.lostBallForceViolations).toBe(0);
    slow.dispose();
  });

  it('divergenza numerica -> stato error con diagnostica, simulazione arrestata', () => {
    const sim = new Simulation(mj, MODEL_XML);
    sim.start();
    sim.tick();
    sim.engine.qvel()[0] = Number.POSITIVE_INFINITY;
    sim.tick();
    expect(sim.state).toBe('error');
    expect(sim.status().error).toMatch(/non finito/);
    expect(sim.tick()).toBe(false);
    sim.dispose();
  });
});
