import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { loadSolver, MODEL_XML, PALLEGGIO_ONLY } from './helpers';
import { PhysicsEngine } from '../src/physics/engine';
import { derivePalleggio } from '../src/fundamentals/palleggio';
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
      if (b !== e.ballBodyId && !e.isGroundBallBody(b)) total += mass[b];
    }
    expect(total).toBeCloseTo(DEFAULT_CONFIG.athlete.nominalMass, 2);
    expect(mass[e.ballBodyId]).toBeCloseTo(DEFAULT_CONFIG.ball.mass, 6);
    // Deposito dei palloni a terra: stessi massa e raggio del pallone attivo.
    expect(e.groundSlots.length).toBe(8);
    for (const s of e.groundSlots) {
      expect(mass[s.bodyId]).toBeCloseTo(DEFAULT_CONFIG.ball.mass, 6);
      expect((m.geom_size as Float64Array)[s.geomId * 3]).toBeCloseTo(DEFAULT_CONFIG.ball.radius, 6);
    }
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

  /** Lascia cadere il pallone attivo lontano dall'atleta e misura i rimbalzi sul pavimento. */
  function dropBounces(e: PhysicsEngine, z0: number, n: number) {
    e.reset(z0, 3, 0);
    const bounces: { vin: number; vout: number; ms: number }[] = [];
    let start = -1;
    let vin = 0;
    let prevVz = 0;
    let maxFloorContacts = 0;
    for (let i = 0; i < n; i++) {
      e.step();
      const obs = e.observeContacts(true);
      const floor = obs.samples.filter((c) => [c.bodyA, c.bodyB].includes('pallone') && [c.bodyA, c.bodyB].includes('world')).length;
      maxFloorContacts = Math.max(maxFloorContacts, floor);
      const vz = e.ballVelocity().z;
      if (floor && start < 0) {
        start = i;
        vin = prevVz;
      } else if (!floor && start >= 0) {
        bounces.push({ vin, vout: vz, ms: i - start });
        start = -1;
      }
      prevVz = vz;
    }
    return { bounces, maxFloorContacts };
  }

  it('rimbalzo sul pavimento da pallone da pallavolo: restituzione 0,70–0,80, contatto di pochi ms', () => {
    const e = new PhysicsEngine(mj, MODEL_XML);
    const { bounces, maxFloorContacts } = dropBounces(e, 2.5, 3000);
    // Una sola coppia pallone-pavimento: quella esplicita (elastica) sostituisce quella dinamica.
    expect(maxFloorContacts).toBe(1);
    expect(bounces.length).toBeGreaterThanOrEqual(3);
    for (const b of bounces.slice(0, 3)) {
      const cor = -b.vout / b.vin;
      expect(cor).toBeGreaterThan(0.7);
      expect(cor).toBeLessThan(0.8);
      expect(b.ms).toBeGreaterThanOrEqual(5);
      expect(b.ms).toBeLessThanOrEqual(12);
    }
    e.dispose();
  });

  it('palla persa nel deposito: stato copiato senza salti, moto libero continuo, il più vecchio è riciclato', () => {
    const e = new PhysicsEngine(mj, MODEL_XML);
    e.reset(1.2, 3, 0);
    const q = e.qpos();
    const v = e.qvel();
    v[e.ballDofAdr] = 1.2;
    v[e.ballDofAdr + 2] = -2;
    v[e.ballDofAdr + 4] = 5; // effetto
    mj.mj_forward(e.model, e.data);
    expect(e.groundBalls()).toEqual([]);
    const before = { q: Array.from(q.subarray(e.ballQposAdr, e.ballQposAdr + 7)), v: Array.from(v.subarray(e.ballDofAdr, e.ballDofAdr + 6)) };
    expect(e.retireBall(1)).toBe('pallone_a_terra_1');
    const s = e.groundSlots[0];
    expect(Array.from(q.subarray(s.qposAdr, s.qposAdr + 7))).toEqual(before.q);
    expect(Array.from(v.subarray(s.dofAdr, s.dofAdr + 6))).toEqual(before.v);
    expect(e.isGroundBallActive(s.bodyId)).toBe(true);
    expect(e.isGroundBallActive(e.groundSlots[1].bodyId)).toBe(false);
    e.respawnBall({ x: 0, y: 0, z: 5 });
    // Il pallone a terra cade (gravità non più compensata), rimbalza e si allontana; i parcheggiati restano fermi.
    let floorHits = 0;
    let wasOnFloor = false;
    for (let i = 0; i < 1500; i++) {
      e.applyGroundBallDrag(1.2, 0.47, 0.105);
      e.step();
      const gb = e.groundBalls()[0];
      const on = gb.position.z < 0.105 + 0.002;
      if (on && !wasOnFloor) floorHits++;
      wasOnFloor = on;
    }
    expect(floorHits).toBeGreaterThanOrEqual(2);
    expect(e.groundBalls()[0].position.x).toBeGreaterThan(4);
    const parked = e.groundSlots[1];
    expect(q[parked.qposAdr + 2]).toBeCloseTo(50, 6);
    expect(Math.abs(v[parked.dofAdr + 2])).toBeLessThan(1e-9);
    // Deposito pieno: la nona palla persa ricicla il pallone a terra più vecchio.
    for (let g = 2; g <= 8; g++) e.retireBall(g);
    expect(e.groundBalls().map((b) => b.generation)).toEqual([1, 2, 3, 4, 5, 6, 7, 8]);
    expect(e.retireBall(9)).toBe('pallone_a_terra_1');
    expect(e.groundBalls().map((b) => b.generation)).toEqual([2, 3, 4, 5, 6, 7, 8, 9]);
    // Il reset riparcheggia tutto il deposito.
    e.reset();
    expect(e.groundBalls()).toEqual([]);
    expect(q[s.qposAdr + 2]).toBeCloseTo(50, 9);
    e.dispose();
  });

  it('pallone libero: parametri di contatto elastici a palla persa, quelli del palleggio alla nuova palla', () => {
    const e = new PhysicsEngine(mj, MODEL_XML);
    const solref = () => Array.from(e.mv.f64('geom_solref').subarray(e.ballGeomId * 2, e.ballGeomId * 2 + 2));
    const held = solref();
    expect(held).toEqual([0.01, 1]);
    e.setBallLoose(true);
    expect(solref()).toEqual([-150000, -80]);
    expect(e.mv.i32('geom_condim')[e.ballGeomId]).toBe(6);
    e.respawnBall({ x: 0, y: 0, z: 5 });
    expect(solref()).toEqual(held);
    expect(e.isBallLoose).toBe(false);
    e.setBallLoose(true);
    e.reset();
    expect(solref()).toEqual(held);
    e.dispose();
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
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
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
      expect(Math.hypot(c.drift.x, c.drift.y)).toBeLessThanOrEqual(sim.config.palleggio.params.drift.max + 1e-12);
      expect(c.contactDuration).toBeLessThanOrEqual(0.2);
      expect(c.flightAssistTicks).toBe(0);
    }
    expect(flightAssist).toBe(0);
    expect(sim.flightAssistViolations).toBe(0);
    // Target diversi a ogni rilancio, entro ±1 m dal nominale; apice valutato sul proprio target.
    const targets = cycles.map((c) => c.target);
    expect(new Set(targets.map((t) => t.toFixed(3))).size).toBeGreaterThan(cycles.length / 2);
    for (const t of targets) expect(Math.abs(t - sim.nominalTargetZ)).toBeLessThanOrEqual(1);
    // In ogni volo le braccia vanno a riposo lungo i fianchi oppure, se il volo non lo consente
    // (`restWindow`), restano alte sopra la fronte: mai a metà. Preparazione avviata con margine.
    let rested = 0;
    for (const c of cycles) {
      if (c.restReached) {
        rested++;
        expect(c.minPalmZ).toBeLessThan(1.0);
      } else expect(c.minPalmZ).toBeGreaterThan(1.7);
      expect(c.readyLead).toBeGreaterThanOrEqual(sim.config.palleggio.params.timing.prepMargin);
    }
    expect(rested).toBeGreaterThan(cycles.length / 2);
    // Registro delle transizioni: locomozione e braccia attraversano i propri stati. Il palleggio si fa in
    // attesa reattiva (passi alternati con doppio appoggio) e camminando, con il salto del fondamentale:
    // nessun volo da corsa (il solo volo è quello del salto).
    const entered = new Set(sim.telemetry.transitions.toArray().map((t) => `${t.region}:${t.to}`));
    for (const s of ['ready.doubleSupport', 'walking.leftStance', 'walking.rightStance', 'walking.doubleSupport', 'jumping.doubleSupport', 'jumping.flight'])
      expect(entered).toContain(`locomotion:${s}`);
    for (const s of entered) expect(s).not.toMatch(/^locomotion:(running|braking)\.|^locomotion:(ready|walking|turning)\.flight/);
    for (const s of ['lowering', 'rest', 'raising', 'load', 'anticipate', 'handling.contact', 'handling.push', 'handling.release', 'land'])
      expect(entered).toContain(`arms:${s}`);
    for (const s of ['rising', 'falling', 'held']) expect(entered).toContain(`ball:${s}`);
    // Penetrazione nei limiti articolari (vincoli soft): al più qualche centesimo di radiante.
    expect(worstLimit).toBeLessThan(0.05);
    sim.dispose();
  });

  it('pausa ferma il tempo; reset ripetuto riporta allo stesso stato iniziale (determinismo)', () => {
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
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
    const miss = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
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

    // Variante del fondamentale (target ~ 19,8 m, +1 m): oltre la velocità massima di rilascio.
    const cfg = { ...PALLEGGIO_ONLY, palleggio: derivePalleggio({ params: { target: { headMultiple: 10 } } }) };
    const far = new Simulation(mj, MODEL_XML, cfg);
    far.start();
    expect(far.state).toBe('halted');
    expect(far.status().fault).toBe('targetUnreachable');
    far.dispose();

    // Contatto oltre il timeout: rilancio fallito, la presa viene rilasciata e la palla è persa.
    const cfg2 = { ...PALLEGGIO_ONLY, palleggio: derivePalleggio({ params: { timing: { contactTimeout: 0.01 } } }) };
    const slow = new Simulation(mj, MODEL_XML, cfg2);
    slow.start();
    for (let i = 0; i < 5000; i++) expect(slow.tick()).toBe(true);
    expect(slow.lossCounts.contactTimeout).toBeGreaterThanOrEqual(1);
    expect(slow.status().fault).toBeNull();
    expect(slow.lostBallForceViolations).toBe(0);
    slow.dispose();
  });

  it('divergenza numerica -> stato error con diagnostica, simulazione arrestata', () => {
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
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
