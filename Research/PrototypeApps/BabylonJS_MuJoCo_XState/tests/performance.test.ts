// Correzioni di prestazioni «senza compromessi» (vedi ../../PROFILAZIONE_FRAME_RATE.md):
// non devono cambiare né i dati del solver né ciò che l'HUD mostra.
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { loadSolver, MODEL_XML } from './helpers';
import { PhysicsEngine } from '../src/physics/engine';
import { BufferView, FieldViews } from '../src/physics/views';
import { AppRuntime, type FrameScheduler, type RuntimeStatus } from '../src/app/runtime';
import { Simulation } from '../src/sim/simulation';
import { FixedStepAccumulator } from '../src/sim/fixedStep';
import { RingBuffer } from '../src/telemetry/telemetry';

let mj: MainModule;
beforeAll(async () => {
  mj = await loadSolver();
});

describe('viste MuJoCo in cache', () => {
  let e: PhysicsEngine;
  beforeAll(() => {
    e = new PhysicsEngine(mj, MODEL_XML);
  });
  afterAll(() => e.dispose());

  it('leggono e scrivono la stessa memoria del solver', () => {
    for (let i = 0; i < 5; i++) e.step();
    const v = new FieldViews(e.data);
    expect(Array.from(v.f64('qpos'))).toEqual(Array.from(e.data.qpos as Float64Array));
    expect(v.f64('xpos')).toBe(v.f64('xpos')); // stessa vista, nessuna nuova creazione
    v.f64('ctrl')[0] = 0.123;
    expect((e.data.ctrl as Float64Array)[0]).toBe(0.123);
    e.step();
    // Dopo un passo la vista in cache vede i valori nuovi (non è una copia).
    expect(Array.from(v.f64('qvel'))).toEqual(Array.from(e.data.qvel as Float64Array));
  });

  it('restano corrette dopo la crescita della memoria WASM', () => {
    const v = new FieldViews(e.data);
    const before = v.f64('qpos');
    const buf = new BufferView(new mj.DoubleBuffer(6));
    const view0 = buf.view;
    // 800 MB: obbliga l'heap WASM a crescere (anche se test precedenti l'hanno già ingrandito).
    const big = new mj.DoubleBuffer(100_000_000);
    try {
      e.step();
      const after = v.f64('qpos');
      expect(after.buffer.byteLength).toBeGreaterThan(0);
      expect(Array.from(after)).toEqual(Array.from(e.data.qpos as Float64Array));
      // La crescita stacca la vista vecchia: la cache ne crea una nuova.
      expect(before.buffer.byteLength === 0 && after !== before).toBe(true);
      expect(buf.view.length).toBe(6);
      expect(view0.length === 0 && buf.view !== view0).toBe(true);
    } finally {
      big.delete();
      buf.buffer.delete();
    }
  });

  it('gli avvisi di instabilità di MuJoCo sono rilevati anche con il conteggio in cache', () => {
    const f = new PhysicsEngine(mj, MODEL_XML);
    try {
      for (let i = 0; i < 3; i++) f.step();
      expect(f.instabilityWarnings().count).toBe(0);
      f.qvel()[5] = Number.NaN;
      f.step(); // MuJoCo emette BADQVEL e azzera lo stato da sé
      const w = f.instabilityWarnings();
      expect(w.count).toBeGreaterThan(0);
      expect(w.text).not.toBe('');
      f.reset();
      expect(f.instabilityWarnings().count).toBe(0);
    } finally {
      f.dispose();
    }
  });
});

describe('ring buffer: ultime N voci', () => {
  it('restituisce le ultime voci in ordine senza copiare tutto', () => {
    const r = new RingBuffer<number>(5);
    expect(r.lastN(3)).toEqual([]);
    for (let i = 1; i <= 7; i++) r.push(i);
    expect(r.lastN(3)).toEqual([5, 6, 7]);
    expect(r.lastN(10)).toEqual(r.toArray());
    expect(r.lastN(0)).toEqual([]);
  });
});

describe('HUD aggiornato a cadenza limitata', () => {
  it('mentre corre pubblica al più ogni 100 ms; comandi e cambi di stato al frame successivo', () => {
    const statuses: RuntimeStatus[] = [];
    const callbacks: ((t: number) => void)[] = [];
    const scheduler: FrameScheduler = {
      request: (cb) => callbacks.push(cb),
      cancel: () => {},
    };
    const rt = new AppRuntime((s) => statuses.push(s), undefined, scheduler);
    try {
      rt.sim = new Simulation(mj, MODEL_XML, rt.config, rt.actor);
      rt.now = () => 0; // il numero di tick non dipende dalla velocità della macchina
      (rt as unknown as { startFrameLoop(): void }).startFrameLoop();
      rt.onFrame(0);
      rt.start();
      let n0 = statuses.length;
      rt.onFrame(50); // 50 ms → 50 tick da 1 ms
      expect(rt.sim.engine.tick).toBe(50);
      expect(statuses.length - n0).toBe(1);
      expect(statuses.at(-1)!.state).toBe('running');
      expect(statuses.at(-1)!.tick).toBe(50);
      expect(statuses.at(-1)!.tickP50Ms).toBeGreaterThan(0);
      // Solo tick: si aspetta la cadenza. Un comando invece si vede subito.
      n0 = statuses.length;
      rt.onFrame(66);
      rt.onFrame(83);
      expect(statuses.length).toBe(n0);
      rt.setSpeed(1);
      rt.onFrame(100);
      expect(statuses.length - n0).toBe(1);
      rt.onFrame(201);
      expect(statuses.length - n0).toBe(2);
      // Senza cambiamenti (in pausa) si pubblica comunque al più ogni 100 ms, per l'fps.
      rt.pause();
      rt.onFrame(210);
      const n1 = statuses.length;
      rt.onFrame(220);
      expect(statuses.length).toBe(n1);
      expect(statuses.at(-1)!.state).toBe('paused');
      rt.onFrame(330);
      expect(statuses.length).toBe(n1 + 1);
    } finally {
      rt.dispose();
    }
  });
});

describe('tetto al tempo di fisica per frame', () => {
  it('esaurito il tempo il resto si scarta: la simulazione rallenta, nessun recupero al frame dopo', () => {
    const acc = new FixedStepAccumulator(0.001, 100, 0.1);
    let n = 0;
    const step = () => (n++, true);
    expect(acc.advance(0.05, step, () => n < 12)).toBe(12);
    expect(acc.droppedTime).toBeCloseTo(0.038, 9);
    expect(acc.advance(0.01, step)).toBe(10);
    expect(acc.advance(0.05, step)).toBe(50); // senza tetto: tutti i passi
  });

  it('nel ciclo di frame: tetto attivo con disegno veloce, assente se il solo disegno supera 100 ms', () => {
    const rt = new AppRuntime(() => {}, undefined, { request: () => 1, cancel: () => {} });
    try {
      const sim = (rt.sim = new Simulation(mj, MODEL_XML, rt.config, rt.actor));
      // Orologio finto: ogni tick costa 1 ms, quanto il tempo che simula.
      let t = 0;
      rt.now = () => t;
      const tick = sim.tick.bind(sim);
      sim.tick = () => ((t += 1), tick());
      rt.onFrame(0);
      rt.start();
      // Disegno di 5 ms per frame: senza tetto il frame crescerebbe fino a 100 passi.
      let frame = 17;
      let clock = 0;
      for (let i = 0; i < 30; i++) {
        const before = sim.engine.tick;
        rt.onFrame((clock += frame));
        const steps = sim.engine.tick - before;
        frame = Math.max(1000 / 60, steps + 5);
      }
      expect(frame).toBeLessThan(18);
      const before = sim.engine.tick;
      rt.onFrame((clock += 300));
      expect(sim.engine.tick - before).toBe(100);
    } finally {
      rt.dispose();
    }
  });
});
