// Correzioni di prestazioni «senza compromessi» (vedi ../../PROFILAZIONE_FRAME_RATE.md):
// non devono cambiare né i dati del solver né ciò che l'HUD mostra.
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { loadSolver, MODEL_XML } from './helpers';
import { PhysicsEngine } from '../src/physics/engine';
import { BufferView, FieldViews } from '../src/physics/views';
import { AppRuntime, type FrameScheduler, type RuntimeStatus } from '../src/app/runtime';
import { Simulation } from '../src/sim/simulation';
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

describe('HUD aggiornato una volta per frame', () => {
  it('un frame con molti tick pubblica lo stato una sola volta', () => {
    const statuses: RuntimeStatus[] = [];
    const callbacks: ((t: number) => void)[] = [];
    const scheduler: FrameScheduler = {
      request: (cb) => callbacks.push(cb),
      cancel: () => {},
    };
    const rt = new AppRuntime((s) => statuses.push(s), undefined, scheduler);
    try {
      rt.sim = new Simulation(mj, MODEL_XML, rt.config, rt.actor);
      (rt as unknown as { startFrameLoop(): void }).startFrameLoop();
      rt.onFrame(0);
      rt.start();
      const n0 = statuses.length;
      rt.onFrame(50); // 50 ms → 50 tick da 1 ms
      expect(rt.sim.engine.tick).toBe(50);
      expect(statuses.length - n0).toBe(1);
      expect(statuses.at(-1)!.state).toBe('running');
      expect(statuses.at(-1)!.tick).toBe(50);
      expect(statuses.at(-1)!.tickP50Ms).toBeGreaterThan(0);
      rt.onFrame(66);
      expect(statuses.length - n0).toBe(2);
      // Senza cambiamenti (in pausa) si pubblica comunque al più ogni 100 ms, per l'fps.
      rt.pause();
      rt.onFrame(80);
      const n1 = statuses.length;
      rt.onFrame(90);
      expect(statuses.length).toBe(n1);
      expect(statuses.at(-1)!.state).toBe('paused');
      rt.onFrame(200);
      expect(statuses.length).toBe(n1 + 1);
    } finally {
      rt.dispose();
    }
  });
});
