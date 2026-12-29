import { writeFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import { Simulation } from '../src/sim/simulation';
import type { TechniqueMode } from '../src/sim/technique';
import { loadSolver, MODEL_XML, withTechnique } from '../tests/helpers';

/** Validazione lunga del bagher (KDP-76): modalità singola e squadra, risultati in validation/bagher.json. */
const SECONDS = 120;
const out: Record<string, unknown>[] = [];

describe('validazione del bagher', () => {
  it.each<[TechniqueMode, number]>([
    ['bagher', 1],
    ['auto', 1],
    ['bagher', 4],
    ['auto', 4],
  ])('%s con %i uomini', async (mode, players) => {
    const sim = new Simulation(await loadSolver(), MODEL_XML, withTechnique(mode), undefined, { players });
    sim.start();
    // Le difese sulle schiacciate hanno un errore proprio (impatto assistito): vanno misurate a parte.
    const direction: number[] = [];
    const digDirection: number[] = [];
    const speedRatio: number[] = [];
    for (let t = 0; t < SECONDS * 1000; t++) {
      const before = sim.players.map((p) => p.phase);
      sim.tick();
      sim.players.forEach((p, i) => {
        if (before[i] !== 'impact' || p.phase !== 'follow') return;
        const want = p.controller.bagherPlan!.outgoing;
        const v = sim.engine.ballVelocity();
        const a = Math.hypot(want.x, want.y, want.z);
        const b = Math.hypot(v.x, v.y, v.z);
        const choice = sim.telemetry.ballEvents.toArray().filter((e) => e.event === 'technique').at(-1);
        (choice?.reason === 'spikeDefence' ? digDirection : direction).push((Math.acos(Math.min(1, (want.x * v.x + want.y * v.y + want.z * v.z) / (a * b))) * 180) / Math.PI);
        speedRatio.push(b / a);
      });
    }
    const cycles = sim.telemetry.cycles.toArray().filter((c) => c.technique === 'bagher');
    const sorted = (v: number[]) => [...v].sort((x, y) => x - y);
    const q = (v: number[], p: number) => Number((sorted(v)[Math.floor(p * (v.length - 1))] ?? NaN).toFixed(3));
    const reasons: Record<string, number> = {};
    for (const e of sim.telemetry.ballEvents.toArray()) if (e.event === 'technique') reasons[`${e.reason}:${e.technique}`] = (reasons[`${e.reason}:${e.technique}`] ?? 0) + 1;
    const losses = Object.values(sim.lossCounts).reduce((a, b) => a + b, 0);
    const violations = sim.exclusivityViolations + sim.flightAssistViolations + sim.lostBallForceViolations + sim.gripRefusals;
    out.push({
      mode,
      players,
      seconds: SECONDS,
      techniques: { ...sim.techniqueCounts },
      losses: { ...sim.lossCounts },
      undugSpikes: sim.spikes.length - sim.telemetry.ballEvents.toArray().filter((e) => e.event === 'dig').length,
      passes: sim.passes,
      receivedByDestination: sim.receivedByDestination,
      exitAngleErrorDeg: { p50: q(direction, 0.5), p95: q(direction, 0.95) },
      digExitAngleErrorDeg: { p50: q(digDirection, 0.5), p95: q(digDirection, 0.95) },
      exitSpeedRatio: { p05: q(speedRatio, 0.05), p50: q(speedRatio, 0.5), p95: q(speedRatio, 0.95) },
      apexErrorM: { p05: q(cycles.map((c) => c.apexError), 0.05), p50: q(cycles.map((c) => c.apexError), 0.5), p95: q(cycles.map((c) => c.apexError), 0.95) },
      contactMs: { p50: q(cycles.map((c) => c.contactDuration * 1000), 0.5) },
      choices: reasons,
      violations,
      state: sim.state,
    });
    writeFileSync(new URL('../validation/bagher.json', import.meta.url), `${JSON.stringify(out, null, 2)}\n`);
    expect(sim.state).toBe('running');
    expect(violations).toBe(0);
    // Le schiacciate non difese sono palle perse attese (vedi SCHIACCIATA.md) e non contano.
    const undug = sim.spikes.length - sim.telemetry.ballEvents.toArray().filter((e) => e.event === 'dig').length;
    expect((losses - undug) / sim.passes).toBeLessThan(sim.spikes.length ? 0.2 : 0.08);
    expect(q(direction, 0.5)).toBeLessThan(5);
    expect(sim.techniqueCounts.bagher).toBeGreaterThan(5);
    sim.dispose();
  });
});
