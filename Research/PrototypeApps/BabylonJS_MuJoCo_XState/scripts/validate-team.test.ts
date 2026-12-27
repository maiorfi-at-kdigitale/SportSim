// Validazione della squadra con il solver reale: 60 s simulati per N = 2…6 e uno scenario con cambi
// del numero di uomini in esecuzione e in pausa. Uso: npm run validate -> scrive validation/team.json
import { mkdirSync, writeFileSync } from 'node:fs';
import { expect, it } from 'vitest';
import { loadSolver, MODEL_XML, PALLEGGIO_ONLY } from '../tests/helpers';
import { Simulation } from '../src/sim/simulation';
import { formationRadius } from '../src/sim/formation';
import { percentiles } from '../src/telemetry/telemetry';

const OUT = new URL('../validation/', import.meta.url);
const SECONDS = 60;

function summary(sim: Simulation) {
  const cycles = sim.telemetry.cycles.toArray();
  const received = cycles.filter((c) => !c.lost && c.receiver != null);
  const toOthers = received.filter((c) => c.receiver !== c.thrower);
  const errs = received.map((c) => c.horizontalError).sort((a, b) => a - b);
  const st = sim.status();
  return {
    simulatedSeconds: sim.engine.time,
    state: st.state,
    error: st.error,
    passes: sim.passes,
    passesToOthers: sim.passesToOthers,
    receptions: sim.receptions.length,
    receptionsBetweenDifferentPlayers: sim.receptions.filter((r) => r.thrower !== r.receiver).length,
    receivedByDestination: sim.receivedByDestination,
    destinationHitRate: sim.receptions.length ? sim.receivedByDestination / sim.receptions.length : null,
    losses: { ...sim.lossCounts },
    ballGenerations: sim.ballGeneration,
    gripForceLimitHits: sim.gripForceLimitHits,
    exclusivityViolations: sim.exclusivityViolations,
    gripRefusals: sim.gripRefusals,
    flightAssistViolations: sim.flightAssistViolations,
    lostBallForceViolations: sim.lostBallForceViolations,
    horizontalErrorAtReception: errs.length ? { max: errs.at(-1), p95: errs[Math.floor(0.95 * (errs.length - 1))] } : null,
    apexMax: cycles.length ? Math.max(...cycles.map((c) => c.apex)) : null,
    passPairs: toOthers.map((c) => `${c.thrower}→${c.receiver}`),
    tickDurationMs: percentiles(sim.telemetry.tickDurationsMs.toArray()),
    formationDistanceAtEnd: st.players.map((p) => ({ id: p.id, distance: p.slotDistance, role: p.holder ? 'palla' : p.interceptor ? 'ricevitore' : 'formazione' })),
  };
}

it('squadra: 60 s simulati per N = 2…6 e cambi dinamici', async () => {
  const mj = await loadSolver();
  const out: Record<string, unknown> = { generatedAt: new Date().toISOString(), node: process.version, seconds: SECONDS, runs: {} };
  for (let n = 2; n <= 6; n++) {
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY, undefined, { players: n });
    sim.start();
    // Un solo inseguitore e un solo uomo in gestione della palla a ogni tick.
    let maxChasing = 0;
    let maxHandling = 0;
    for (let k = 0; k < SECONDS * 1000; k++) {
      sim.tick();
      maxChasing = Math.max(maxChasing, sim.players.filter((p) => p.intentKind === 'intercept').length);
      maxHandling = Math.max(maxHandling, sim.players.filter((p) => ['contact', 'push', 'release'].includes(p.phase ?? '')).length);
    }
    (out.runs as Record<string, unknown>)[`N${n}`] = { players: n, radius: formationRadius(n), maxChasing, maxHandling, ...summary(sim) };
    expect(sim.status().error).toBeNull();
    expect(maxChasing).toBeLessThanOrEqual(1);
    expect(maxHandling).toBeLessThanOrEqual(1);
    expect(sim.exclusivityViolations).toBe(0);
    sim.dispose();
  }

  // Scenario: 2 → 4 (in esecuzione) → 6 (in pausa) → 3 → 1 → 3, 60 s in tutto.
  const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY, undefined, { players: 2 });
  sim.start();
  const log: unknown[] = [];
  const at = (t: number, fn: () => void) => ({ t, fn });
  const plan = [
    at(5, () => sim.setPlayerCount(4)),
    at(15, () => {
      sim.pause();
      sim.setPlayerCount(6);
      sim.start();
    }),
    at(25, () => sim.setPlayerCount(3)),
    at(40, () => sim.setPlayerCount(1)),
    at(45, () => sim.setPlayerCount(3)),
  ];
  for (let k = 0; k < SECONDS * 1000; k++) {
    const p = plan[0];
    if (p && sim.engine.time >= p.t) {
      plan.shift();
      const holder = sim.engine.gripHolder;
      p.fn();
      log.push({ t: sim.engine.time, players: sim.playerCount, holderBefore: holder >= 0 ? holder + 1 : null, state: sim.state });
    }
    sim.tick();
  }
  out.dynamic = { changes: log, rebuilds: sim.rebuilds, ...summary(sim) };
  expect(sim.status().error).toBeNull();
  expect(sim.state).toBe('running');
  sim.dispose();

  mkdirSync(OUT, { recursive: true });
  writeFileSync(new URL('team.json', OUT), JSON.stringify(out, null, 2));
});
