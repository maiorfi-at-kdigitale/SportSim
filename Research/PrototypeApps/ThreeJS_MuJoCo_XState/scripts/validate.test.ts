// Validazione lunga con il solver MuJoCo WASM reale: 5 s di riscaldamento + 60 s misurati.
// Uso: npm run validate  -> scrive validation/results.json
import { mkdirSync, writeFileSync } from 'node:fs';
import { createHash } from 'node:crypto';
import { readFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import os from 'node:os';
import { expect, test } from 'vitest';
import { loadSolver, MODEL_XML } from '../tests/helpers';
import { Simulation, STABILIZATION_MODE } from '../src/sim/simulation';
import { percentiles } from '../src/telemetry/telemetry';

const WARMUP = 5;
const MEASURED = 60;

test('validazione 60 s simulati dopo riscaldamento', async () => {
  const mj = await loadSolver();
  const sim = new Simulation(mj, MODEL_XML);
  const e = sim.engine;
  const m = e.model;
  const dt = sim.config.dt;
  const range = m.jnt_range as Float64Array;
  const qadr = m.jnt_qposadr as Int32Array;
  const jtype = m.jnt_type as Int32Array;
  const g = (m.opt.gravity as Float64Array)[2];

  let worstLimit = { value: 0, joint: '' };
  let flightExternalTicks = 0;
  let flightTicks = 0;
  let maxBallisticAccErr = 0;
  let nonFinite = 0;
  const tickMs: number[] = [];
  const pelvis = e.bodyId('bacino');
  const feet = [e.bodyId('piede_sx'), e.bodyId('piede_dx')];
  const gait = { pelvisMin: Infinity, pelvisMax: -Infinity, footMin: [Infinity, Infinity], footMax: [-Infinity, -Infinity] };
  // Appoggi misurati dai contatti piede-suolo del solver: volo (0 piedi), singolo (1), doppio (2).
  const support = { flight: 0, single: 0, double: 0, switches: 0, last: '' as string };
  sim.start();
  const total = Math.round((WARMUP + MEASURED) / dt);
  const warmTicks = Math.round(WARMUP / dt);
  let stoppedAt: number | null = null;
  for (let i = 0; i < total; i++) {
    const t0 = performance.now();
    const ok = sim.tick();
    tickMs.push(performance.now() - t0);
    if (!ok) {
      stoppedAt = e.time;
      break;
    }
    if (i < warmTicks) continue;
    const pz = e.bodyPosition(pelvis).z;
    gait.pelvisMin = Math.min(gait.pelvisMin, pz);
    gait.pelvisMax = Math.max(gait.pelvisMax, pz);
    feet.forEach((f, k) => {
      const z = e.bodyPosition(f).z;
      gait.footMin[k] = Math.min(gait.footMin[k], z);
      gait.footMax[k] = Math.max(gait.footMax[k], z);
    });
    const onFloor = (['piede_sx', 'piede_dx'] as const).filter((f) =>
      sim.lastContacts.some((c) => (c.bodyA === f && c.bodyB === 'world') || (c.bodyB === f && c.bodyA === 'world')),
    );
    if (onFloor.length === 0) support.flight++;
    else if (onFloor.length === 1) {
      support.single++;
      if (support.last && support.last !== onFloor[0]) support.switches++;
      support.last = onFloor[0];
    } else support.double++;
    const q = e.qpos();
    for (let j = 0; j < m.njnt; j++) {
      if (jtype[j] === 0) continue;
      const v = Math.max(range[j * 2] - q[qadr[j]], q[qadr[j]] - range[j * 2 + 1]);
      if (v > worstLimit.value) worstLimit = { value: v, joint: mj.mj_id2name(m, mj.mjtObj.mjOBJ_JOINT.value, j) };
    }
    const ph = sim.phase;
    if (ph === 'flight' || ph === 'recover') {
      flightTicks++;
      const f = e.ballExternalForce();
      if (f.x || f.y || f.z || e.gripActive) flightExternalTicks++;
      // Balisticità: accelerazione del pallone calcolata dal solver = gravità (lontano dalle mani).
      if (!sim.lastContacts.some((c) => c.bodyA === 'pallone' || c.bodyB === 'pallone') && e.handBallClearance() > 0.02) {
        const a = e.qacc();
        const o = e.ballDofAdr;
        maxBallisticAccErr = Math.max(maxBallisticAccErr, Math.abs(a[o]), Math.abs(a[o + 1]), Math.abs(a[o + 2] - g));
      }
    }
    if (e.findNonFinite()) nonFinite++;
  }

  const startTick = warmTicks;
  const all = sim.telemetry.cycles.toArray();
  const cycles = all.filter((c) => c.startTick >= startTick);
  const abs = (a: number[]) => a.map(Math.abs);
  const stat = (a: number[]) => ({ min: Math.min(...a), max: Math.max(...a), mean: a.reduce((s, x) => s + x, 0) / a.length });
  const apexErr = cycles.map((c) => c.apexError);
  const contact = cycles.map((c) => c.contactDuration);
  const horiz = cycles.map((c) => c.horizontalError);
  const tickP = percentiles(tickMs);
  const pass = {
    atLeast10ConsecutiveThrows: cycles.length >= 10 && stoppedAt === null,
    apexWithin025: abs(apexErr).every((x) => x <= 0.25),
    horizontalWithin020: horiz.every((x) => x <= 0.2),
    contactGoal120ms: contact.every((x) => x <= 0.12),
    contactMax200ms: contact.every((x) => x <= 0.2),
    noNaN: nonFinite === 0,
    noBallDrop: stoppedAt === null && sim.status().fault === null,
    noAssistInFlight: flightExternalTicks === 0 && cycles.every((c) => c.flightAssistTicks === 0) && sim.flightAssistViolations === 0,
    jointLimits: worstLimit.value < 0.05,
    ballistic: maxBallisticAccErr < 1e-6,
    // Corsa saltellata: fasi di volo presenti, appoggi alternati, nessun doppio appoggio prolungato.
    joggingFlightPhase: support.flight / (support.flight + support.single + support.double) > 0.15,
    joggingAlternation: support.switches >= MEASURED * 2,
    joggingNoDoubleSupport: support.double / (support.flight + support.single + support.double) < 0.02,
  };
  const wasm = readFileSync(createRequire(import.meta.url).resolve('@mujoco/mujoco/mujoco.wasm'));
  const results = {
    generatedAt: new Date().toISOString(),
    environment: { node: process.version, platform: `${os.platform()} ${os.release()}`, cpu: os.cpus()[0]?.model, cores: os.cpus().length },
    solver: { package: '@mujoco/mujoco@4.1.0', build: 'single-thread', wasmSha256: createHash('sha256').update(wasm).digest('hex'), wasmBytes: wasm.length },
    config: { dt, warmupSeconds: WARMUP, measuredSeconds: MEASURED, targetZ: sim.targetZ, headReferenceZ: sim.headReferenceZ, stabilization: STABILIZATION_MODE },
    outcome: { finalState: sim.state, fault: sim.status().fault, stoppedAt, simulatedTime: e.time },
    pass,
    metrics: {
      cyclesMeasured: cycles.length,
      apexError: stat(apexErr),
      apex: stat(cycles.map((c) => c.apex)),
      horizontalErrorInFlight: stat(horiz),
      contactDurationS: stat(contact),
      gripDurationS: stat(cycles.map((c) => c.gripDuration)),
      releaseSpeed: stat(cycles.map((c) => c.releaseSpeed)),
      releaseHeight: stat(cycles.map((c) => c.releaseHeight)),
      peakHandForceN: stat(cycles.map((c) => c.peakHandForce)),
      horizontalAssistImpulseNs: stat(cycles.map((c) => c.assistImpulse)),
      gripForceLimitHits: sim.gripForceLimitHits,
      flightTicks,
      flightTicksWithExternalForceOrGrip: flightExternalTicks,
      maxBallisticAccelerationError: maxBallisticAccErr,
      worstJointLimitPenetrationRad: worstLimit,
      gait: {
        pelvisVerticalRangeM: gait.pelvisMax - gait.pelvisMin,
        footLiftM: gait.footMax.map((x, k) => x - gait.footMin[k]),
        flightFraction: support.flight / (support.flight + support.single + support.double),
        singleSupportFraction: support.single / (support.flight + support.single + support.double),
        doubleSupportFraction: support.double / (support.flight + support.single + support.double),
        supportSwitches: support.switches,
        stepFrequencyHz: sim.config.athlete.stepFrequency,
      },
      tickDurationMs: tickP,
    },
    cycles,
  };
  mkdirSync(new URL('../validation/', import.meta.url), { recursive: true });
  writeFileSync(new URL('../validation/results.json', import.meta.url), JSON.stringify(results, null, 2));
  console.log(JSON.stringify({ outcome: results.outcome, pass, metrics: results.metrics }, null, 2));
  sim.dispose();
  expect(Object.values(pass).every(Boolean)).toBe(true);
});
