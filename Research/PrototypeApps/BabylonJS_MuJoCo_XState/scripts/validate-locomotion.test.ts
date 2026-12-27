// Validazione di locomozione e recupero con il solver MuJoCo WASM reale.
// Uso: npm run validate  -> scrive validation/locomotion.json
//  A) moto manuale: direzioni continue (anche non cardinali) in riferimento locale con yaw non nullo,
//     e rotazione lungo il percorso breve: direzione ottenuta, inseguimento del riferimento;
//  B) palleggio automatico dopo una rotazione (yaw ≠ 0): offset ideale portato nel mondo con lo yaw;
//  C) 60 s con quattro rilanci resi irraggiungibili: perdita, caduta, pavimento, nuova palla, ripresa.
import { mkdirSync, writeFileSync } from 'node:fs';
import { expect, test } from 'vitest';
import { loadSolver, MODEL_XML, PALLEGGIO_ONLY } from '../tests/helpers';
import { Simulation, STABILIZATION_MODE } from '../src/sim/simulation';
import { recoveryPhase } from '../src/machine/simMachine';
import { wrapAngle, type MotionIntent } from '../src/locomotion/planarMotion';

const deg = (r: number) => (r * 180) / Math.PI;
const stat = (a: number[]) =>
  a.length ? { min: Math.min(...a), max: Math.max(...a), mean: a.reduce((s, x) => s + x, 0) / a.length, n: a.length } : null;

test('validazione locomozione e recupero', async () => {
  const mj = await loadSolver();
  const out: Record<string, unknown> = { generatedAt: new Date().toISOString(), stabilization: STABILIZATION_MODE };

  // --- A) Moto manuale: direzioni continue e rotazione ---------------------------------------
  {
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
    const e = sim.engine;
    const qv = () => sim.root.measuredTwist();
    sim.start();
    sim.setLocomotionMode('manual');
    const yaw0 = 0.6;
    sim.setManualIntent({ kind: 'stop', heading: { mode: 'yaw', yaw: yaw0 } });
    for (let i = 0; i < 1500; i++) sim.tick();
    const dirs = [0, 45, 90, 135, 180, -135, -90, -37, 253];
    const rows: Record<string, unknown>[] = [];
    let maxTrack = 0;
    for (const d of dirs) {
      const intent: MotionIntent = { kind: 'move', direction: (d * Math.PI) / 180, frame: 'local', speed: 1, heading: { mode: 'hold' } };
      sim.setManualIntent(intent);
      const errs: number[] = [];
      let p0 = sim.root.measuredPose();
      for (let i = 0; i < 1500; i++) {
        expect(sim.tick()).toBe(true);
        const o = sim.motion.output!;
        const m = sim.root.measuredPose();
        maxTrack = Math.max(maxTrack, Math.hypot(o.pose.x - m.x, o.pose.y - m.y));
        if (i === 700) p0 = m; // a regime: transizione dalla direzione precedente esclusa (vmax/amax ≈ 0,33 s)
        const v = qv();
        // Direzione misurata (velocità del bacino nel solver) rispetto a quella richiesta nel mondo, a regime
        // e fuori dalle fasi di presa (in cui la politica `hold` impone l'arresto).
        if (i > 700 && Math.hypot(o.twist.vx, o.twist.vy) > 0.95 && Math.hypot(v.vx, v.vy) > 0.5) {
          errs.push(Math.abs(wrapAngle(Math.atan2(v.vy, v.vx) - (intent.direction + m.yaw))));
        }
      }
      const p1 = sim.root.measuredPose();
      rows.push({
        directionLocalDeg: d,
        steadyDisplacementM: Math.hypot(p1.x - p0.x, p1.y - p0.y),
        displacementDirLocalDeg: deg(wrapAngle(Math.atan2(p1.y - p0.y, p1.x - p0.x) - p1.yaw)),
        yawChangeRad: p1.yaw - p0.yaw,
        directionErrorDeg: stat(errs.map(deg)),
      });
    }
    // Rotazione: da yaw0 a -2,6 rad lungo il percorso breve (attraverso ±π), poi sguardo nella direzione di marcia.
    sim.setManualIntent({ kind: 'stop', heading: { mode: 'yaw', yaw: -2.6 } });
    let maxYawRate = 0;
    const yawStart = sim.root.measuredPose().yaw;
    for (let i = 0; i < 2500; i++) {
      sim.tick();
      maxYawRate = Math.max(maxYawRate, Math.abs(qv().wz));
    }
    const yawEnd = sim.root.measuredPose().yaw;
    out.manual = {
      yawDuringTranslationRad: yaw0,
      speedMs: 1,
      limits: sim.config.locomotion.manual,
      directions: rows,
      maxTrackingErrorM: maxTrack,
      rotation: {
        fromRad: yawStart,
        toRad: yawEnd,
        requestedRad: -2.6,
        finalErrorRad: wrapAngle(yawEnd - -2.6),
        turnedRad: yawEnd - yawStart,
        maxYawRateRadS: maxYawRate,
      },
      losses: sim.status().losses,
      finalState: sim.state,
      nonFinite: e.findNonFinite(),
    };
    sim.dispose();
  }

  // --- B) Palleggio automatico con yaw non nullo ------------------------------------------------
  const yawRuns: Record<string, unknown>[] = [];
  for (const yaw of [2.0, -2.8]) {
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
    sim.start();
    sim.setLocomotionMode('manual');
    sim.setManualIntent({ kind: 'stop', heading: { mode: 'yaw', yaw } });
    for (let i = 0; i < 4000; i++) sim.tick();
    sim.setLocomotionMode('auto');
    // Il primo volo dopo il cambio di modalità può essere già irraggiungibile: si misura dopo 5 s.
    for (let i = 0; i < 5000; i++) sim.tick();
    const l0 = sim.status().losses;
    const c0 = sim.telemetry.cycles.size;
    for (let i = 0; i < 40000; i++) expect(sim.tick()).toBe(true);
    const cycles = sim.telemetry.cycles.toArray().slice(c0);
    yawRuns.push({
      yawRad: sim.root.measuredPose().yaw,
      seconds: 40,
      cycles: cycles.length,
      losses: sim.status().losses - l0,
      catchOffsetFromIdealPointM: stat(cycles.map((c) => c.horizontalError)),
      apexError: stat(cycles.map((c) => c.apexError)),
      bodyTravelPerFlightM: stat(cycles.map((c) => c.bodyTravel)),
    });
    expect(sim.status().losses - l0).toBe(0);
    expect(cycles.every((c) => c.horizontalError <= 0.1)).toBe(true);
    sim.dispose();
  }
  out.autoWithYaw = yawRuns;

  // --- C) Recupero: quattro rilanci irraggiungibili in 60 s ---------------------------------------
  {
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
    const e = sim.engine;
    const forceAt = [5, 20, 35, 50];
    const losses: Record<string, number>[] = [];
    let cur: Record<string, number> | null = null;
    let lastRecovery: string | null = null;
    let lastGen = 1;
    let maxBodyDistance = 0;
    // Palle perse seguite fino alla fine: prima come pallone attivo (`recover`), poi nel deposito.
    const r = sim.config.ball.radius;
    type Follow = { generation: number; onFloor: boolean; touchdowns: number; prevVz: number; firstVin?: number; firstVout?: number; maxBounceZ: number; lostXY: { x: number; y: number } };
    const followed: Follow[] = [];
    const lostState = (f: Follow) => {
      if (sim.ballGeneration === f.generation) return { position: e.ballPosition(), velocity: e.ballVelocity() };
      return e.groundBalls().find((b) => b.generation === f.generation) ?? null;
    };
    sim.start();
    for (let i = 0; i < 60000; i++) {
      if (forceAt.length && e.time >= forceAt[0]) {
        sim.forceUnreachable(1);
        forceAt.shift();
      }
      expect(sim.tick()).toBe(true);
      const rp = recoveryPhase(sim.actor.getSnapshot().value);
      if (rp === 'dropping' && lastRecovery !== 'dropping') {
        cur = { lostAt: e.time, lostZ: e.ballPosition().z };
        const p0 = e.ballPosition();
        followed.push({ generation: sim.ballGeneration, onFloor: false, touchdowns: 0, prevVz: e.ballVelocity().z, maxBounceZ: 0, lostXY: { x: p0.x, y: p0.y } });
      }
      for (const f of followed) {
        const b = lostState(f);
        if (!b) continue;
        const on = b.position.z < r + 0.002;
        if (on && !f.onFloor) {
          f.touchdowns++;
          if (f.firstVin === undefined) f.firstVin = f.prevVz;
        }
        if (!on && f.onFloor && f.firstVout === undefined) f.firstVout = b.velocity.z;
        if (f.touchdowns > 0) f.maxBounceZ = Math.max(f.maxBounceZ, b.position.z);
        f.onFloor = on;
        f.prevVz = b.velocity.z;
      }
      if (rp === 'grounded' && lastRecovery !== 'grounded' && cur) {
        cur.groundedAt = e.time;
        cur.groundedZ = e.ballPosition().z;
      }
      if (sim.ballGeneration !== lastGen && cur) {
        cur.respawnedAt = e.time;
        cur.respawnZ = e.ballPosition().z;
        cur.generation = sim.ballGeneration;
        lastGen = sim.ballGeneration;
      }
      // Primo contatto reale mani-pallone con la nuova palla (presa attivata dal contatto).
      if (cur && cur.respawnedAt && !cur.firstCatchAt && sim.phase === 'contact') {
        cur.firstCatchAt = e.time;
        losses.push(cur);
        cur = null;
      }
      lastRecovery = rp;
      const p = sim.root.measuredPose();
      maxBodyDistance = Math.max(maxBodyDistance, Math.hypot(p.x, p.y));
    }
    const st = sim.status();
    const cycles = sim.telemetry.cycles.toArray();
    // Ogni nuova palla viene poi rilanciata con successo (ciclo chiuso, non perso, della sua generazione).
    const resumedGenerations = [2, 3, 4, 5].filter((g) => cycles.some((c) => c.generation === g && !c.lost));
    out.recovery = {
      resumedGenerations,
      seconds: 60,
      forcedSpeedMs: sim.config.palleggio.params.drift.forcedSpeed,
      seeds: { target: sim.config.palleggio.params.target.seed, drift: sim.config.palleggio.params.drift.seed },
      losses: st.losses,
      respawns: st.respawns,
      lossCounts: sim.lossCounts,
      finalGeneration: st.ballGeneration,
      finalState: sim.state,
      fault: st.fault,
      simulatedTime: e.time,
      cyclesTotal: cycles.length,
      cyclesLost: cycles.filter((c) => c.lost).length,
      lostBallForceViolations: sim.lostBallForceViolations,
      flightAssistViolations: sim.flightAssistViolations,
      maxBodyDistanceFromOriginM: maxBodyDistance,
      events: losses.map((l) => ({
        ...l,
        fallS: l.groundedAt - l.lostAt,
        groundToRespawnS: l.respawnedAt - l.groundedAt,
        respawnToCatchS: l.firstCatchAt - l.respawnedAt,
      })),
      // La palla persa resta nel mondo: rimbalzi, rotolamento e posizione finale (dopo 60 s).
      groundBalls: followed.map((f) => {
        const b = e.groundBalls().find((g) => g.generation === f.generation)!;
        return {
          generation: f.generation,
          firstBounceRestitution: -(f.firstVout ?? NaN) / (f.firstVin ?? NaN),
          firstImpactSpeedMs: Math.abs(f.firstVin ?? NaN),
          touchdowns: f.touchdowns,
          maxBounceHeightM: f.maxBounceZ - r,
          finalDistanceFromLossM: Math.hypot(b.position.x - f.lostXY.x, b.position.y - f.lostXY.y),
          finalPosition: b.position,
          finalSpeedMs: Math.hypot(b.velocity.x, b.velocity.y, b.velocity.z),
        };
      }),
      ballEvents: sim.telemetry.ballEvents.toArray(),
    };
    expect(st.losses).toBe(4);
    expect(st.groundBalls).toBe(4);
    for (const g of (out.recovery as { groundBalls: { firstBounceRestitution: number; touchdowns: number }[] }).groundBalls) {
      expect(g.firstBounceRestitution).toBeGreaterThan(0.65);
      expect(g.firstBounceRestitution).toBeLessThan(0.85);
      expect(g.touchdowns).toBeGreaterThanOrEqual(3);
    }
    expect(st.respawns).toBe(4);
    expect(losses).toHaveLength(4);
    expect(resumedGenerations).toEqual([2, 3, 4, 5]);
    expect(sim.lostBallForceViolations).toBe(0);
    sim.dispose();
  }

  mkdirSync(new URL('../validation/', import.meta.url), { recursive: true });
  writeFileSync(new URL('../validation/locomotion.json', import.meta.url), JSON.stringify(out, null, 2));
  console.log(JSON.stringify({ manual: out.manual, autoWithYaw: out.autoWithYaw, recovery: { ...(out.recovery as object), ballEvents: undefined } }, null, 2));
}, 900000);
