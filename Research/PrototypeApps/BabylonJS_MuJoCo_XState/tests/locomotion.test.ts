import { beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { loadSolver, MODEL_XML, PALLEGGIO_ONLY } from './helpers';
import { Simulation } from '../src/sim/simulation';
import { isFreePhase } from '../src/machine/simMachine';
import { bodyPointToWorld, wrapAngle, type MotionIntent } from '../src/locomotion/planarMotion';

let mj: MainModule;
beforeAll(async () => {
  mj = await loadSolver();
});

/** Avanza `seconds` di tempo simulato verificando che la simulazione resti in esecuzione. */
function run(sim: Simulation, seconds: number, each?: () => void): void {
  const n = Math.round(seconds / sim.config.dt);
  for (let i = 0; i < n; i++) {
    expect(sim.tick()).toBe(true);
    each?.();
  }
}

const feetOnFloor = (sim: Simulation) =>
  (['piede_sx', 'piede_dx'] as const).filter((f) =>
    sim.lastContacts.some((c) => (c.bodyA === f && c.bodyB === 'world') || (c.bodyB === f && c.bodyA === 'world')),
  );

describe('locomozione con il solver reale (adattatore MuJoCo del root)', () => {
  it('traslazione e rotazione fisiche: il corpo nel solver segue il riferimento, geometrie e contatti si spostano', () => {
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
    const e = sim.engine;
    const head = e.bodyId('testa');
    sim.start();
    sim.setLocomotionMode('manual');
    // 1) Rotazione a yaw 0,8 rad sul posto (percorso breve), poi avanti nel riferimento locale.
    sim.setManualIntent({ kind: 'stop', heading: { mode: 'yaw', yaw: 0.8 } });
    run(sim, 1.5);
    expect(wrapAngle(sim.root.measuredPose().yaw - 0.8)).toBeCloseTo(0, 2);
    // L'asse +X della testa (sguardo) ruota con il corpo: rotazione reale delle geometrie nel solver.
    const R = e.bodyRotation(head);
    expect(wrapAngle(Math.atan2(R[3], R[0]) - 0.8)).toBeCloseTo(0, 1);
    const p0 = sim.root.measuredPose();
    const h0 = e.bodyPosition(head);
    const forward: MotionIntent = { kind: 'move', direction: 0, frame: 'local', speed: 1.2, heading: { mode: 'hold' } };
    sim.setManualIntent(forward);
    let maxErr = 0;
    const stanceSides = new Set<string>();
    run(sim, 2, () => {
      const o = sim.motion.output!;
      const m = sim.root.measuredPose();
      maxErr = Math.max(maxErr, Math.hypot(o.pose.x - m.x, o.pose.y - m.y));
      for (const f of feetOnFloor(sim)) stanceSides.add(f);
    });
    const p1 = sim.root.measuredPose();
    const d = Math.hypot(p1.x - p0.x, p1.y - p0.y);
    // Il moto (interrotto solo dalle fasi di presa, in cui la politica impone l'arresto) è nella
    // direzione locale «avanti» con yaw 0,8: nessun teletrasporto, inseguimento entro pochi cm.
    expect(d).toBeGreaterThan(0.8);
    expect(wrapAngle(Math.atan2(p1.y - p0.y, p1.x - p0.x) - 0.8)).toBeCloseTo(0, 1);
    expect(maxErr).toBeLessThan(0.05);
    // La testa (geometria del solver) si è spostata con il corpo; i piedi hanno toccato il suolo.
    expect(Math.hypot(e.bodyPosition(head).x - h0.x, e.bodyPosition(head).y - h0.y)).toBeGreaterThan(0.8);
    expect([...stanceSides].sort()).toEqual(['piede_dx', 'piede_sx']);
    // Il punto ideale di ricezione è l'offset nel riferimento del corpo portato nel mondo con la posa
    // misurata all'inizio del tick (il passo successivo sposta il corpo di v·dt ≈ 1 mm).
    const ideal = bodyPointToWorld(sim.root.measuredPose(), sim.idealOffset);
    expect(Math.hypot(sim.axis.x - ideal.x, sim.axis.y - ideal.y)).toBeLessThan(0.003);
    expect(Math.hypot(ideal.x - p1.x, ideal.y - p1.y)).toBeCloseTo(Math.hypot(sim.idealOffset.x, sim.idealOffset.y), 9);
    // Aggiornamento del moto una sola volta per tick fisso.
    expect(sim.motion.output!.tick).toBe(e.tick - 1);
    expect(sim.state).toBe('running');
    expect(e.findNonFinite()).toBeNull();
    sim.dispose();
  });

  it('palleggio automatico: deriva casuale reale, inseguimento, contatto mani-pallone, nessuna assistenza in volo', () => {
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
    const e = sim.engine;
    const g = (e.model.opt.gravity as Float64Array)[2];
    let maxBallisticErr = 0;
    let flightTicks = 0;
    sim.start();
    run(sim, 20, () => {
      if (!isFreePhase(sim.phase)) return;
      flightTicks++;
      const f = e.ballExternalForce();
      expect(f.x || f.y || f.z || e.gripActive).toBeFalsy();
      if (!sim.lastContacts.some((c) => c.bodyA === 'pallone' || c.bodyB === 'pallone') && e.handBallClearance() > 0.02) {
        const a = e.qacc();
        const o = e.ballDofAdr;
        maxBallisticErr = Math.max(maxBallisticErr, Math.abs(a[o]), Math.abs(a[o + 1]), Math.abs(a[o + 2] - g));
      }
    });
    const cycles = sim.telemetry.cycles.toArray();
    expect(cycles.length).toBeGreaterThanOrEqual(10);
    expect(sim.status().losses).toBe(0);
    // Perturbazione orizzontale non nulla, applicata in presa (velocità di rilascio misurata ≈ estratta).
    const drifts = cycles.map((c) => Math.hypot(c.effectiveDrift.x, c.effectiveDrift.y));
    expect(Math.max(...drifts)).toBeGreaterThan(0.1);
    for (const c of cycles) {
      expect(Math.hypot(c.effectiveDrift.x - c.drift.x, c.effectiveDrift.y - c.drift.y)).toBeLessThan(0.05);
      // Ricezione con contatto reale e presa attivata dal contatto, vicino al punto ideale.
      expect(c.assisted).toBe(true);
      expect(c.horizontalError).toBeLessThan(0.1);
      expect(c.flightAssistTicks).toBe(0);
    }
    // Il corpo si è spostato davvero per inseguire il pallone.
    expect(Math.max(...cycles.map((c) => c.bodyTravel))).toBeGreaterThan(0.2);
    expect(flightTicks).toBeGreaterThan(10000);
    expect(maxBallisticErr).toBeLessThan(1e-6);
    expect(sim.flightAssistViolations).toBe(0);
    sim.dispose();
  });
});
