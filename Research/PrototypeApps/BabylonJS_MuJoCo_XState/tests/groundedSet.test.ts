import { describe, expect, it, beforeAll } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { absorbProfile } from '../src/controller/jump';
import { PALLEGGIO, palleggioJump, palleggioPiediATerra } from '../src/fundamentals/palleggio';
import { Simulation } from '../src/sim/simulation';
import { loadSolver, MODEL_XML, PALLEGGIO_ONLY } from './helpers';

const g = 9.81;
const grounded = palleggioPiediATerra();

describe('palleggio con i piedi a terra', () => {
  let mj: MainModule;
  beforeAll(async () => {
    mj = await loadSolver();
  });

  it('piegata contenuta ed estensione, senza stacco e senza salti di riferimento', () => {
    const { lead, enabled, contactLift } = palleggioJump(grounded, g);
    const depth = grounded.params.jump.absorbDepth;
    expect(enabled).toBe(false);
    expect(lead).toBeCloseTo(palleggioJump(PALLEGGIO, g).lead, 9);
    expect(contactLift).toBeLessThan(0);
    expect(contactLift).toBeGreaterThanOrEqual(-depth);
    let prev = 0;
    for (let t = 0; t <= 1; t += 0.001) {
      const p = absorbProfile(t, grounded, lead);
      expect(p.lift).toBeLessThanOrEqual(1e-12);
      expect(p.lift).toBeGreaterThanOrEqual(-depth - 1e-12);
      expect(Math.abs(p.lift - prev)).toBeLessThan(0.002);
      expect(p.stage).not.toBe('air');
      prev = p.lift;
    }
    expect(prev).toBeCloseTo(0, 9);
  });

  it('nel solver circa metà dei palleggi è a terra, con i piedi appoggiati e senza palle perse', () => {
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY, undefined, { players: 2 });
    sim.start();
    const contacts: { grounded: boolean; feet: string; airborne: boolean; z: number }[] = [];
    let before = sim.players.map((p) => p.phase);
    for (let k = 0; k < 60000; k++) {
      sim.tick();
      sim.players.forEach((p, i) => {
        if (p.phase !== 'contact' || before[i] === 'contact') return;
        contacts.push({
          grounded: p.controller.gesture.phases.load.body.legs === 'absorb',
          feet: p.feet,
          airborne: p.controller.airborne,
          z: sim.engine.ballPosition().z,
        });
      });
      before = sim.players.map((p) => p.phase);
    }
    const low = contacts.filter((c) => c.grounded);
    const high = contacts.filter((c) => !c.grounded);
    expect(contacts.length).toBeGreaterThan(30);
    expect(low.length / contacts.length).toBeGreaterThan(0.3);
    expect(low.length / contacts.length).toBeLessThan(0.7);
    for (const c of low) {
      expect(c.airborne).toBe(false);
      expect(c.feet).not.toBe('none');
    }
    for (const c of high) expect(c.airborne).toBe(true);
    const mean = (a: typeof contacts) => a.reduce((s, c) => s + c.z, 0) / a.length;
    expect(mean(high) - mean(low)).toBeGreaterThan(0.1);
    expect(sim.status().losses).toBe(0);
    sim.dispose();
  });
});
