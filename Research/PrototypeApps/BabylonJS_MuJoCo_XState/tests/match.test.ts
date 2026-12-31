import { readFileSync } from 'node:fs';
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import loadMujoco, { type MainModule } from '@mujoco/mujoco';
import { MatchSimulation, type MatchOptions } from '../src/sim/matchSimulation';
import { COURT } from '../src/sim/court';

const xml = readFileSync(new URL('../src/model/athlete.xml', import.meta.url), 'utf8');
const G = 9.81;
let mj: MainModule;

beforeAll(async () => {
  mj = await loadMujoco();
});

const create = (options: MatchOptions) => {
  const sim = new MatchSimulation(mj, xml, undefined, undefined, options);
  sim.start();
  return sim;
};
const run = (sim: MatchSimulation, seconds: number) => {
  for (let i = 0; i < seconds * 1000; i++) if (!sim.tick()) break;
};

/** Sequenze di colpi consecutivi nella stessa metà campo, scambio per scambio. */
function possessions(sim: MatchSimulation) {
  const out: (typeof sim.hits)[] = [];
  for (const h of sim.hits) {
    const last = out.at(-1);
    if (last && last[0].rally === h.rally && last[0].side === h.side && h.touch > last.at(-1)!.touch) last.push(h);
    else out.push([h]);
  }
  return out;
}

describe.each([
  [1, 1],
  [2, 2],
  [3, 3],
  [1, 4],
  [6, 6],
])('partita %i contro %i', (sideA, sideB) => {
  let sim: MatchSimulation;
  beforeAll(() => {
    sim = create({ sideA, sideB });
    run(sim, 40);
  }, 400_000);
  afterAll(() => sim.dispose());

  it('scambi fra le due metà campo senza divergenze', () => {
    expect(sim.state).toBe('running');
    expect(sim.sidePlayers).toEqual([sideA, sideB]);
    expect(sim.rally).toBeGreaterThan(2);
    expect(new Set(sim.hits.map((h) => h.side))).toEqual(new Set([0, 1]));
    expect(sim.score[0] + sim.score[1]).toBeGreaterThan(0);
  });

  it('al massimo tre tocchi per possesso e mai due consecutivi dello stesso uomo', () => {
    for (const h of sim.hits) {
      expect(h.touch).toBeGreaterThanOrEqual(1);
      expect(h.touch).toBeLessThanOrEqual(3);
      expect(h.side).toBe(sim.sideOf(h.player));
    }
    sim.hits.forEach((h, i) => {
      const before = sim.hits[i - 1];
      if (before && before.rally === h.rally) expect(h.player).not.toBe(before.player);
    });
    const sizes = [sideA, sideB];
    for (const p of possessions(sim)) if (sizes[p[0].side] === 1) expect(p).toHaveLength(1);
  });

  it('le alzate hanno l’apice fra 3 e 4 m nella propria metà campo', () => {
    const sets = sim.hits.filter((h) => h.touch === 2);
    if (Math.max(sideA, sideB) === 1) return expect(sets).toHaveLength(0);
    expect(sets.length).toBeGreaterThan(0);
    for (const h of sets) {
      if (sim.sidePlayers[h.side] === 1) continue;
      const t = h.velocity.z / G;
      expect(h.from.z + (h.velocity.z * h.velocity.z) / (2 * G)).toBeCloseTo(Math.max(h.from.z + 0.05, h.from.z + (G * t * t) / 2), 6);
      const apex = h.from.z + (G * t * t) / 2;
      expect(apex).toBeGreaterThanOrEqual(3 - 1e-6);
      expect(apex).toBeLessThanOrEqual(4 + 1e-6);
      const x = h.from.x + h.velocity.x * t;
      expect(x * (h.side === 0 ? -1 : 1)).toBeGreaterThan(0);
      expect(Math.abs(x)).toBeLessThanOrEqual(4 + 1e-6);
      expect(Math.abs(h.from.y + h.velocity.y * t)).toBeLessThanOrEqual(COURT.halfWidth);
    }
  });

  it('si attacca in schiacciata quando la squadra ha almeno due uomini', () => {
    const spikes = sim.hits.filter((h) => h.kind === 'spike');
    if (Math.max(sideA, sideB) === 1) return expect(spikes).toHaveLength(0);
    expect(spikes.length).toBeGreaterThan(0);
    for (const h of spikes) expect(h.touch).toBe(3);
  });
});

describe('rete, antenne e configurazione', () => {
  it('normalizza uomini per lato, altezza e tensione', () => {
    const sim = create({ sideA: 0, sideB: 40, netHeightCm: 9999, netTension: 1 });
    expect(sim.sidePlayers).toEqual([1, 6]);
    expect(sim.matchStatus.netHeightCm).toBe(350);
    expect(sim.matchStatus.netTension).toBe(100);
    sim.setNet({ heightCm: '224' });
    expect(sim.matchStatus.netHeightCm).toBe(224);
    sim.setNet({ heightCm: 'abc' });
    expect(sim.matchStatus.netHeightCm).toBe(224);
    sim.dispose();
    const def = create({});
    expect(def.sidePlayers).toEqual([3, 3]);
    expect(def.matchStatus.netHeightCm).toBe(240);
    def.dispose();
  });

  it('il pallone contro la rete torna indietro', () => {
    const sim = create({ sideA: 1, sideB: 1 });
    sim.tick();
    sim.engine.qpos().set([-1.5, 1, 2], sim.engine.ballQposAdr);
    sim.engine.strikeBall({ x: 9, y: 0, z: 2 });
    let deflection = 0;
    for (let i = 0; i < 600; i++) {
      sim.tick();
      deflection = Math.max(deflection, sim.net.maxDeflection());
    }
    expect(sim.netTouches).toBeGreaterThan(0);
    expect(deflection).toBeGreaterThan(0.02);
    expect(sim.engine.ballPosition().x).toBeLessThan(0);
    sim.dispose();
  });

  it('il tocco dell’antenna chiude lo scambio come una palla fuori', () => {
    const sim = create({ sideA: 1, sideB: 1 });
    sim.tick();
    sim.engine.qpos().set([-1, 4.5, 2.9], sim.engine.ballQposAdr);
    sim.engine.strikeBall({ x: 8, y: 0, z: 1 });
    for (let i = 0; i < 300; i++) sim.tick();
    expect(sim.points[0].reason).toBe('antenna');
    sim.dispose();
  });

  it('dopo il punto i due schieramenti si rifanno su un nuovo raggio fra 5 e 6 m e parte un nuovo lancio', () => {
    const sim = create({ sideA: 3, sideB: 3 });
    const radii = new Set<number>([sim.matchStatus.radius]);
    for (let i = 0; i < 60_000 && sim.rally < 3; i++) {
      sim.tick();
      radii.add(sim.matchStatus.radius);
    }
    expect(sim.rally).toBe(3);
    expect(radii.size).toBe(3);
    for (const r of radii) {
      expect(r).toBeGreaterThanOrEqual(5);
      expect(r).toBeLessThanOrEqual(6);
    }
    sim.reset();
    expect(sim.score).toEqual([0, 0]);
    expect(sim.rally).toBe(1);
    expect(sim.hits).toHaveLength(0);
    expect(sim.state).toBe('ready');
    sim.start();
    run(sim, 3);
    expect(sim.hits.length).toBeGreaterThan(0);
    sim.dispose();
  }, 120_000);
});
