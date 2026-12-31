import { readFileSync } from 'node:fs';
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import loadMujoco, { type MainModule } from '@mujoco/mujoco';
import { MatchSimulation, type MatchOptions } from '../src/sim/matchSimulation';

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

describe.each([
  [1, 1],
  [2, 2],
  [3, 3],
  [1, 4],
  [6, 6],
])('partita %i contro %i', (sideA, sideB) => {
  let sim: MatchSimulation;
  let strikes = 0;
  beforeAll(() => {
    sim = create({ sideA, sideB });
    const engine = sim.engine;
    const strike = engine.strikeBall.bind(engine);
    engine.strikeBall = (v, platforms) => {
      strikes++;
      strike(v, platforms);
    };
    strikes = 0;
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

  it('il pallone non è mai comandato dopo il lancio: l’uscita di ogni colpo viene dall’urto', () => {
    // Una velocità imposta per ogni nuovo lancio (più l'eventuale sblocco di un pallone fermo in alto).
    expect(strikes).toBeLessThanOrEqual(sim.rally - 1 + 1);
    expect(sim.assistedImpacts).toBe(0);
    expect(sim.engine.gripActive).toBe(false);
  });

  it('oltre tre tocchi o due consecutivi dello stesso uomo sono fallo', () => {
    sim.hits.forEach((h, i) => {
      expect(h.side).toBe(sim.sideOf(h.player));
      const before = sim.hits[i - 1];
      const fault = before && before.rally === h.rally && before.player === h.player ? 'doubleTouch' : h.touch > 3 ? 'fourTouches' : null;
      if (fault) expect(sim.points.find((q) => q.rally === h.rally)?.reason).toBe(fault);
    });
  });

  it('le alzate di palleggio sono parabole alte', () => {
    const apex = sim.hits
      .filter((h) => h.touch === 2 && h.kind === 'palleggio')
      .map((h) => h.from.z + Math.max(0, h.velocity.z) ** 2 / (2 * G))
      .sort((a, b) => a - b);
    if (Math.max(sideA, sideB) === 1) return expect(apex).toHaveLength(0);
    if (apex.length < 3) return;
    expect(apex[apex.length >> 1]).toBeGreaterThan(4.3);
    expect(apex[apex.length >> 1]).toBeLessThan(6.5);
  });

  it('la schiacciata colpisce attorno a 3,5 m', () => {
    for (const h of sim.hits.filter((x) => x.kind === 'spike')) {
      expect(h.from.z).toBeGreaterThan(3.1);
      expect(h.from.z).toBeLessThan(3.9);
    }
  });
});

describe('schiacciata', () => {
  it('in più partite si attacca in salto col palmo', () => {
    let spikes = 0;
    for (const seed of [1, 2, 3, 4]) {
      const sim = create({ sideA: 3, sideB: 3, seed });
      run(sim, 30);
      spikes += sim.hits.filter((h) => h.kind === 'spike').length;
      sim.dispose();
    }
    expect(spikes).toBeGreaterThan(0);
  }, 400_000);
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

  it('dopo il punto i due schieramenti tornano ai posti e parte un nuovo lancio', () => {
    const sim = create({ sideA: 3, sideB: 3 });
    for (let i = 0; i < 90_000 && sim.rally < 3; i++) sim.tick();
    expect(sim.rally).toBe(3);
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
