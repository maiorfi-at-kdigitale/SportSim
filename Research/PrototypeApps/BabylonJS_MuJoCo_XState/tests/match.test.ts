import { readFileSync } from 'node:fs';
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import loadMujoco, { type MainModule } from '@mujoco/mujoco';
import { spikeLeads } from '../src/controller/spike';
import { SPIKE } from '../src/fundamentals/spike';
import { MatchSimulation, type MatchOptions } from '../src/sim/matchSimulation';
import { HIT_DEPTH, SET_APEX, SET_LIMIT_Y } from '../src/sim/volley/tactics';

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

  it('nessuna violazione delle assistenze fuori dal gesto: sono quelle dell’allenamento', () => {
    expect(sim.flightAssistViolations).toBe(0);
    expect(sim.lostBallForceViolations).toBe(0);
    expect(sim.exclusivityViolations).toBe(0);
    expect(sim.gripRefusals).toBe(0);
  });

  it('oltre tre tocchi o due consecutivi dello stesso uomo sono fallo', () => {
    sim.hits.forEach((h, i) => {
      expect(h.side).toBe(sim.sideOf(h.player));
      const before = sim.hits[i - 1];
      const fault = before && before.rally === h.rally && before.player === h.player ? 'doubleTouch' : h.touch > 3 ? 'fourTouches' : null;
      if (fault) expect(sim.points.find((q) => q.rally === h.rally)?.reason).toBe(fault);
    });
  });

  it('le alzate decise seguono la chiamata, nel campo di chi schiaccia', () => {
    for (const set of sim.setPlans) {
      expect(set.apex.z).toBeLessThanOrEqual(SET_APEX.slow + 1e-9);
      expect(Math.sign(set.apex.x)).toBe(set.side === 0 ? -1 : 1);
      expect(Math.abs(set.contact.y)).toBeLessThanOrEqual(SET_LIMIT_Y + 1e-9);
      expect(set.side).toBe(sim.sideOf(set.attacker));
    }
    if (Math.max(sideA, sideB) === 1) expect(sim.setPlans).toHaveLength(0);
  });
});

describe('orientamento in partita', () => {
  it('solo l’alzatore volta le spalle alla rete, e solo col pallone nella propria metà campo', () => {
    const sim = create({ sideA: 3, sideB: 3, seed: 2 });
    const setters = [1, 4];
    const wrong: { t: number; player: number; off: number }[] = [];
    let turned = 0;
    let sinceCross = 0;
    let ballSide = 0;
    for (let i = 0; i < 30_000; i++) {
      if (!sim.tick()) break;
      const ball = sim.engine.ballPosition();
      const side = ball.x < 0 ? 0 : 1;
      sinceCross = side === ballSide ? sinceCross + 1 : 0;
      ballSide = side;
      if (i % 100) continue;
      sim.players.forEach((pl) => {
        const own = sim.sideOf(pl.id);
        const back = -Math.cos(pl.root.measuredPose().yaw - (own === 0 ? 0 : Math.PI));
        const setter = setters.includes(pl.id);
        if (setter && own === side && back > 0.9) turned++;
        // Dopo il cambio di campo l'alzatore ha il tempo di voltarsi.
        const allowed = setter && (own === side || sinceCross < 1500);
        if (!allowed && back > 0.35) wrong.push({ t: i, player: pl.id, off: back });
      });
    }
    sim.dispose();
    expect(turned).toBeGreaterThan(0);
    expect(wrong).toEqual([]);
  }, 400_000);
});

describe('fondamentali come in allenamento', () => {
  let sim: MatchSimulation;
  const log: { player: number; from: string; to: string; lead: number }[] = [];
  const releases: { planned: number; real: number }[] = [];
  /** Spostamento di ogni compagno dello schiacciatore mentre l'attacco è in corso. */
  const drift: number[] = [];
  let spikes = 0;
  let sets = 0;
  /** Distanza dalla rete da cui parte ogni schiacciata e da cui stacca chi attacca una pipe. */
  const hitDepth = { R: [] as number[], P: [] as number[] };
  const pipeTakeoffs: number[] = [];
  beforeAll(() => {
    for (const seed of [1, 2, 3, 4]) {
      sim = create({ sideA: 3, sideB: 3, seed });
      const phases = sim.players.map((p) => p.phase);
      let seen = 0;
      const pending: { rally: number; apex: number; side: number }[] = [];
      const from = new Map<number, { x: number; y: number }>();
      let row: 'R' | 'P' = 'R';
      let hits = 0;
      let flying: number | null = null;
      for (let i = 0; i < 40_000; i++) {
        sim.tick();
        const spiker = (sim as unknown as { attack: { spiker: number } | null }).attack?.spiker;
        for (const p of sim.players) {
          const held = (sim as unknown as { held: Map<number, { x: number; y: number }> }).held.get(p.id);
          if (spiker === undefined || sim.sideOf(p.id) !== sim.sideOf(spiker) || !held) from.delete(p.id);
          else if (sim.actions.get(p.id)?.kind === 'cover') from.set(p.id, held);
          const at = from.get(p.id);
          if (at) drift.push(Math.hypot(p.motion.reference.x - at.x, p.motion.reference.y - at.y));
        }
        const attack = (sim as unknown as { attack: { spiker: number; plan: { time: number } } | null }).attack;
        sim.players.forEach((p, k) => {
          if (p.phase !== phases[k]) {
            if (attack?.spiker === p.id) log.push({ player: p.id, from: phases[k]!, to: p.phase!, lead: attack.plan.time - sim.engine.time });
            phases[k] = p.phase;
          }
        });
        while (seen < sim.setPlans.length) {
          const s = sim.setPlans[seen++];
          pending.push({ rally: s.rally, apex: s.apex.z, side: s.side });
          row = s.call.row;
        }
        const jumper = spiker === undefined ? undefined : sim.players[spiker - 1];
        if (jumper?.controller.airborne && flying !== jumper.id) {
          flying = jumper.id;
          if (row === 'P') pipeTakeoffs.push(Math.abs(jumper.motion.reference.x));
        } else if (!jumper?.controller.airborne) flying = null;
        while (hits < sim.hits.length) {
          const h = sim.hits[hits++];
          if (h.kind === 'spike') hitDepth[row].push(Math.abs(h.from.x));
        }
        const hit = sim.hits.at(-1);
        if (pending.length && hit?.touch === 2 && hit.rally === pending[0].rally && !(sim as unknown as { handling: unknown }).handling) {
          const v = sim.engine.ballVelocity();
          releases.push({ planned: pending.shift()!.apex, real: sim.engine.ballPosition().z + Math.max(0, v.z) ** 2 / (2 * G) });
        }
      }
      spikes += sim.hits.filter((h) => h.kind === 'spike').length;
      sets += sim.setPlans.length;
      sim.dispose();
    }
  }, 600_000);

  it('la rincorsa parte e stacca con gli anticipi sull’impatto dell’allenamento', () => {
    const leads = spikeLeads(SPIKE);
    const of = (to: string) => log.filter((x) => x.to === to).map((x) => x.lead);
    expect(of('approach').length).toBeGreaterThan(5);
    for (const lead of of('approach')) expect(lead).toBeLessThanOrEqual(leads.approach + 0.05);
    for (const lead of of('takeoff')) expect(Math.abs(lead - leads.takeoff)).toBeLessThan(0.1);
  });

  it('l’alzata esce con l’apice chiamato', () => {
    expect(releases.length).toBeGreaterThan(5);
    const error = releases.map((r) => Math.abs(r.real - r.planned)).sort((a, b) => a - b);
    expect(error[error.length >> 1]).toBeLessThan(0.3);
  });

  it('le schiacciate partono a circa 0,5 m dalla rete sotto rete e 2 m in pipe, con stacco dietro i 3 m', () => {
    const median = (a: number[]) => [...a].sort((x, y) => x - y)[a.length >> 1];
    // Poche pipe per prova: qui si controlla l'intervallo estratto (la media è verificata sull'estrazione).
    for (const row of ['R', 'P'] as const) {
      expect(median(hitDepth[row])).toBeGreaterThan(HIT_DEPTH[row].min - 0.15);
      expect(median(hitDepth[row])).toBeLessThan(HIT_DEPTH[row].max + 0.15);
    }
    expect(pipeTakeoffs.length).toBeGreaterThan(0);
    expect(median(pipeTakeoffs)).toBeGreaterThan(3);
  });

  it('i compagni dello schiacciatore restano dove sono', () => {
    expect(drift.length).toBeGreaterThan(100);
    drift.sort((a, b) => a - b);
    expect(drift[Math.floor(drift.length * 0.9)]).toBeLessThan(0.5);
  });

  it('la maggior parte delle alzate diventa una schiacciata, colpita', () => {
    expect(spikes).toBeGreaterThan(0.5 * sets);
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
