import { beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import {
  drawHandedness,
  drawShot,
  gaussian,
  hittingHand,
  isStandingSpike,
  offCentre,
  pickSpikeTarget,
  relativeBearing,
  spikeContactPoint,
  spikeElevation,
  spikeFrame,
  spikeHandSpeed,
  spikeImpact,
  spikeSpeed,
  swingDuration,
} from '../src/controller/spike';
import { validateFundamental } from '../src/fundamentals/contract';
import { SPIKE } from '../src/fundamentals/spike';
import { DEFAULT_CONFIG } from '../src/model/config';
import { PhysicsEngine } from '../src/physics/engine';
import { mulberry32 } from '../src/sim/passing';
import { Simulation, type SpikeRecord } from '../src/sim/simulation';
import { balancedBagherProbability, DEFAULT_TECHNIQUE, setUpProbability, type TechniqueMode } from '../src/sim/technique';
import { loadSolver, MODEL_XML, withTechnique } from './helpers';

const DEG = Math.PI / 180;
const G = 9.81;
const KNEE = DEFAULT_CONFIG.athlete.touchdownKnee;
const shot = SPIKE.params.shot;
const mean = (x: number[]) => x.reduce((a, b) => a + b, 0) / x.length;
const sd = (x: number[]) => Math.sqrt(mean(x.map((v) => (v - mean(x)) ** 2)));

describe('schiacciata: geometria ed estrazioni', () => {
  it('lo storyboard rispetta il contratto comune, senza presa né assistenza', () => {
    expect(validateFundamental(SPIKE)).toEqual([]);
    expect(Object.isFrozen(SPIKE.params.poses.contact.hit)).toBe(true);
    for (const p of Object.values(SPIKE.phases)) expect(p.interaction).toEqual({ grip: false, assist: false, releaseOnSpeed: false });
  });

  it('il punto d\'impatto nominale sta fra 3,0 e 3,3 m, davanti al corpo dal lato del braccio che colpisce', () => {
    const c = spikeContactPoint(SPIKE, KNEE, G);
    expect(c.height).toBeGreaterThanOrEqual(3);
    expect(c.height).toBeLessThanOrEqual(3.3);
    expect(c.offset.x).toBeGreaterThan(0.2);
    expect(c.offset.y).toBeLessThan(0);
    const left = spikeContactPoint(SPIKE, KNEE, G, 'left');
    expect(left.height).toBeCloseTo(c.height, 9);
    expect(left.offset.x).toBeCloseTo(c.offset.x, 9);
    expect(left.offset.y).toBeCloseTo(-c.offset.y, 9);
  });

  it('l\'elevazione è il 30% in meno di quella precedente (1,57 m)', () => {
    expect((G * SPIKE.params.timing.airTime ** 2) / 8).toBeCloseTo(0.7 * ((G * 1.13 ** 2) / 8), 2);
  });

  it('il braccio libero si tende verso la palla e scende all\'addome mentre l\'altro colpisce', () => {
    const reach = spikeFrame(SPIKE, -0.26, 0.16, 20).guide;
    const hit = spikeFrame(SPIKE, 0, 0.16, 20).guide;
    expect(reach.flex).toBeGreaterThan(1.9);
    expect(reach.elbow).toBeLessThan(0.6);
    expect(hit.flex).toBeLessThan(1);
    expect(hit.elbow).toBeGreaterThan(1.5);
  });

  it('il braccio arriva sul pallone con una velocità della mano proporzionata a quella del pallone', () => {
    const speed = (v: number) => {
      const a = hittingHand(spikeFrame(SPIKE, -0.002, 0.15, v).hit);
      const b = hittingHand(spikeFrame(SPIKE, 0.002, 0.15, v).hit);
      return Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) / 0.004;
    };
    expect(spikeHandSpeed(27, SPIKE)).toBeCloseTo(20, 6);
    expect(speed(36)).toBeGreaterThan(speed(15));
    expect(speed(27)).toBeGreaterThan(13);
  });

  it('tre uomini creati su quattro sono destrorsi', () => {
    const rng = mulberry32(11);
    const right = Array.from({ length: 20000 }, () => drawHandedness(rng)).filter((h) => h === 'right').length;
    expect(right / 20000).toBeCloseTo(0.75, 2);
  });

  it('la velocità media va da 30 km/h (parallela) a 130 km/h (a −60°) e il braccio va di conseguenza', () => {
    expect(spikeSpeed(0, SPIKE) * 3.6).toBeCloseTo(30, 6);
    expect(spikeSpeed(-60 * DEG, SPIKE) * 3.6).toBeCloseTo(130, 6);
    expect(spikeSpeed(-30 * DEG, SPIKE) * 3.6).toBeCloseTo(80, 6);
    expect(swingDuration(spikeSpeed(-60 * DEG, SPIKE), SPIKE)).toBeLessThan(swingDuration(spikeSpeed(0, SPIKE), SPIKE));
  });

  it('l\'angolo nominale porta la palla alla quota di ricezione del bersaglio', () => {
    for (const d of [3, 5, 7]) {
      const el = spikeElevation(3.55, d, G, SPIKE);
      expect(el).toBeLessThanOrEqual(0);
      expect(el).toBeGreaterThanOrEqual(-60 * DEG);
      if (el < -0.01 && el > -59 * DEG) {
        const h = 3.55 + d * Math.tan(el) - (G * d * d) / (2 * spikeSpeed(el, SPIKE) ** 2 * Math.cos(el) ** 2);
        expect(h).toBeCloseTo(shot.receiveHeight, 3);
      }
    }
  });

  it('gaussiana: media 0, σ 1, mai oltre 3σ', () => {
    const rng = mulberry32(1);
    const x = Array.from({ length: 20000 }, () => gaussian(rng));
    expect(mean(x)).toBeCloseTo(0, 1);
    expect(sd(x)).toBeGreaterThan(0.95);
    expect(sd(x)).toBeLessThan(1.02);
    expect(Math.max(...x.map(Math.abs))).toBeLessThanOrEqual(3);
  });

  it('colpo senza bersaglio: angolo orizzontale σ 15° entro ±45°, direzione σ 10°, velocità σ 10 km/h', () => {
    const rng = mulberry32(2);
    const from = { x: 0, y: 0, z: 3.55 };
    const shots = Array.from({ length: 8000 }, () => drawShot(from, 0, null, G, SPIKE, rng));
    const az = shots.map((s) => s.azimuth / DEG);
    expect(Math.abs(mean(az))).toBeLessThan(0.6);
    expect(sd(az)).toBeGreaterThan(14);
    expect(sd(az)).toBeLessThan(15.5);
    expect(Math.max(...az.map(Math.abs))).toBeLessThanOrEqual(45);
    const nominal = spikeElevation(3.55, 5, G, SPIKE);
    const el = shots.map((s) => s.elevation);
    expect(el.every((e) => e <= 0 && e >= -60 * DEG)).toBe(true);
    // Lontano dai limiti la dispersione della direzione verticale è quella richiesta.
    if (nominal < -20 * DEG && nominal > -40 * DEG) expect(sd(el) / DEG).toBeCloseTo(10, 0);
    const residual = shots.map((s) => (s.speed - spikeSpeed(s.elevation, SPIKE)) * 3.6);
    expect(Math.abs(mean(residual))).toBeLessThan(0.5);
    expect(sd(residual)).toBeGreaterThan(9.3);
    expect(sd(residual)).toBeLessThan(10.3);
  });

  it('il bersaglio è scelto solo entro ±60° dallo sguardo e il tiro punta verso di lui', () => {
    const from = { x: 0, y: 0 };
    const at = (deg: number, id: number) => ({ id, x: 5 * Math.cos(-deg * DEG), y: 5 * Math.sin(-deg * DEG) });
    const all = [at(-75, 1), at(-40, 2), at(30, 3), at(70, 4), at(180, 5)];
    const rng = mulberry32(3);
    const picked = new Set(Array.from({ length: 200 }, () => pickSpikeTarget(from, 0, all, SPIKE, rng)!.id));
    expect([...picked].sort()).toEqual([2, 3]);
    expect(pickSpikeTarget(from, 0, [at(90, 1)], SPIKE, rng)).toBeNull();
    expect(relativeBearing(from, 0, at(30, 3))).toBeCloseTo(30 * DEG, 9);
    const az = Array.from({ length: 4000 }, () => drawShot({ ...from, z: 3.55 }, 0, at(20, 1), G, SPIKE, rng).azimuth / DEG);
    expect(mean(az)).toBeGreaterThan(17);
    expect(mean(az)).toBeLessThan(21);
  });

  it('la palla decentrata rispetto alla mano devia dalla sua parte, a parità di velocità', () => {
    const plan = { planeYaw: 0, elevation: -0.4, speed: 20 };
    const right = offCentre({ x: 0, y: -0.05 }, { x: 0, y: 0 }, 0);
    expect(right).toBeCloseTo(0.05, 9);
    const centred = spikeImpact(plan, 0, SPIKE);
    const off = spikeImpact(plan, right, SPIKE);
    expect(centred.y).toBeCloseTo(0, 9);
    expect(off.y).toBeLessThan(0);
    expect(Math.hypot(off.x, off.y, off.z)).toBeCloseTo(20, 9);
    expect(off.z).toBeCloseTo(centred.z, 9);
  });

  it('la variante senza rincorsa richiede palla vicina e quasi verticale', () => {
    expect(isStandingSpike(0.2, 0.3, SPIKE)).toBe(true);
    expect(isStandingSpike(1.0, 0.3, SPIKE)).toBe(false);
    expect(isStandingSpike(0.2, 2.5, SPIKE)).toBe(false);
  });

  it('le quote di schiacciate e bagher correggono le probabilità verso 2 e 3 colpi su 10', () => {
    const c = (palleggio: number, bagher: number, schiacciata: number) => ({ palleggio, bagher, schiacciata });
    expect(setUpProbability(c(9, 3, 0), DEFAULT_TECHNIQUE)).toBeGreaterThan(setUpProbability(c(5, 3, 2), DEFAULT_TECHNIQUE));
    expect(setUpProbability(c(5, 3, 2), DEFAULT_TECHNIQUE)).toBeGreaterThan(setUpProbability(c(3, 3, 4), DEFAULT_TECHNIQUE));
    expect(balancedBagherProbability(0.5, c(7, 1, 2), DEFAULT_TECHNIQUE)).toBeGreaterThan(0.5);
    expect(balancedBagherProbability(0.5, c(3, 5, 2), DEFAULT_TECHNIQUE)).toBeLessThan(0.5);
  });
});

describe('schiacciata nel solver', () => {
  let mj: MainModule;
  beforeAll(async () => {
    mj = await loadSolver();
  });

  it('la cinematica della mano coincide con quella del modello', () => {
    const e = new PhysicsEngine(mj, MODEL_XML);
    for (const pose of [SPIKE.params.poses.contact.hit, SPIKE.params.poses.cock.hit, SPIKE.params.poses.finish.hit]) {
      e.reset(undefined, undefined, undefined, {
        spalla_abd_dx: pose.abd,
        spalla_flex_dx: pose.flex,
        spalla_rot_dx: pose.rot,
        gomito_dx: pose.elbow,
        polso_flex_dx: pose.wristFlex,
        spalla_add_dx: pose.add,
      });
      e.step();
      const hand = e.sitePosition(e.siteId('palmo_dx'));
      const shoulder = e.bodyPosition(e.bodyId('omero_dx'));
      const h = hittingHand(pose);
      expect(hand.x - shoulder.x).toBeCloseTo(h[0], 2);
      expect(hand.y - shoulder.y).toBeCloseTo(h[1], 2);
      expect(hand.z - shoulder.z).toBeCloseTo(h[2], 2);
    }
    e.dispose();
  });

  interface Run {
    spikes: (SpikeRecord & { velocity: number; travel: number; flight: number; contact: boolean })[];
    hands: string[];
    counts: { palleggio: number; bagher: number; schiacciata: number };
    digs: number;
    violations: number[];
    state: string;
  }
  const run = (players: number, mode: TechniqueMode, seconds: number): Run => {
    const hands = ['right', 'left', 'right', 'left'] as const;
    const sim = new Simulation(mj, MODEL_XML, withTechnique(mode), undefined, { players, hands });
    sim.start();
    const spikes: Run['spikes'] = [];
    const starts = new Map<number, { x: number; y: number }>();
    const leaves = new Map<number, { x: number; y: number }>();
    const flights: number[] = [];
    for (let i = 0; i < seconds * 1000; i++) {
      sim.tick();
      for (const pl of sim.players) {
        if (pl.phase === 'approach' && !starts.has(pl.id)) starts.set(pl.id, pl.root.measuredPose());
        if (starts.has(pl.id) && pl.controller.airborne && !leaves.has(pl.id)) leaves.set(pl.id, pl.root.measuredPose());
        const leave = leaves.get(pl.id);
        if (leave && !pl.controller.airborne) {
          const down = pl.root.measuredPose();
          flights.push(Math.hypot(down.x - leave.x, down.y - leave.y));
          [...spikes].reverse().find((s) => s.player === pl.id)!.flight = flights.at(-1)!;
          leaves.delete(pl.id);
        }
      }
      if (sim.spikes.length > spikes.length) {
        const s = sim.spikes[spikes.length];
        const v = sim.engine.ballVelocity();
        const from = starts.get(s.player)!;
        const at = sim.players[s.player - 1].root.measuredPose();
        spikes.push({
          ...s,
          velocity: Math.hypot(v.x, v.y, v.z),
          travel: Math.hypot(at.x - from.x, at.y - from.y),
          flight: NaN,
          contact: Math.hypot(s.ball.x - s.hand.x, s.ball.y - s.hand.y, s.ball.z - s.hand.z) < 0.17,
        });
        starts.clear();
      }
    }
    const out: Run = {
      spikes: spikes.filter((s) => !Number.isNaN(s.flight)),
      hands: sim.players.map((p) => p.hand),
      counts: { ...sim.techniqueCounts },
      digs: sim.telemetry.ballEvents.toArray().filter((e) => e.event === 'dig').length,
      violations: [sim.flightAssistViolations, sim.lostBallForceViolations, sim.exclusivityViolations, sim.gripRefusals],
      state: sim.state,
    };
    sim.dispose();
    return out;
  };

  let team: Run;
  let single: Run;
  beforeAll(() => {
    team = run(4, 'auto', 300);
    single = run(1, 'auto', 150);
  }, 600_000);

  it('colpisce con un contatto reale della mano, fra 3 e 4 m, a palla in uscita con la velocità estratta', () => {
    for (const r of [team, single]) {
      expect(r.state).toBe('running');
      expect(r.spikes.length).toBeGreaterThan(8);
      for (const s of r.spikes) {
        expect(s.contact).toBe(true);
        expect(s.ball.z).toBeGreaterThanOrEqual(3);
        expect(s.ball.z).toBeLessThanOrEqual(4);
        expect(s.handSpeed).toBeGreaterThan(5);
        expect(s.shot.speed / s.handSpeed).toBeGreaterThan(0.6);
        expect(s.shot.speed / s.handSpeed).toBeLessThan(2.4);
        expect(s.hitter).toBe(r.hands[s.player - 1]);
        expect(s.velocity).toBeCloseTo(s.shot.speed, 0);
        expect(Math.abs(s.shot.azimuth)).toBeLessThanOrEqual(45 * DEG + 1e-9);
        expect(s.shot.elevation).toBeLessThanOrEqual(0);
        expect(s.shot.elevation).toBeGreaterThanOrEqual(-60 * DEG - 1e-9);
        // La testa segue il pallone (lo scarto laterale residuo è lasciato agli occhi: il collo ha un solo asse).
        expect(s.gazeError).toBeLessThan(35 * DEG);
      }
      expect(mean(r.spikes.map((s) => s.ball.z))).toBeGreaterThanOrEqual(3);
      expect(mean(r.spikes.map((s) => s.ball.z))).toBeLessThanOrEqual(3.3);
      expect(r.violations).toEqual([0, 0, 0, 0]);
    }
  });

  it('esegue sia la rincorsa sia la variante sulla verticale, con la stessa posa della mano', () => {
    const all = [...team.spikes, ...single.spikes];
    const approach = all.filter((s) => !s.standing);
    const standing = all.filter((s) => s.standing);
    expect(approach.length).toBeGreaterThan(standing.length);
    expect(standing.length).toBeGreaterThan(0);
    expect(mean(approach.map((s) => s.travel))).toBeGreaterThan(0.6);
    expect(Math.max(...standing.map((s) => s.travel))).toBeLessThan(0.6);
    expect(mean(standing.map((s) => s.hand.z))).toBeCloseTo(mean(approach.map((s) => s.hand.z)), 1);
  });

  it('con la rincorsa il salto descrive una parabola in avanti; sulla verticale resta sul posto', () => {
    const all = [...team.spikes, ...single.spikes];
    for (const s of all.filter((x) => !x.standing)) expect(s.flight).toBeGreaterThan(0.8);
    for (const s of all.filter((x) => x.standing)) expect(s.flight).toBeLessThan(0.3);
  });

  it('schiacciano sia i destrorsi sia i mancini, ognuno sempre con la propria mano', () => {
    expect(new Set(team.spikes.map((s) => s.hitter))).toEqual(new Set(['right', 'left']));
  });

  it('la mano resta la stessa finché l\'uomo è in squadra', () => {
    const sim = new Simulation(mj, MODEL_XML, withTechnique('auto'), undefined, { players: 4, handSeed: 5 });
    const before = sim.players.map((p) => p.hand);
    sim.start();
    sim.setPlayerCount(6);
    expect(sim.players.slice(0, 4).map((p) => p.hand)).toEqual(before);
    sim.setPlayerCount(2);
    sim.reset();
    expect(sim.players.map((p) => p.hand)).toEqual(before.slice(0, 2));
    expect(sim.status().players.map((p) => p.hand)).toEqual(before.slice(0, 2));
    sim.dispose();
  });

  it('il bersaglio della squadra riceve in bagher; da soli non c\'è bersaglio', () => {
    expect(team.spikes.every((s) => s.target !== null && s.target !== s.player)).toBe(true);
    expect(team.digs).toBeGreaterThan(team.spikes.length / 4);
    expect(single.spikes.every((s) => s.target === null)).toBe(true);
  });

  it('sui colpi effettivi: circa 2 schiacciate, 3 bagher e 5 palleggi su 10', () => {
    const { palleggio, bagher, schiacciata } = team.counts;
    const total = palleggio + bagher + schiacciata;
    expect(total).toBeGreaterThan(100);
    expect(schiacciata / total).toBeGreaterThan(0.15);
    expect(schiacciata / total).toBeLessThan(0.25);
    expect(bagher / total).toBeGreaterThan(0.23);
    expect(bagher / total).toBeLessThan(0.37);
    expect(palleggio / total).toBeGreaterThan(0.42);
    expect(palleggio / total).toBeLessThan(0.58);
  });

  it('con «solo palleggio» e «solo bagher» non parte nessuna schiacciata', () => {
    for (const mode of ['palleggio', 'bagher'] as const) expect(run(4, mode, 40).counts.schiacciata).toBe(0);
  });
});
