import { beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import {
  defenceSpots,
  drawHandedness,
  drawShot,
  frontReceivers,
  gaussian,
  hittingHand,
  isStandingSpike,
  offCentre,
  relativeBearing,
  spikeContactDelay,
  spikeContactPoint,
  spikeElevation,
  spikeFrame,
  spikeHandSpeed,
  spikeImpact,
  spikeReach,
  spikeSpeed,
  swingDuration,
  varySpike,
} from '../src/controller/spike';
import { validateFundamental } from '../src/fundamentals/contract';
import { SPIKE } from '../src/fundamentals/spike';
import { DEFAULT_CONFIG } from '../src/model/config';
import { formationSlots } from '../src/sim/formation';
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

  it('in ricaduta il braccio libero è disteso lungo il corpo, un po\' aperto', () => {
    const rng = mulberry32(5);
    for (const def of [SPIKE, ...Array.from({ length: 200 }, () => varySpike(SPIKE, rng))]) {
      const landing = def.params.timing.airTime / 2;
      for (const tau of [landing, landing + def.params.timing.landDuration]) {
        const { guide } = spikeFrame(def, tau, 0.16, 20);
        expect(guide.elbow).toBeLessThan(0.45);
        expect(Math.abs(guide.flex)).toBeLessThan(0.45);
        expect(guide.abd).toBeGreaterThan(0.15);
        expect(guide.abd).toBeLessThan(0.65);
      }
    }
  });

  it('il braccio arriva sul pallone con una velocità della mano proporzionata a quella del pallone', () => {
    const speed = (v: number) => {
      const a = hittingHand(spikeFrame(SPIKE, -0.002, 0.15, v).hit);
      const b = hittingHand(spikeFrame(SPIKE, 0.002, 0.15, v).hit);
      return Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) / 0.004;
    };
    expect(spikeHandSpeed(27, SPIKE)).toBeCloseTo(20, 6);
    expect(spikeHandSpeed(41.5, SPIKE)).toBeCloseTo(24, 6);
    expect(speed(36)).toBeGreaterThan(speed(15));
    expect(speed(27)).toBeGreaterThan(13);
  });

  it('tre uomini creati su quattro sono destrorsi', () => {
    const rng = mulberry32(11);
    const right = Array.from({ length: 20000 }, () => drawHandedness(rng)).filter((h) => h === 'right').length;
    expect(right / 20000).toBeCloseTo(0.75, 2);
  });

  it('la velocità media va da 30 a 130 km/h per il braccio, più il 15% dato dalla chiusura del busto', () => {
    expect(spikeSpeed(0, SPIKE) * 3.6).toBeCloseTo(34.5, 6);
    expect(spikeSpeed(-60 * DEG, SPIKE) * 3.6).toBeCloseTo(149.5, 6);
    expect(spikeSpeed(-30 * DEG, SPIKE) * 3.6).toBeCloseTo(92, 6);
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

  it('angolo orizzontale: media 0° e σ 30° anche con un ricevitore di lato; direzione σ 10°, velocità σ 10 km/h', () => {
    const rng = mulberry32(2);
    const from = { x: 0, y: 0, z: 3.15 };
    const side = { id: 2, x: 5 * Math.cos(40 * DEG), y: 5 * Math.sin(40 * DEG) };
    const shots = Array.from({ length: 8000 }, () => drawShot(from, 0, [side], G, SPIKE, rng).shot);
    const az = shots.map((s) => s.azimuth / DEG);
    expect(Math.abs(mean(az))).toBeLessThan(1);
    expect(sd(az)).toBeGreaterThan(28.5);
    expect(sd(az)).toBeLessThan(30.5);
    expect(Math.max(...az.map(Math.abs))).toBeLessThanOrEqual(90);
    const el = shots.map((s) => s.elevation);
    expect(el.every((e) => e <= 0 && e >= -60 * DEG)).toBe(true);
    const residual = shots.map((s) => (s.speed - spikeSpeed(s.elevation, SPIKE)) * 3.6);
    expect(Math.abs(mean(residual))).toBeLessThan(0.5);
    expect(sd(residual)).toBeGreaterThan(9.3);
    expect(sd(residual)).toBeLessThan(10.3);
  });

  it('ricevono i due di fronte, entro ±60° dallo sguardo; il bersaglio è il più vicino alla direzione estratta', () => {
    const from = { x: 0, y: 0 };
    const at = (deg: number, id: number) => ({ id, x: 5 * Math.cos(-deg * DEG), y: 5 * Math.sin(-deg * DEG) });
    const all = [at(-75, 1), at(-40, 2), at(30, 3), at(5, 4), at(180, 5)];
    const rng = mulberry32(3);
    expect(frontReceivers(from, 0, all, SPIKE, rng).map((t) => t.id)).toEqual([4, 3]);
    expect(frontReceivers(from, 0, [at(90, 1)], SPIKE, rng)).toEqual([]);
    expect(relativeBearing(from, 0, at(30, 3))).toBeCloseTo(30 * DEG, 9);
    for (let i = 0; i < 200; i++) {
      const { shot, target } = drawShot({ ...from, z: 3.15 }, 0, [at(-40, 2), at(30, 3)], G, SPIKE, rng);
      expect(target!.id).toBe(shot.azimuth < -5 * DEG ? 2 : 3);
    }
  });

  it('i difensori si avvicinano, ai due lati del colpo, senza mai arretrare', () => {
    const contact = { x: 0, y: 0, z: 3.15 };
    const homes = [
      { x: 5, y: 0 },
      { x: 4, y: 3 },
    ];
    const hit = { azimuth: 10 * DEG, elevation: -35 * DEG, speed: 20 };
    const [a, b] = defenceSpots(contact, 0, hit, homes, G, SPIKE);
    expect(Math.hypot(a.x, a.y)).toBeCloseTo(Math.max(2.2, spikeReach(3.15, hit, G, SPIKE)) + SPIKE.params.defence.platformReach, 6);
    expect(Math.atan2(a.y, a.x)).toBeCloseTo(-10 * DEG, 6);
    expect(Math.atan2(b.y, b.x)).toBeCloseTo(35 * DEG, 6);
    for (const [i, s] of [a, b].entries()) {
      expect(Math.hypot(s.x, s.y)).toBeLessThanOrEqual(Math.hypot(homes[i].x, homes[i].y) + 1e-9);
      expect(Math.cos(s.yaw - Math.atan2(-s.y, -s.x))).toBeCloseTo(1, 6);
    }
  });

  it('allo stacco le due braccia, tese, ruotano da dietro il bacino fino a sopra la testa e si arrestano', () => {
    const contactDelay = spikeContactDelay(SPIKE);
    const t = SPIKE.params.timing;
    const at = (s: number) => spikeFrame(SPIKE, s - contactDelay, 0.16, 25);
    const deepest = t.loadDuration * SPIKE.params.jump.descentFraction;
    for (const [s, flex] of [
      [0, -1.1],
      [deepest, 0],
      [t.loadDuration, 2.95],
    ]) {
      const f = at(s);
      for (const arm of [f.hit, f.guide]) {
        expect(arm.flex).toBeCloseTo(flex, 6);
        expect(arm.elbow).toBeLessThan(0.1);
      }
    }
    // Arresto in alto: la flessione ha il massimo allo stacco.
    for (const arm of ['hit', 'guide'] as const) {
      expect(Math.abs(at(t.loadDuration + 0.002)[arm].flex - at(t.loadDuration - 0.002)[arm].flex) / 0.004).toBeLessThan(1.5);
    }
  });

  it('gambe da dietro in avanti, quasi distese, e busto che si chiude attraverso il contatto', () => {
    const { legs, trunk, jump } = SPIKE.params;
    expect(legs.through.hip - legs.cock.hip).toBeGreaterThan(0.7);
    expect(trunk.cock - trunk.through).toBeGreaterThan(1);
    expect(trunk.contact).toBeLessThan(0);
    expect(jump.stagger).toBeGreaterThan(0.2);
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

describe('schiacciata: variabilità fra un\'esecuzione e l\'altra', () => {
  const rng = mulberry32(9);
  const many = Array.from({ length: 500 }, () => varySpike(SPIKE, rng));
  const spread = (get: (d: (typeof many)[number]) => number) => sd(many.map(get));

  it('ogni angolo articolare cambia in tutte le pose, di poco rispetto al gesto', () => {
    for (const [key, roles] of Object.entries(SPIKE.params.poses)) {
      for (const role of ['hit', 'guide'] as const) {
        for (const joint of Object.keys(roles[role]) as (keyof (typeof roles)['hit'])[]) {
          const get = (d: (typeof many)[number]) => d.params.poses[key as keyof typeof SPIKE.params.poses][role][joint];
          // Il gomito dritto e i limiti articolari tagliano una parte delle estrazioni.
          expect(spread(get)).toBeGreaterThan(0.01);
          expect(Math.max(...many.map((d) => Math.abs(get(d) - roles[role][joint])))).toBeLessThan(0.3);
        }
      }
    }
    for (const stage of ['cock', 'contact', 'through', 'landing'] as const) {
      for (const side of ['sx', 'dx'] as const) expect(spread((d) => d.params.style.legs[stage][side].hip)).toBeGreaterThan(0.05);
    }
  });

  it('cambiano salto, rincorsa, orientamento, testa e mira; il riferimento resta intatto', () => {
    expect(spread((d) => (G * d.params.timing.airTime ** 2) / 8)).toBeGreaterThan(0.03);
    expect(spread((d) => d.params.style.approachAngle)).toBeGreaterThan(7 * DEG);
    expect(spread((d) => d.params.approach.runUp)).toBeGreaterThan(0.15);
    expect(spread((d) => d.params.style.bodyYaw)).toBeGreaterThan(2 * DEG);
    expect(spread((d) => d.params.style.neck.contact)).toBeGreaterThan(0.03);
    expect(spread((d) => d.params.style.aim.y)).toBeGreaterThan(0.01);
    expect(Object.values(SPIKE.params.style.trunkSide).every((v) => v === 0)).toBe(true);
    expect(SPIKE.params.timing.airTime).toBe(0.945);
  });

  it('il punto di contatto segue la variante, anche per il mancino', () => {
    const heights = many.map((d) => spikeContactPoint(d, KNEE, G).height);
    expect(sd(heights)).toBeGreaterThan(0.03);
    expect(Math.min(...heights)).toBeGreaterThan(2.95);
    const d = many[0];
    expect(spikeContactPoint(d, KNEE, G, 'left').offset.y).not.toBeCloseTo(-spikeContactPoint(d, KNEE, G).offset.y, 4);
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

  it('dopo il colpo il piano del difensore resta attivo, dopo la difesa no', () => {
    const e = new PhysicsEngine(mj, MODEL_XML);
    const id = (e.model as unknown as { geom_conaffinity: Int32Array });
    e.strikeBall({ x: 0, y: 0, z: -40 }, true);
    expect(id.geom_conaffinity[e.ballGeomId]).toBe(32);
    expect(e.handContactSuspended).toBe(true);
    e.strikeBall({ x: 0, y: 0, z: 9 });
    expect(id.geom_conaffinity[e.ballGeomId]).toBe(0);
    e.restoreHandContact();
    expect(e.handContactSuspended).toBe(false);
    e.dispose();
  });

  interface Run {
    spikes: (SpikeRecord & { velocity: number; travel: number; flight: number; contact: boolean; belowApex: number; apex: number; course: number; feet: number })[];
    /** Salti di schiacciata conclusi senza toccare il pallone. */
    misses: number;
    hands: string[];
    counts: { palleggio: number; bagher: number; schiacciata: number };
    digs: number;
    violations: number[];
    state: string;
    /** Per ogni difesa: avvicinamento al punto d'impatto e distanza finale dal proprio posto [m]. */
    helpers: { count: number; closer: number; back: number }[];
    /** Piede sinistro meno destro in avanti allo stacco [m], positivo se avanza quello opposto al braccio. */
    stagger: number[];
    /** Per ogni salto con colpo: istante in cui lo slancio porta la mano sopra la testa (frazione del volo), da lì minimo mano − centro testa [m] e quota con la mano dietro, testa al colpo [rad]. */
    arm: { raised: number; over: number; behind: number; head: number }[];
  }
  const run = (players: number, mode: TechniqueMode, seconds: number): Run => {
    const hands = ['right', 'left', 'right', 'left'] as const;
    const sim = new Simulation(mj, MODEL_XML, withTechnique(mode), undefined, { players, hands });
    sim.start();
    const spikes: Run['spikes'] = [];
    const starts = new Map<number, { x: number; y: number }>();
    const leaves = new Map<number, { x: number; y: number }>();
    const flights: number[] = [];
    const helpers: Run['helpers'] = [];
    const stagger: number[] = [];
    let misses = 0;
    const arm: Run['arm'] = [];
    const wind = new Map<number, { over: number; behind: number; head: number }[]>();
    const headAndHand = (pl: Simulation['players'][number]) => {
      const e = sim.engine;
      const neck = e.bodyPosition(e.bodyId(`${pl.prefix}testa`));
      const top = e.sitePosition(e.siteId(`${pl.prefix}sommita_testa`));
      const hand = e.sitePosition(e.siteId(`${pl.prefix}palmo_${pl.hand === 'right' ? 'dx' : 'sx'}`));
      const k = 0.1 / 0.21;
      const { yaw } = pl.root.measuredPose();
      const ahead = (p: typeof top) => (p.x - neck.x) * Math.cos(yaw) + (p.y - neck.y) * Math.sin(yaw);
      return {
        over: hand.z - (neck.z + k * (top.z - neck.z)),
        behind: ahead(hand) - k * ahead(top),
        head: Math.atan2(ahead(top), top.z - neck.z),
      };
    };
    // Quota massima del bacino in volo e quota al contatto, per schiacciatore.
    const peaks = new Map<number, number>();
    const struck = new Map<number, number>();
    const pelvis = (pl: Simulation['players'][number]) => sim.engine.bodyPosition(sim.engine.bodyId(`${pl.prefix}bacino`)).z;
    const loading = new Set<number>();
    type Watch = { id: number; home: { x: number; y: number }; best: number; back: number; since?: number };
    let watched: Watch[] = [];
    let contact: { x: number; y: number } | null = null;
    const settling: Watch[] = [];
    const gap = (a: { x: number; y: number }, b: { x: number; y: number }) => Math.hypot(a.x - b.x, a.y - b.y);
    for (let i = 0; i < seconds * 1000; i++) {
      sim.tick();
      const internal = sim as unknown as { defence: { spots: Map<number, unknown> } | null; attack: { plan: { contact: { x: number; y: number } } } | null };
      const defence = internal.defence;
      if (defence && !watched.length && internal.attack) {
        contact = internal.attack.plan.contact;
        const slots = formationSlots(players);
        watched = [...defence.spots.keys()].map((id) => ({ id, home: slots[id - 1], best: 0, back: Infinity }));
      }
      for (const w of watched) w.best = Math.max(w.best, gap(w.home, contact!) - gap(sim.players[w.id - 1].root.measuredPose(), contact!));
      if (!defence && watched.length) {
        settling.push(...watched.map((w) => ({ ...w, since: i })));
        helpers.push({ count: watched.length, closer: Math.max(...watched.map((w) => w.best)), back: 0 });
        watched = [];
      }
      // Ritorno: distanza minima dal proprio posto nei secondi successivi.
      for (const w of settling) w.back = Math.min(w.back, gap(sim.players[w.id - 1].root.measuredPose(), w.home));
      for (const pl of sim.players) {
        if (pl.phase === 'takeoff' && pl.controller.jumpStage === 'push' && !loading.has(pl.id)) {
          loading.add(pl.id);
          const feet = pl.measuredFeet();
          const yaw = pl.root.measuredPose().yaw;
          const left = (feet.sx.x - feet.dx.x) * Math.cos(yaw) + (feet.sx.y - feet.dx.y) * Math.sin(yaw);
          stagger.push(pl.hand === 'right' ? left : -left);
        }
        if (pl.phase === 'finish') loading.delete(pl.id);
        if (pl.controller.airborne && ['takeoff', 'cock', 'swing'].includes(pl.phase!)) {
          wind.set(pl.id, [...(wind.get(pl.id) ?? []), headAndHand(pl)]);
        }
        if (!pl.controller.airborne) wind.delete(pl.id);
        if (pl.phase === 'approach' && !starts.has(pl.id)) starts.set(pl.id, pl.root.measuredPose());
        if (starts.has(pl.id) && pl.controller.airborne && !leaves.has(pl.id)) leaves.set(pl.id, pl.root.measuredPose());
        const leave = leaves.get(pl.id);
        if (leave && pl.controller.airborne) peaks.set(pl.id, Math.max(peaks.get(pl.id) ?? 0, pelvis(pl)));
        if (leave && !pl.controller.airborne) {
          if (!struck.has(pl.id)) {
            misses++;
            leaves.delete(pl.id);
            peaks.delete(pl.id);
            continue;
          }
          const spike = [...spikes].reverse().find((s) => s.player === pl.id)!;
          spike.apex = peaks.get(pl.id)!;
          spike.belowApex = peaks.get(pl.id)! - struck.get(pl.id)!;
          peaks.delete(pl.id);
          const down = pl.root.measuredPose();
          flights.push(Math.hypot(down.x - leave.x, down.y - leave.y));
          spike.flight = flights.at(-1)!;
          spike.course = Math.atan2(Math.sin(Math.atan2(down.y - leave.y, down.x - leave.x) - spike.yaw), Math.cos(Math.atan2(down.y - leave.y, down.x - leave.x) - spike.yaw));
          const f = pl.measuredFeet();
          spike.feet = (f.sx.x - f.dx.x) * Math.cos(down.yaw) + (f.sx.y - f.dx.y) * Math.sin(down.yaw);
          struck.delete(pl.id);
          leaves.delete(pl.id);
        }
      }
      if (sim.spikes.length > spikes.length) {
        const s = sim.spikes[spikes.length];
        const v = sim.engine.ballVelocity();
        const from = starts.get(s.player)!;
        const at = sim.players[s.player - 1].root.measuredPose();
        struck.set(s.player, pelvis(sim.players[s.player - 1]));
        const flight = wind.get(s.player) ?? [];
        wind.delete(s.player);
        if (flight.length) {
          const up = flight.findIndex((f) => f.over > 0.1);
          const after = flight.slice(Math.max(0, up));
          arm.push({
            raised: up < 0 ? 1 : up / flight.length,
            over: Math.min(...after.map((f) => f.over)),
            behind: after.filter((f) => f.behind < 0).length / after.length,
            head: headAndHand(sim.players[s.player - 1]).head,
          });
        }
        spikes.push({
          ...s,
          velocity: Math.hypot(v.x, v.y, v.z),
          travel: Math.hypot(at.x - from.x, at.y - from.y),
          flight: NaN,
          belowApex: NaN,
          apex: NaN,
          course: NaN,
          feet: NaN,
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
      helpers: helpers.map((h) => ({ ...h, back: Math.max(0, ...settling.filter((w) => seconds * 1000 - w.since! > 10_000).map((w) => w.back)) })),
      stagger,
      misses,
      arm,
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

  it('colpisce con un contatto reale della mano, di norma sopra 2,9 m, a palla in uscita con la velocità estratta', () => {
    for (const r of [team, single]) {
      expect(r.state).toBe('running');
      expect(r.spikes.length).toBeGreaterThan(8);
      for (const s of r.spikes) {
        expect(s.contact).toBe(true);
        expect(s.ball.z).toBeGreaterThanOrEqual(SPIKE.params.setUp.minHeight);
        expect(s.ball.z).toBeLessThanOrEqual(4);
        expect(s.handSpeed).toBeGreaterThan(5);
        expect(s.shot.speed / s.handSpeed).toBeGreaterThan(0.6);
        expect(s.shot.speed / s.handSpeed).toBeLessThan(2.4);
        expect(s.hitter).toBe(r.hands[s.player - 1]);
        expect(s.velocity).toBeCloseTo(s.shot.speed, 0);
        expect(Math.abs(s.shot.azimuth)).toBeLessThanOrEqual(90 * DEG + 1e-9);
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

  it('dopo lo stacco la mano che colpisce sta dietro la testa, mai sotto, e la testa resta alta all\'impatto', () => {
    const all = [...team.arm, ...single.arm];
    expect(all.length).toBeGreaterThan(20);
    expect(Math.max(...all.map((a) => a.raised))).toBeLessThan(0.25);
    expect(Math.min(...all.map((a) => a.over))).toBeGreaterThan(0);
    expect(mean(all.map((a) => a.over))).toBeGreaterThan(0.1);
    expect(mean(all.map((a) => a.behind))).toBeGreaterThan(0.65);
    expect(mean(all.map((a) => a.head))).toBeLessThan(-45 * DEG);
  });

  it('esegue sia la rincorsa sia la variante sulla verticale, con la stessa posa della mano', () => {
    const all = [...team.spikes, ...single.spikes];
    const approach = all.filter((s) => !s.standing);
    const standing = all.filter((s) => s.standing);
    expect(approach.length).toBeGreaterThan(standing.length);
    expect(standing.length).toBeGreaterThan(0);
    expect(mean(approach.map((s) => s.travel))).toBeGreaterThan(0.6);
    expect(Math.max(...standing.map((s) => s.travel))).toBeLessThan(0.6);
    expect(Math.abs(mean(standing.map((s) => s.hand.z)) - mean(approach.map((s) => s.hand.z)))).toBeLessThan(0.1);
  });

  it('con la rincorsa il salto descrive una parabola in avanti; sulla verticale resta sul posto', () => {
    const all = [...team.spikes, ...single.spikes];
    for (const s of all.filter((x) => !x.standing)) expect(s.flight).toBeGreaterThan(0.75);
    for (const s of all.filter((x) => x.standing)) expect(s.flight).toBeLessThan(0.3);
  });

  it('il contatto basso è un\'eccezione: almeno il 95% sopra 2,9 m', () => {
    const all = [...team.spikes, ...single.spikes];
    expect(all.filter((s) => s.ball.z >= 2.9).length).toBeGreaterThanOrEqual(0.95 * all.length);
  });

  it('la mano colpisce la palla quando il salto è alla massima altezza', () => {
    for (const s of [...team.spikes, ...single.spikes]) expect(s.belowApex).toBeLessThan(0.02);
  });

  it('ogni schiacciata è diversa (salto, traiettoria in aria, ricaduta), senza salti a vuoto in più', () => {
    const all = [...team.spikes, ...single.spikes];
    const approach = all.filter((s) => !s.standing);
    expect(sd(approach.map((s) => s.apex))).toBeGreaterThan(0.025);
    expect(sd(approach.map((s) => s.course))).toBeGreaterThan(5 * DEG);
    expect(Math.max(...approach.map((s) => Math.abs(s.course)))).toBeLessThan(45 * DEG);
    expect(sd(approach.map((s) => s.flight))).toBeGreaterThan(0.08);
    expect(sd(approach.map((s) => s.feet))).toBeGreaterThan(0.04);
    expect(sd(all.map((s) => s.hand.z))).toBeGreaterThan(0.03);
    expect(team.misses + single.misses).toBeLessThanOrEqual(0.03 * all.length);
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

  it('due uomini di fronte si avvicinano allo schiacciatore e poi tornano al proprio posto', () => {
    expect(team.helpers.length).toBeGreaterThan(8);
    for (const h of team.helpers) expect(h.count).toBe(2);
    expect(team.helpers.filter((h) => h.closer > 0.5).length).toBeGreaterThan(0.7 * team.helpers.length);
    expect(team.helpers[0].back).toBeLessThan(0.4);
    expect(single.helpers).toEqual([]);
  });

  it('allo stacco è più avanti il piede opposto al braccio che colpisce', () => {
    const all = [...team.stagger, ...single.stagger];
    expect(all.length).toBeGreaterThan(20);
    expect(mean(all)).toBeGreaterThan(0.12);
    expect(all.filter((x) => x > 0.08).length).toBeGreaterThan(0.85 * all.length);
  });

  it('il bersaglio della squadra riceve in bagher; da soli non c\'è bersaglio', () => {
    expect(team.spikes.every((s) => s.target !== null && s.target !== s.player)).toBe(true);
    expect(team.digs).toBeGreaterThan(team.spikes.length * 0.4);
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
