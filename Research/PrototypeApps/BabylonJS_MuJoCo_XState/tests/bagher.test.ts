import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { BAGHER, bagherLeads, deriveBagher, isBagherPhase } from '../src/fundamentals/bagher';
import { validateFundamental } from '../src/fundamentals/contract';
import {
  contactGeometry,
  platformArms,
  platformFrame,
  reboundVelocity,
  shoulderTilt,
  solveRebound,
  strikePose,
  strikeSpeeds,
} from '../src/controller/platform';
import { DEFAULT_CONFIG } from '../src/model/config';
import { PhysicsEngine } from '../src/physics/engine';
import { mulberry32 } from '../src/sim/passing';
import { Simulation, type SimulationOptions } from '../src/sim/simulation';
import { chooseTechnique, classifyReception, DEFAULT_TECHNIQUE, type ReceptionFeatures, type TechniqueMode } from '../src/sim/technique';
import type { SimulationConfig } from '../src/model/config';
import { loadSolver, MODEL_XML, PALLEGGIO_ONLY, withTechnique } from './helpers';

type V3 = [number, number, number];
const unit = (v: V3): V3 => {
  const n = Math.hypot(...v);
  return [v[0] / n, v[1] / n, v[2] / n];
};
const LIMITS = BAGHER.params.platform;

describe('storyboard del bagher', () => {
  it('è coerente con il contratto comune, immutabile e senza presa né assistenza', () => {
    expect(validateFundamental(BAGHER)).toEqual([]);
    expect(Object.isFrozen(BAGHER.phases.strike)).toBe(true);
    expect(DEFAULT_CONFIG.bagher).toBe(BAGHER);
    for (const p of Object.values(BAGHER.phases)) {
      expect(p.interaction).toEqual({ grip: false, assist: false, releaseOnSpeed: false });
      expect(p.hands).toBe('platform');
    }
  });

  it('accetta varianti di postura e tempi e rifiuta quelle che alterano la fisica del contatto', () => {
    const deep = deriveBagher({ params: { legs: { contactDepth: 0.12 }, timing: { strikeDuration: 0.2 } } });
    expect(deep.params.legs.contactDepth).toBe(0.12);
    expect(BAGHER.params.legs.contactDepth).toBe(0.15);
    expect(bagherLeads(deep).strike).toBe(0.2);
    expect(() => deriveBagher({ phases: { impact: { advance: [] } } })).toThrow(/transizioni fisiche/);
    expect(() => deriveBagher({ phases: { strike: { interaction: { grip: true } } } })).toThrow(/presa/);
    expect(() => deriveBagher({ params: { platform: { restitution: 1.2 } } })).toThrow(/restituzione/);
    expect(() => deriveBagher({ params: { timing: { strikeDuration: 0 } } })).toThrow(/strikeDuration/);
  });
});

describe('piano di rimbalzo', () => {
  it('normale e velocità invertono esattamente il rimbalzo verso l\'uscita richiesta', () => {
    const rnd = mulberry32(7);
    const s = (a: number) => a * (2 * rnd() - 1);
    for (let k = 0; k < 200; k++) {
      const vIn = { x: s(3), y: s(3), z: -6 - 3 * rnd() };
      const vOut = { x: s(3), y: s(3), z: 7.5 + 2 * rnd() };
      const r = solveRebound(vIn, vOut, s(Math.PI), { ...LIMITS, maxForwardTilt: 1, maxBackwardTilt: 1, maxLateralTilt: 1 });
      const out = reboundVelocity(vIn, r.n, r.speed, LIMITS.restitution);
      expect(r.limited).toBe(false);
      expect(Math.hypot(out.x - vOut.x, out.y - vOut.y, out.z - vOut.z)).toBeLessThan(1e-9);
    }
  });

  it('oltre i limiti di inclinazione conserva la velocità verticale e lo dichiara', () => {
    const vIn = { x: 0, y: 0, z: -7 };
    const r = solveRebound(vIn, { x: 0, y: 12, z: 8 }, 0, LIMITS);
    expect(r.limited).toBe(true);
    expect(Math.atan2(r.n[1], r.n[2])).toBeCloseTo(LIMITS.maxLateralTilt, 6);
    expect(reboundVelocity(vIn, r.n, r.speed, LIMITS.restitution).z).toBeCloseTo(8, 6);
  });

  it('il colpo parte da fermo, raggiunge la velocità richiesta all\'impatto e poi frena con continuità', () => {
    const rebound = { n: [0, 0, 1] as V3, speed: 2.5, limited: false };
    const v = strikeSpeeds(rebound, BAGHER);
    const T = BAGHER.params.timing.strikeDuration;
    const h = 1e-5;
    const rate = (t: number) => ({
      pitch: (strikePose(t + h, v, BAGHER).pitch - strikePose(t - h, v, BAGHER).pitch) / (2 * h),
      lift: (strikePose(t + h, v, BAGHER).lift - strikePose(t - h, v, BAGHER).lift) / (2 * h),
    });
    expect(rate(-T - 0.01)).toEqual({ pitch: 0, lift: 0 });
    expect(rate(0.002).pitch).toBeCloseTo(-v.swing, 6);
    expect(rate(0.002).lift).toBeCloseTo(v.lift, 6);
    expect(Math.abs(rate(1).pitch)).toBe(0);
    let prev = rate(-0.25);
    for (let t = -0.25; t < 0.4; t += 0.001) {
      const now = rate(t);
      expect(Math.abs(now.pitch - prev.pitch)).toBeLessThan(0.4);
      prev = now;
    }
    expect(strikePose(0, v, BAGHER).lift).toBeCloseTo(-BAGHER.params.legs.contactDepth, 9);
    expect(strikePose(1, v, BAGHER).pitch).toBeGreaterThanOrEqual(-BAGHER.params.follow.maxSwing - 1e-9);
  });
});

describe('scelta del fondamentale', () => {
  const high: ReceptionFeatures = {
    apex: 5.4,
    palleggioHeight: 2.2,
    speed: 8,
    descentAngle: 1.4,
    distance: 0.1,
    palleggioFeasible: true,
    bagherFeasible: true,
  };
  const share = (f: ReceptionFeatures, mode: TechniqueMode = 'auto') => {
    const rnd = mulberry32(3);
    let n = 0;
    for (let k = 0; k < 2000; k++) if (chooseTechnique(f, DEFAULT_TECHNIQUE, mode, rnd()).technique === 'bagher') n++;
    return n / 2000;
  };

  it('classifica le traiettorie', () => {
    const c = (f: Partial<ReceptionFeatures>) => classifyReception({ ...high, ...f }, DEFAULT_TECHNIQUE);
    expect(c({})).toBe('highCentered');
    expect(c({ distance: 1.5 })).toBe('offCenter');
    expect(c({ apex: 2.6 })).toBe('low');
    expect(c({ speed: 12 })).toBe('fast');
    expect(c({ descentAngle: 0.4 })).toBe('flat');
    expect(c({ palleggioFeasible: false })).toBe('palleggioUnreachable');
    expect(c({ bagherFeasible: false })).toBe('bagherUnreachable');
  });

  it('preferisce il palleggio sulle palle alte e centrate e il bagher su basse, veloci e radenti', () => {
    expect(share(high)).toBeGreaterThan(0.15);
    expect(share(high)).toBeLessThan(0.25);
    for (const f of [{ apex: 2.6 }, { speed: 12 }, { descentAngle: 0.4 }]) expect(share({ ...high, ...f })).toBeGreaterThan(0.85);
    expect(share({ ...high, palleggioFeasible: false })).toBe(1);
    expect(share({ ...high, bagherFeasible: false })).toBe(0);
  });

  it('le modalità fisse valgono solo se il gesto è eseguibile', () => {
    expect(share(high, 'bagher')).toBe(1);
    expect(share({ ...high, bagherFeasible: false }, 'bagher')).toBe(0);
    expect(share({ ...high, apex: 2.6, palleggioFeasible: false }, 'palleggio')).toBe(0);
  });
});

describe('bagher nel solver reale', () => {
  let mj: MainModule;
  beforeAll(async () => {
    mj = await loadSolver();
  });
  const open: Simulation[] = [];
  const make = (cfg: SimulationConfig, options?: SimulationOptions) => {
    const sim = new Simulation(mj, MODEL_XML, cfg, undefined, options);
    open.push(sim);
    return sim;
  };
  afterAll(() => open.forEach((s) => s.dispose()));

  /** Pone il pallone attivo in volo libero (solo test: scenari di ricezione). */
  const launch = (sim: Simulation, p: V3, v: V3) => {
    const e = sim.engine;
    p.forEach((x, k) => (e.qpos()[e.ballQposAdr + k] = x));
    v.forEach((x, k) => (e.qvel()[e.ballDofAdr + k] = x));
    e.mj.mj_forward(e.model, e.data);
  };
  const techniques = (sim: Simulation) => sim.telemetry.ballEvents.toArray().filter((e) => e.event === 'technique');
  const run = (sim: Simulation, seconds: number) => {
    for (let t = 0; t < seconds * 1000; t++) sim.tick();
  };
  /** Esegue fino alla fine del prossimo rimbalzo sul piano; restituisce piano e velocità d'uscita. */
  const nextRebound = (sim: Simulation, maxSeconds: number) => {
    for (let t = 0; t < maxSeconds * 1000; t++) {
      const before = sim.players.map((p) => p.phase);
      sim.tick();
      const i = sim.players.findIndex((p, k) => before[k] === 'impact' && p.phase === 'follow');
      if (i >= 0) return { player: sim.players[i], plan: sim.players[i].controller.bagherPlan!, out: sim.engine.ballVelocity() };
    }
    throw new Error('nessun rimbalzo');
  };

  it('avambracci e spalle realizzano la normale richiesta con le mani giunte (cinematica del modello)', () => {
    const e = new PhysicsEngine(mj, MODEL_XML);
    try {
      const xpos = (name: string) => e.bodyPosition(e.bodyId(name));
      for (const [f, l, yaw] of [
        [0, 0, 0],
        [0.3, 0, 0.7],
        [-0.2, 0.3, 0],
        [0.4, -0.3, -2],
      ]) {
        const n = unit([Math.cos(yaw) * f - Math.sin(yaw) * l, Math.sin(yaw) * f + Math.cos(yaw) * l, 1]);
        const trunk = { root_yaw: yaw, root_z: -0.1, lombare_flex: BAGHER.params.posture.trunkLean, lombare_lat: shoulderTilt(n, yaw, BAGHER) };
        e.setInitialPose(trunk);
        const arms = platformArms(platformFrame(n, yaw), [xpos('omero_sx'), xpos('omero_dx')], e.bodyRotation(e.bodyId('tronco')), BAGHER);
        const joints: Record<string, number> = { ...trunk };
        (['sx', 'dx'] as const).forEach((side, i) => {
          const { q, add } = arms[i];
          Object.assign(joints, {
            [`spalla_add_${side}`]: add,
            [`spalla_abd_${side}`]: q.abd,
            [`spalla_flex_${side}`]: q.flex,
            [`spalla_rot_${side}`]: q.rot,
            [`gomito_${side}`]: q.elbow,
            [`polso_flex_${side}`]: q.wristFlex,
            [`polso_dev_${side}`]: q.wristDev,
          });
        });
        e.setInitialPose(joints);
        // Riferimenti entro i limiti articolari del modello.
        for (const [name, v] of Object.entries(joints)) {
          const j = e.jointId(name);
          if (name === 'root_yaw') continue;
          const range = e.model.jnt_range as Float64Array;
          expect(v, name).toBeGreaterThanOrEqual(range[j * 2]);
          expect(v, name).toBeLessThanOrEqual(range[j * 2 + 1]);
        }
        const X = e.dv.f64('geom_xmat');
        const P = e.dv.f64('geom_xpos');
        const [a, b] = e.athletes[0].platformGeomIds;
        for (const g of [a, b]) for (let k = 0; k < 3; k++) expect(X[g * 9 + 3 * k]).toBeCloseTo(n[k], 6);
        // Le due facce sono complanari e i polsi distano quanto le mani giunte.
        expect([0, 1, 2].reduce((s, k) => s + (P[a * 3 + k] - P[b * 3 + k]) * n[k], 0)).toBeCloseTo(0, 6);
        const w = [xpos('mano_sx'), xpos('mano_dx')];
        const side = platformFrame(n, yaw).l;
        const spacing = (w[0].x - w[1].x) * side[0] + (w[0].y - w[1].y) * side[1] + (w[0].z - w[1].z) * side[2];
        expect(spacing).toBeCloseTo(2 * LIMITS.wristHalfSpacing, 4);
      }
    } finally {
      e.dispose();
    }
  });

  it('esegue lo storyboard e rilancia con il solo contatto: nessuna presa né forza esterna', () => {
    const sim = make(withTechnique('bagher'));
    sim.start();
    const seen: string[] = [];
    let forced = 0;
    let shallowElbow = 0;
    for (let t = 0; t < 14000; t++) {
      sim.tick();
      const p = sim.phase!;
      if (seen.at(-1) !== p) seen.push(p);
      if (!isBagherPhase(p)) continue;
      const f = sim.engine.ballExternalForce();
      if (sim.engine.gripActive || f.x || f.y || f.z) forced++;
      if (p === 'impact') shallowElbow = Math.max(shallowElbow, sim.players[0].armMeasure(0).elbow);
    }
    const i = seen.indexOf('platform');
    expect(seen.slice(i, i + 6)).toEqual(['platform', 'crouch', 'strike', 'impact', 'follow', 'lowering']);
    expect(sim.techniqueCounts.bagher).toBeGreaterThanOrEqual(4);
    expect(forced).toBe(0);
    expect(shallowElbow).toBeLessThan(0.35);
    expect(sim.lossCounts).toEqual({ missed: 0, floor: 0, contactTimeout: 0 });
    expect(sim.lostBallForceViolations + sim.flightAssistViolations).toBe(0);
    const cycles = sim.telemetry.cycles.toArray().filter((c) => c.technique === 'bagher');
    for (const c of cycles) {
      expect(c.assisted).toBe(false);
      expect(c.assistImpulse).toBe(0);
      expect(c.contactDuration).toBeLessThan(0.02);
      expect(Math.abs(c.apexError)).toBeLessThan(1.4);
    }
    // Quota d'impatto davanti al petto, ben sotto quella del palleggio.
    const geo = contactGeometry([0, 0, 1], 0, BAGHER, 0.105, DEFAULT_CONFIG.athlete.touchdownKnee);
    expect(geo.height).toBeLessThan(1.6);
    expect(geo.offset.x).toBeGreaterThan(0.4);
  });

  it('all\'impatto la testa resta vicina all\'orizzonte e non si china sugli avambracci', () => {
    const sim = make(withTechnique('bagher'));
    sim.start();
    const { model, mj, dv } = sim.engine;
    const head = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM.value, 'g_testa');
    /** Inclinazione della testa sotto l'orizzonte [gradi]. */
    const drop = () => (Math.asin(-dv.f64('geom_xmat')[head * 9 + 6]) * 180) / Math.PI;
    let impacts = 0;
    let max = -Infinity;
    let ready = -Infinity;
    for (let t = 0; t < 20000; t++) {
      const before = sim.phase;
      sim.tick();
      if (sim.phase === 'impact' && before !== 'impact') impacts++;
      if (sim.phase === 'strike' || sim.phase === 'impact' || sim.phase === 'follow') max = Math.max(max, drop());
      if (sim.phase === 'crouch') ready = Math.max(ready, drop());
    }
    expect(impacts).toBeGreaterThan(4);
    expect(max).toBeLessThan(15); // senza limite: circa 39°
    expect(ready).toBeLessThan(-15); // in attesa lo sguardo segue ancora il pallone in alto
    expect(() => deriveBagher({ params: { posture: { headDropBlend: 0 } } })).toThrow(/raccordo della testa/);
  });

  it('il piano governa l\'uscita: a parità di pallone in arrivo, il bersaglio inclina il piano e il rimbalzo lo segue', () => {
    const exit = (lateral: number) => {
      const sim = make(withTechnique('bagher'));
      sim.start();
      const solve = sim.controller.planBagher.bind(sim.controller);
      sim.controller.planBagher = (...a) => {
        sim.controller.throwTarget = { x: 0, y: lateral };
        return solve(...a);
      };
      return nextRebound(sim, 4);
    };
    const [straight, left, right] = [exit(0), exit(3), exit(-3)];
    // Stessa palla in arrivo, normale inclinata verso il lato del bersaglio.
    expect(left.plan.incoming.x).toBeCloseTo(right.plan.incoming.x, 6);
    expect(left.plan.rebound.n[1]).toBeGreaterThan(0.05);
    expect(right.plan.rebound.n[1]).toBeLessThan(-0.05);
    expect(left.out.y - straight.out.y).toBeGreaterThan(1);
    expect(right.out.y - straight.out.y).toBeLessThan(-1);
    for (const r of [left, right]) expect(Math.abs(r.out.y - r.plan.outgoing.y)).toBeLessThan(0.35);
  });

  it('in squadra il piano manda la palla verso il destinatario estratto', () => {
    const sim = make(withTechnique('bagher'), { players: 4 });
    sim.start();
    let toOthers = 0;
    for (let k = 0; k < 8; k++) {
      const { player, plan, out } = nextRebound(sim, 6);
      expect(plan.rebound.limited).toBe(false);
      const h = Math.hypot(plan.outgoing.x, plan.outgoing.y);
      if (h < 1.5) continue;
      toOthers++;
      const cos = (out.x * plan.outgoing.x + out.y * plan.outgoing.y) / (Math.hypot(out.x, out.y) * h);
      expect(cos).toBeGreaterThan(0.95);
      expect(Math.hypot(out.x, out.y) / h).toBeGreaterThan(0.7);
      expect(sim.destination).not.toBe(player.id);
    }
    expect(toOthers).toBeGreaterThanOrEqual(3);
    expect(sim.receivedByDestination).toBeGreaterThanOrEqual(6);
    expect(sim.exclusivityViolations).toBe(0);
  });

  it('gioca in bagher palle basse, radenti e veloci che il palleggio non raggiunge', () => {
    const cases: [string, V3, V3][] = [
      ['bassa', [0.9, 0, 1.6], [0, 0, 3]],
      ['radente e laterale', [5, 3, 2.2], [-4.4, -2.7, 4.2]],
      ['veloce', [6, 0, 2.5], [-6.4, 0, 3.2]],
    ];
    for (const [name, p, v] of cases) {
      const sim = make(DEFAULT_CONFIG);
      sim.start();
      launch(sim, p, v);
      const { out } = nextRebound(sim, 2);
      expect(techniques(sim)[0], name).toMatchObject({ technique: 'bagher', reason: 'palleggioUnreachable', probability: 1 });
      expect(out.z, name).toBeGreaterThan(6);
      expect(sim.lossCounts.missed, name).toBe(0);
    }
  });

  it('decide una sola volta per ricezione ed è riproducibile con lo stesso seme e dopo il reset', () => {
    const play = (sim: Simulation) => {
      sim.start();
      let changes = 0;
      let prev: string | null = null;
      for (let t = 0; t < 30000; t++) {
        const contacts = sim.passes;
        sim.tick();
        const c = sim.status().technique;
        const key = c && `${c.player}:${c.technique}`;
        // A parità di volo (nessun nuovo contatto) la decisione non cambia.
        if (prev && key && key !== prev && sim.passes === contacts) changes++;
        prev = key;
      }
      expect(changes).toBe(0);
      return techniques(sim).map((e) => `${e.tick}:${e.technique}`);
    };
    const sim = make(withTechnique('auto', 5));
    const a = play(sim);
    // Una decisione per volo: ogni colpo eseguito ne apre uno, e ogni palla persa dopo una ricezione ne
    // aggiunge una senza colpo.
    const losses = Object.values(sim.lossCounts).reduce((n, k) => n + k, 0);
    expect(a.length).toBeGreaterThanOrEqual(sim.passes);
    expect(a.length).toBeLessThanOrEqual(sim.passes + 1 + losses);
    expect(a.some((x) => x.endsWith('bagher'))).toBe(true);
    expect(a.some((x) => x.endsWith('palleggio'))).toBe(true);
    sim.reset();
    expect(play(sim)).toEqual(a);
    expect(play(make(withTechnique('auto', 6)))).not.toEqual(a);
  });

  it('auto in squadra: entrambi i gesti, un solo ricevitore e nessuna violazione', () => {
    const sim = make(DEFAULT_CONFIG, { players: 3 });
    sim.start();
    run(sim, 40);
    expect(sim.state).toBe('running');
    expect(sim.techniqueCounts.bagher).toBeGreaterThan(0);
    expect(sim.techniqueCounts.palleggio).toBeGreaterThan(sim.techniqueCounts.bagher);
    expect(sim.exclusivityViolations + sim.gripRefusals + sim.flightAssistViolations + sim.lostBallForceViolations).toBe(0);
    // Le schiacciate non difese sono passaggi persi: il criterio vale sulle ricezioni avvenute.
    expect(sim.receivedByDestination / sim.receptions.length).toBeGreaterThan(0.85);
  });

  it('cambio del numero di uomini durante un bagher: la simulazione prosegue', () => {
    const sim = make(withTechnique('bagher'), { players: 4 });
    sim.start();
    for (const n of [2, 5, 1]) {
      for (let t = 0; t < 8000 && !sim.players.some((p) => p.phase === 'crouch'); t++) sim.tick();
      expect(sim.players.some((p) => p.phase === 'crouch')).toBe(true);
      sim.setPlayerCount(n);
      const done = sim.techniqueCounts.bagher;
      run(sim, 10);
      expect(sim.state).toBe('running');
      expect(sim.techniqueCounts.bagher, `${n} uomini`).toBeGreaterThan(done + 1);
    }
  });

  it('solo palleggio: il piano resta disattivato e nessuna fase del bagher parte', () => {
    const sim = make(PALLEGGIO_ONLY);
    sim.start();
    let active = 0;
    for (let t = 0; t < 6000; t++) {
      sim.tick();
      if (sim.engine.platformActive(0) || isBagherPhase(sim.phase)) active++;
    }
    expect(active).toBe(0);
    expect(sim.techniqueCounts.bagher).toBe(0);
  });
});
