// Fondamentale palleggio: contratto, storyboard consumato da controllore/statechart/locomozione,
// varianti derivate senza toccare il controllore, isolamento tra atleti e reset deterministico.
import { createHash } from 'node:crypto';
import { beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { loadSolver, MODEL_XML } from './helpers';
import { blendDuration, validateFundamental } from '../src/fundamentals/contract';
import { derivePalleggio, PALLEGGIO, type PalleggioDefinition, type PalleggioPhase } from '../src/fundamentals/palleggio';
import { palleggioInterceptParams, palleggioMachineParams, palleggioPosture } from '../src/fundamentals/adapters';
import { JuggleController, type ArmMeasure, type ControllerInput } from '../src/controller/controller';
import { createGestureState } from '../src/controller/gestureState';
import { simMachine } from '../src/machine/simMachine';
import { DEFAULT_CONFIG, type SimulationConfig } from '../src/model/config';
import { postureFor, Simulation } from '../src/sim/simulation';

const PHASES: PalleggioPhase[] = ['lowering', 'rest', 'raising', 'anticipate', 'contact', 'push', 'release', 'recover'];

describe('definizione del palleggio (contratto)', () => {
  it('storyboard completo delle fasi attuali, coerente e valido', () => {
    expect(PALLEGGIO.sequence).toEqual(PHASES);
    expect(Object.keys(PALLEGGIO.phases).sort()).toEqual([...PHASES].sort());
    expect(validateFundamental(PALLEGGIO)).toEqual([]);
    // Presa e assistenza solo con il pallone nelle mani; rilascio sulla velocità solo in spinta.
    for (const p of PHASES) {
      const s = PALLEGGIO.phases[p];
      expect(s.interaction.grip).toBe(p === 'contact' || p === 'push');
      expect(s.interaction.assist).toBe(p === 'contact' || p === 'push');
      expect(s.interaction.releaseOnSpeed).toBe(p === 'push');
    }
    // Il valore nominale del rilascio resta coerente con la corsa del colpo.
    const { reception, stroke } = PALLEGGIO.params;
    expect(stroke.releaseHeight).toBeCloseTo(reception.catchHeight - stroke.cushionDepth + stroke.pushStroke, 12);
    // Nessun valore attribuito al video: la provenienza lo dichiara esplicitamente.
    expect(PALLEGGIO.source).toMatch(/non ancora eseguita/);
  });

  it('immutabile in profondità: la definizione condivisa non può essere alterata', () => {
    const frozen = (o: unknown): boolean =>
      typeof o !== 'object' || o === null || (Object.isFrozen(o) && Object.values(o).every(frozen));
    expect(frozen(PALLEGGIO)).toBe(true);
    expect(DEFAULT_CONFIG.palleggio).toBe(PALLEGGIO);
    expect(() => {
      (PALLEGGIO.params.timing as { raiseDuration: number }).raiseDuration = 1;
    }).toThrow(TypeError);
  });

  it('validazione: destinazioni, durate e interazioni incoerenti sono rifiutate', () => {
    expect(() => derivePalleggio({ phases: { rest: { advance: [{ to: 'volo' as PalleggioPhase, when: { kind: 'event', event: 'catchSoon' } }] } } })).toThrow(
      /destinazione «volo»/,
    );
    expect(() => derivePalleggio({ phases: { raising: { blend: 'inesistente' as 'raiseDuration' } } })).toThrow(/durata «inesistente»/);
    expect(() => derivePalleggio({ phases: { anticipate: { interaction: { assist: true } } } })).toThrow(/assistenza senza presa/);
    expect(() => derivePalleggio({ params: { timing: { raiseDuration: -1 } } })).toThrow(/raiseDuration/);
  });
});

describe('adattatori verso statechart, locomozione e inseguimento', () => {
  it('guard della statechart dai tempi e dalle soglie del gesto', () => {
    expect(palleggioMachineParams(PALLEGGIO, 0.001)).toEqual({
      timeoutTicks: 200,
      missHeight: 2.08 - 0.1 - 0.35,
      lowerTicks: 450,
      raiseTicks: 450,
      raiseLead: 0.45 + 0.25,
    });
    expect(palleggioInterceptParams(PALLEGGIO)).toEqual({ catchHeight: 2.08 });
  });

  it('postura di locomozione per fase letta dallo storyboard', () => {
    const expected: Record<PalleggioPhase, string> = {
      lowering: 'run',
      rest: 'run',
      recover: 'run',
      raising: 'receive',
      anticipate: 'receive',
      contact: 'hold',
      push: 'hold',
      release: 'hold',
    };
    for (const p of PHASES) {
      expect(palleggioPosture(PALLEGGIO, p)).toBe(expected[p]);
      expect(postureFor(p)).toBe(expected[p]);
    }
    const v = derivePalleggio({ phases: { raising: { body: { locomotion: 'run' } } } });
    expect(postureFor('raising', v)).toBe('run');
    expect(postureFor('raising')).toBe('receive');
  });

  it('ogni avanzamento dello storyboard corrisponde a una transizione della statechart', () => {
    type Node = { key: string; parent?: Node; states: Record<string, Node>; config: { on?: Record<string, unknown> } };
    const running = (simMachine.root as unknown as Node).states.running;
    const juggle = running.states.juggle;
    const nodesOf = (p: PalleggioPhase): Node[] => {
      if (p === 'recover') return Object.values(juggle.states.recovery.states);
      const arms = juggle.states.free.states.arms.states[p];
      return [arms ?? juggle.states.handling.states[p]];
    };
    // Transizioni del nodo e dei suoi antenati (eventi d'ambito più ampio, es. contatto in `free`).
    const transitionsOf = (n: Node) => {
      const out: { event: string; guard?: string; targets: string[] }[] = [];
      for (let c: Node | undefined = n; c; c = c.parent) {
        for (const [event, t] of Object.entries(c.config.on ?? {})) {
          for (const tr of (Array.isArray(t) ? t : [t]) as { guard?: string; target?: string | string[] }[]) {
            const targets = tr.target === undefined ? [] : Array.isArray(tr.target) ? tr.target : [tr.target];
            out.push({ event, guard: tr.guard, targets });
          }
        }
      }
      return out;
    };
    const leaf = (target: string) => (target === 'handling' ? 'contact' : target.split('.').pop());
    const guardFor = (w: PalleggioDefinition['phases'][PalleggioPhase]['advance'][number]['when']) =>
      w.kind === 'elapsed' ? (w.duration === 'lowerDuration' ? 'loweringDone' : 'raisingDone') : w.event;
    for (const p of PHASES) {
      for (const a of PALLEGGIO.phases[p].advance) {
        const g = guardFor(a.when);
        const found = nodesOf(p).some((n) =>
          transitionsOf(n).some(
            (t) =>
              (g === 'ballRespawned' ? t.event === 'BALL_RESPAWNED' : t.event === 'TICK' && t.guard === g) &&
              t.targets.some((x) => leaf(x) === a.to),
          ),
        );
        expect(found, `${p} → ${a.to} (${g})`).toBe(true);
      }
    }
  });
});

/** Ingresso sintetico del controllore (senza solver): atleta fermo, pallone sopra le mani. */
function syntheticInput(phase: PalleggioPhase, tick = 0): ControllerInput {
  const arm: ArmMeasure = { abd: 0.2, flex: 1.5, rot: 0, elbow: 1, abdRate: 0, flexRate: 0, rotRate: 0, elbowRate: 0 };
  return {
    tick,
    time: tick * 0.001,
    phase,
    ballPosition: { x: 0.08, y: 0, z: 2.0 },
    ballVelocity: { x: 0, y: 0, z: -3 },
    contacts: { samples: [] } as unknown as ControllerInput['contacts'],
    shoulderLeft: { x: 0, y: 0.2, z: 1.45 },
    shoulderRight: { x: 0, y: -0.2, z: 1.45 },
    headTop: { x: 0.05, y: 0, z: 1.8 },
    armPhaseStart: 0,
    armLeft: arm,
    armRight: arm,
    bodyPose: { x: 0, y: 0, yaw: 0 },
  };
}

const controller = (gesture?: PalleggioDefinition, cfg: SimulationConfig = DEFAULT_CONFIG) =>
  new JuggleController(cfg, {}, { x: 0.05, y: 0, z: 1.8 }, { x: 0.08, y: 0 }, undefined, undefined, gesture);

describe('consumo della definizione da parte del controllore', () => {
  it('postura del tronco e quota della posa di ricezione seguono i parametri del gesto', () => {
    const base = controller();
    expect(base.gesture).toBe(DEFAULT_CONFIG.palleggio);
    const outBase = base.compute(syntheticInput('anticipate'));
    expect(outBase.command.jointTargets['a_lombare_flex']).toBeCloseTo(-PALLEGGIO.params.posture.backLean, 12);

    const variant = derivePalleggio({ params: { posture: { backLean: 0.3 }, reception: { readyDrop: 0.1 } } });
    const ctl = controller(variant);
    expect(ctl.compute(syntheticInput('anticipate')).command.jointTargets['a_lombare_flex']).toBeCloseTo(-0.3, 12);

    // Posa di ricezione in risalita: palmi sotto la quota di presa del margine `readyDrop`.
    const { catchHeight, palmBelowBall } = PALLEGGIO.params.reception;
    const zReady = (c: JuggleController) => {
      c.reset();
      c.compute(syntheticInput('raising'));
      return c.gestureState.palmL!.z;
    };
    expect(zReady(base)).toBeCloseTo(catchHeight - palmBelowBall - 0.04, 12);
    expect(zReady(ctl)).toBeCloseTo(catchHeight - palmBelowBall - 0.1, 12);
  });

  it('le intenzioni delle fasi (tronco, presa, assistenza) sono lette dallo storyboard', () => {
    // Revisione della postura per definizione: a riposo il tronco resta in ricezione.
    const leanRest = derivePalleggio({ phases: { rest: { body: { trunk: 'receive' } } } });
    expect(controller().compute(syntheticInput('rest')).command.jointTargets['a_lombare_flex']).toBeCloseTo(0, 12);
    expect(controller(leanRest).compute(syntheticInput('rest')).command.jointTargets['a_lombare_flex']).toBeCloseTo(
      -PALLEGGIO.params.posture.backLean,
      12,
    );
    // Contatto: presa e assistenza richieste solo se lo storyboard le ammette.
    const c = controller();
    const out = c.compute(syntheticInput('contact'));
    expect(out.grip).toBe(true);
    expect(c.currentPlan).not.toBeNull();
    const noGrip = derivePalleggio({ phases: { contact: { interaction: { grip: false, assist: false } } } });
    const out2 = controller(noGrip).compute(syntheticInput('contact'));
    expect(out2.grip).toBe(false);
    expect(out2.horizontalAssist).toEqual({ x: 0, y: 0, z: 0 });
  });

  it('meccanica del colpo dai parametri: corse di frenata e di spinta', () => {
    const plan = (g?: PalleggioDefinition) => {
      const c = controller(g);
      c.compute(syntheticInput('contact'));
      return c.currentPlan!;
    };
    const a = plan();
    const b = plan(derivePalleggio({ params: { stroke: { cushionDepth: 0.2 } } }));
    expect(a.zLow).toBeCloseTo(2.0 - 0.1, 12);
    expect(b.zLow).toBeCloseTo(2.0 - 0.2, 12);
    // Mani ferme all'urto (nessuna discesa sincronizzata): la spinta parte subito dalla quota di
    // contatto e il rilascio è a `pushStroke` sopra di essa.
    const c = plan(derivePalleggio({ params: { stroke: { pushStroke: 0.25 } } }));
    expect(a.pushStarted).toBe(true);
    expect(a.zRel).toBeCloseTo(2.0 + 0.16, 12);
    expect(c.zRel).toBeCloseTo(2.0 + 0.25, 12);
    expect(c.vRel).toBeLessThan(a.vRel);
  });

  it('reset: stato del gesto identico a quello iniziale, anche dopo un ciclo', () => {
    const c = controller();
    for (const [i, p] of (['raising', 'anticipate', 'contact', 'push', 'release', 'lowering'] as const).entries()) {
      c.compute(syntheticInput(p, i));
    }
    expect(c.gestureState).not.toEqual(createGestureState());
    c.reset();
    expect(c.gestureState).toEqual(createGestureState());
    expect(c.zTarget).toBe(c.nominalTarget);
  });

  it('la variante non modifica la base né il controllore con la definizione di default', () => {
    const before = JSON.stringify(PALLEGGIO);
    const v = derivePalleggio({ params: { timing: { raiseDuration: 0.3 } } });
    expect(JSON.stringify(PALLEGGIO)).toBe(before);
    expect(v.params.timing.raiseDuration).toBe(0.3);
    expect(blendDuration(v, 'raising')).toBe(0.3);
    expect(blendDuration(PALLEGGIO, 'raising')).toBe(0.45);
    expect(blendDuration(PALLEGGIO, 'anticipate')).toBe(0);
    expect(palleggioMachineParams(v, 0.001).raiseTicks).toBe(300);
  });
});

describe('simulazione con il solver', () => {
  let mj: MainModule;
  beforeAll(async () => {
    mj = await loadSolver();
  });

  const run = (sim: Simulation, ticks: number) => {
    const h = createHash('sha256');
    for (let i = 0; i < ticks; i++) {
      sim.tick();
      if (i % 10 === 0) h.update(Buffer.from(Float64Array.from(sim.engine.qpos()).buffer));
    }
    return h.digest('hex');
  };

  it('variante di postura: l\'inclinazione misurata del tronco segue la definizione', () => {
    const leanAt = (cfg: SimulationConfig) => {
      const sim = new Simulation(mj, MODEL_XML, cfg);
      sim.start();
      const adr = sim.engine.model.jnt_qposadr[sim.engine.jointId('lombare_flex')];
      const samples: number[] = [];
      for (let i = 0; i < 3000; i++) {
        sim.tick();
        if (sim.status().phase === 'anticipate') samples.push(sim.engine.qpos()[adr]);
      }
      expect(sim.status().losses).toBe(0);
      sim.dispose();
      return samples.reduce((a, b) => a + b, 0) / samples.length;
    };
    const base = leanAt(DEFAULT_CONFIG);
    const deeper = leanAt({ ...DEFAULT_CONFIG, palleggio: derivePalleggio({ params: { posture: { backLean: 0.28 } } }) });
    expect(base).toBeCloseTo(-0.18, 1);
    expect(deeper).toBeCloseTo(-0.28, 1);
  });

  it('variante dei tempi: la risalita più breve cambia l\'esecuzione senza perdere il pallone', () => {
    const a = new Simulation(mj, MODEL_XML);
    const b = new Simulation(mj, MODEL_XML, {
      ...DEFAULT_CONFIG,
      palleggio: derivePalleggio({ params: { timing: { raiseDuration: 0.35 } } }),
    });
    a.start();
    b.start();
    expect(run(a, 4000)).not.toBe(run(b, 4000));
    expect(b.status().losses).toBe(0);
    expect(b.telemetry.cycles.size).toBeGreaterThanOrEqual(1);
    a.dispose();
    b.dispose();
  });

  it('isolamento tra atleti: definizioni immutabili, nessun oggetto di stato condiviso', () => {
    const sim = new Simulation(mj, MODEL_XML, DEFAULT_CONFIG, undefined, { players: 3 });
    sim.start();
    run(sim, 3000);
    const [p1, p2, p3] = sim.players;
    expect(p1.controller.gesture).toBe(DEFAULT_CONFIG.palleggio);
    expect(p2.controller.gesture.params.target.seed).toBe(PALLEGGIO.params.target.seed + 7919);
    expect(p3.controller.gesture.params.drift.seed).toBe(PALLEGGIO.params.drift.seed + 2 * 104729);
    for (const p of [p2, p3]) {
      expect(Object.isFrozen(p.controller.gesture.params.target)).toBe(true);
      expect(p.controller.gesture.phases.contact).toEqual(PALLEGGIO.phases.contact);
    }
    // Grafo degli oggetti dello stato del gesto: nessun riferimento in comune tra uomini.
    const refs = (root: unknown) => {
      const seen = new Set<object>();
      const walk = (o: unknown) => {
        if (typeof o !== 'object' || o === null || seen.has(o)) return;
        seen.add(o);
        Object.values(o).forEach(walk);
      };
      walk(root);
      return seen;
    };
    const states = sim.players.map((p) => refs((p.controller as unknown as { s: unknown }).s));
    for (let i = 0; i < states.length; i++) {
      for (let k = i + 1; k < states.length; k++) {
        expect([...states[i]].filter((o) => states[k].has(o))).toEqual([]);
      }
    }
    sim.dispose();
  });

  it('reset deterministico: dopo il reset la simulazione ripete esattamente una partita nuova', () => {
    const fresh = new Simulation(mj, MODEL_XML);
    fresh.start();
    const ref = run(fresh, 2500);
    fresh.dispose();
    const sim = new Simulation(mj, MODEL_XML);
    sim.start();
    run(sim, 1700); // a metà di un ciclo
    sim.reset();
    for (const p of sim.players) expect(p.controller.gestureState).toEqual(createGestureState());
    sim.start();
    expect(run(sim, 2500)).toBe(ref);
    sim.dispose();
  });
});
