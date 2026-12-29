// Fondamentale palleggio: contratto, storyboard consumato da controllore/statechart/locomozione,
// varianti derivate senza toccare il controllore, isolamento tra atleti e reset deterministico.
import { createHash } from 'node:crypto';
import { beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { loadSolver, MODEL_XML, PALLEGGIO_ONLY, JUMP_SET_ONLY } from './helpers';
import { blendDuration, validateFundamental } from '../src/fundamentals/contract';
import {
  derivePalleggio,
  PALLEGGIO,
  palleggioJump,
  palleggioSulPosto,
  reachablePhases,
  type PalleggioDefinition,
  type PalleggioPhase,
} from '../src/fundamentals/palleggio';
import { palleggioInterceptParams, palleggioMachineParams, palleggioPosture } from '../src/fundamentals/adapters';
import { JuggleController, type ArmMeasure, type ControllerInput } from '../src/controller/controller';
import { createGestureState } from '../src/controller/gestureState';
import { createSimMachine, jugglePhase, recoveryPhase, topState, type TickObservation } from '../src/machine/simMachine';
import { DEFAULT_CONFIG, type SimulationConfig } from '../src/model/config';
import { createSimActor, postureFor, Simulation } from '../src/sim/simulation';

const PHASES: PalleggioPhase[] = ['lowering', 'rest', 'raising', 'load', 'anticipate', 'contact', 'push', 'release', 'land', 'recover'];
/** Palleggio sul posto (prima di KDP-72): variante dello storyboard senza salto. */
const SUL_POSTO = palleggioSulPosto();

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
    // Provenienza: revisione video dichiarata, con distinzione tra stime dai fotogrammi e calibrazione.
    expect(PALLEGGIO.source).toMatch(/KDP-72/);
    expect(PALLEGGIO.source).toMatch(/Calibrazione/);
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
      durationTicks: {
        lowerDuration: 450,
        raiseDuration: 450,
        prepMargin: 250,
        contactGoal: 120,
        contactTimeout: 200,
        retractDecay: 50,
        horizontalBlend: 30,
        loadDuration: 400,
        airTime: 320,
        landDuration: 240,
        highHold: 450,
        highBlend: 120,
        followDuration: 100,
        legBlend: 300,
      },
      raiseLead: 0.45 + 0.25,
      jumpLead: 0.4 + 0.32 / 2 - 0.03,
      restWindow: 0.45 + 0.45 + 0.25,
    });
    // Quota di contatto in salto: presa da fermi + elevazione del bacino al contatto (g·T²/8 - g·c²/2).
    const g = 9.81;
    const j = palleggioJump(PALLEGGIO, g);
    expect(j.enabled).toBe(true);
    expect(j.takeoffSpeed).toBeCloseTo((g * 0.32) / 2, 12);
    expect(j.rise).toBeCloseTo((g * 0.32 * 0.32) / 8, 12);
    expect(j.contactLift).toBeCloseTo(j.rise - 0.5 * g * 0.03 * 0.03, 12);
    expect(palleggioInterceptParams(PALLEGGIO, g).catchHeight).toBeCloseTo(2.08 + j.contactLift, 12);
    // Senza fasi di salto raggiungibili: nessuna elevazione, quota di presa da fermi.
    expect(reachablePhases(SUL_POSTO)).not.toContain('load');
    expect(palleggioJump(SUL_POSTO, g).enabled).toBe(false);
    expect(palleggioInterceptParams(SUL_POSTO, g)).toEqual({ catchHeight: 2.08 });
  });

  it('postura di locomozione per fase letta dallo storyboard', () => {
    const expected: Record<PalleggioPhase, string> = {
      lowering: 'run',
      rest: 'run',
      recover: 'run',
      raising: 'receive',
      load: 'receive',
      anticipate: 'receive',
      land: 'receive',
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
});

// --- Statechart compilata dallo storyboard: fase iniziale e avanzamenti nominali consumati ---------------

const obs = (o: Partial<TickObservation>): TickObservation => ({
  tick: 0,
  time: 0,
  ballZ: 3,
  ballVz: -1,
  handBall: false,
  grip: false,
  ballFloor: false,
  releaseReady: false,
  timeToCatch: 5,
  catchUnreachable: false,
  gait: { support: 'sx', stanceProgress: 0.1 },
  ...o,
});

/** Attore reale (`createSimActor`) per una definizione, avviato e in `running`. */
function actorFor(def: PalleggioDefinition = PALLEGGIO) {
  const a = createSimActor({ ...PALLEGGIO_ONLY, palleggio: def });
  a.send({ type: 'LOADED' });
  a.send({ type: 'START' });
  let t = 0;
  return {
    actor: a,
    phase: () => jugglePhase(a.getSnapshot().value),
    /** Invia `n` tick consecutivi con la stessa osservazione; restituisce la fase finale. */
    tick: (o: Partial<TickObservation> = {}, n = 1) => {
      for (let i = 0; i < n; i++) {
        t++;
        a.send({ type: 'TICK', obs: obs({ tick: t, time: t * DEFAULT_CONFIG.dt, ...o }) });
      }
      return jugglePhase(a.getSnapshot().value);
    },
    get t() {
      return t;
    },
  };
}

/** Pallone lontano dalle mani, impatto previsto oltre il tempo di preparazione (nessun evento). */
const FAR = { timeToCatch: 5 };
/** Impatto vicino e raggiungibile: `catchSoon`. */
const SOON = { timeToCatch: 0.5 };

describe('statechart compilata dallo storyboard (attore)', () => {
  it('fase iniziale dalla definizione: base in risalita, variante a riposo', () => {
    expect(actorFor().phase()).toBe('raising');
    const v = derivePalleggio({ initial: 'rest' });
    const r = actorFor(v);
    expect(r.phase()).toBe('rest');
    // Dalla variante: in `rest` la risalita parte solo con `catchSoon`, come nello storyboard.
    expect(r.tick(FAR, 100)).toBe('rest');
    expect(r.tick(SOON)).toBe('raising');
    expect(r.actor.getSnapshot().context.armStartTick).toBe(r.t);
  });

  it('avanzamenti rimossi o modificati cambiano davvero le transizioni', () => {
    // rest.advance = []: il riposo non risale più, anche con impatto imminente (base: risale).
    const base = actorFor(derivePalleggio({ initial: 'rest' }));
    expect(base.tick(SOON)).toBe('raising');
    const stay = actorFor(derivePalleggio({ initial: 'rest', phases: { rest: { advance: [] } } }));
    expect(stay.tick(SOON, 2000)).toBe('rest');

    // Risalita più breve per durata nominale diversa: anticipate dopo contactGoal (120 tick), non 450.
    const short = actorFor(
      derivePalleggio({
        phases: {
          raising: {
            advance: [
              { to: 'lowering', when: { kind: 'event', event: 'standDown' } },
              { to: 'anticipate', when: { kind: 'elapsed', duration: 'contactGoal' } },
            ],
          },
        },
      }),
    );
    expect(short.tick(FAR, 119)).toBe('raising');
    expect(short.tick(FAR)).toBe('anticipate');
    // Base (salto): la risalita non ha uscite temporizzate, il caricamento parte con `jumpSoon`.
    // Impatto non abbastanza lontano per scendere a riposo (restWindow falso): mani alte in attesa.
    const ref = actorFor();
    expect(ref.tick({ timeToCatch: 1.0 }, 2000)).toBe('raising');
    // Impatto lontano: `restWindow` → le braccia scendono (riposo e corsa per l'inseguimento).
    const far = actorFor();
    expect(far.tick(FAR)).toBe('lowering');
    expect(ref.tick({ timeToCatch: 0.36 })).toBe('load');
    expect(ref.tick({ timeToCatch: 0.3 }, 399)).toBe('load');
    expect(ref.tick({ timeToCatch: 0.1 })).toBe('anticipate');
    // Sul posto (variante): anticipate dopo raiseDuration, come prima di KDP-72.
    const onPlace = actorFor(SUL_POSTO);
    expect(onPlace.tick(FAR, 449)).toBe('raising');
    expect(onPlace.tick(FAR)).toBe('anticipate');

    // Avanzamento temporizzato nuovo: dal riposo alla risalita dopo lowerDuration, senza catchSoon.
    const timed = actorFor(
      derivePalleggio({ initial: 'rest', phases: { rest: { advance: [{ to: 'raising', when: { kind: 'elapsed', duration: 'lowerDuration' } }] } } }),
    );
    expect(timed.tick(FAR, 449)).toBe('rest');
    expect(timed.tick(FAR)).toBe('raising');

    // Ordine di precedenza dallo storyboard: in discesa, fine discesa prima di catchSoon.
    const order = (first: 'rest' | 'raising') => {
      const adv = [
        { to: 'raising' as const, when: { kind: 'event' as const, event: 'catchSoon' as const } },
        { to: 'rest' as const, when: { kind: 'elapsed' as const, duration: 'lowerDuration' as const } },
      ];
      const a = actorFor(derivePalleggio({ initial: 'lowering', phases: { lowering: { advance: first === 'raising' ? adv : [adv[1], adv[0]] } } }));
      a.tick(FAR, 449);
      return a.tick(SOON);
    };
    expect(order('raising')).toBe('raising');
    expect(order('rest')).toBe('rest');
  });

  it('sicurezza preservata: contatto, perdita e timeout prevalgono sugli avanzamenti nominali', () => {
    const v = derivePalleggio({
      initial: 'rest',
      phases: { rest: { advance: [{ to: 'raising', when: { kind: 'elapsed', duration: 'contactGoal' } }] } },
    });
    // Contatto reale nello stesso tick in cui scadrebbe la durata: vince il contatto.
    const c = actorFor(v);
    c.tick(FAR, 119);
    expect(c.tick({ ...FAR, handBall: true, grip: true, ballVz: -2 })).toBe('contact');
    // Contatto oltre il timeout: pallone perso, recupero.
    c.tick({ handBall: true, grip: true, ballVz: -1 }, 200);
    expect(c.tick({ handBall: true, grip: true, ballVz: -1 })).toBe('recover');
    expect(c.actor.getSnapshot().context.lossReason).toBe('contactTimeout');
    // Pallone mancato con avanzamenti vuoti: perdita comunque rilevata.
    const m = actorFor(derivePalleggio({ initial: 'rest', phases: { rest: { advance: [] } } }));
    expect(m.tick({ ballZ: 1.0, ballVz: -4 })).toBe('recover');
    expect(m.actor.getSnapshot().context.lossReason).toBe('missed');
    // A terra durante una fase nominale temporizzata: recupero sul pavimento.
    const f = actorFor(v);
    f.tick(FAR, 119);
    expect(f.tick({ ...FAR, ballFloor: true, ballZ: 0.12 })).toBe('recover');
    expect(recoveryPhase(f.actor.getSnapshot().value)).toBe('grounded');
    expect(topState(f.actor.getSnapshot().value)).toBe('running');
  });

  it('varianti non supportate o incompatibili con gli invarianti sono rifiutate', () => {
    const ev = (event: 'catchSoon' | 'handBall' | 'noHandBall') => ({ kind: 'event' as const, event });
    // Fase iniziale con il pallone nelle mani o perso.
    expect(() => derivePalleggio({ initial: 'contact' })).toThrow(/fase iniziale «contact» non supportata/);
    expect(() => derivePalleggio({ initial: 'recover' })).toThrow(/fase iniziale «recover» non supportata/);
    // Avanzamento nominale verso una fase con il pallone nelle mani.
    expect(() => derivePalleggio({ phases: { rest: { advance: [{ to: 'push', when: ev('catchSoon') }] } } })).toThrow(
      /verso «push» non supportato/,
    );
    // Avanzamento nominale da una fase di gestione.
    expect(() =>
      derivePalleggio({
        phases: { release: { advance: [{ to: 'lowering', when: ev('noHandBall') }, { to: 'rest', when: { kind: 'elapsed', duration: 'lowerDuration' } }] } },
      }),
    ).toThrow(/fase «release»: avanzamento nominale/);
    // Auto-transizione.
    expect(() => derivePalleggio({ phases: { rest: { advance: [{ to: 'rest', when: ev('catchSoon') }] } } })).toThrow(/auto-transizione/);
    // Transizioni fisiche rimosse, aggiunte o deviate.
    expect(() => derivePalleggio({ phases: { anticipate: { advance: [] } } })).toThrow(/fase «anticipate»: transizioni fisiche non modificabili/);
    expect(() => derivePalleggio({ phases: { rest: { advance: [{ to: 'contact', when: ev('handBall') }] } } })).toThrow(
      /fase «rest»: transizioni fisiche/,
    );
    expect(() => derivePalleggio({ phases: { release: { advance: [{ to: 'push', when: ev('noHandBall') }] } } })).toThrow(
      /uscita dopo il rilascio verso «push»/,
    );
    expect(() => derivePalleggio({ phases: { release: { advance: [{ to: 'land', when: ev('catchSoon') }] } } })).toThrow(
      /fase «release»/,
    );
    // Parametri del salto incoerenti.
    expect(() => derivePalleggio({ params: { jump: { descentFraction: 1.2 } } })).toThrow(/descentFraction/);
    expect(() => derivePalleggio({ params: { jump: { contactBeforeApex: 0.5 } } })).toThrow(/contactBeforeApex/);
    expect(() => derivePalleggio({ params: { timing: { airTime: 0 } } })).toThrow(/airTime/);
    // Definizione costruita a mano senza `derivePalleggio`: la statechart la rifiuta comunque.
    const manual = { ...PALLEGGIO, initial: 'push' } as PalleggioDefinition;
    expect(() => createSimMachine(manual)).toThrow(/non supportato dalla statechart/);
    expect(() => createSimActor({ ...PALLEGGIO_ONLY, palleggio: manual })).toThrow(/fase iniziale «push»/);
    // Uscita dopo il rilascio verso una fase libera diversa: supportata e compilata nella statechart.
    const toRest = actorFor(derivePalleggio({ phases: { release: { advance: [{ to: 'rest', when: ev('noHandBall') }] } } }));
    toRest.tick({ handBall: true, ballVz: -3 });
    toRest.tick({ grip: true, ballVz: 0.1 });
    expect(toRest.tick({ grip: true, ballVz: 8, releaseReady: true })).toBe('release');
    expect(toRest.tick({ ballVz: 8, timeToCatch: 1.8 })).toBe('rest');
    const toLand = actorFor();
    toLand.tick({ handBall: true, ballVz: -3 });
    toLand.tick({ grip: true, ballVz: 0.1 });
    toLand.tick({ grip: true, ballVz: 8, releaseReady: true });
    expect(toLand.tick({ ballVz: 8, timeToCatch: 1.8 })).toBe('land');
    // La base resta valida e la statechart di riferimento è unica per definizione.
    expect(createSimMachine(PALLEGGIO)).toBe(createSimMachine(PALLEGGIO));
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
    // Salto: tronco prevalentemente verticale (aerialLean), molto meno inclinato della ricezione a terra.
    const outBase = base.compute(syntheticInput('anticipate'));
    expect(outBase.command.jointTargets['a_lombare_flex']).toBeCloseTo(-PALLEGGIO.params.posture.aerialLean, 12);
    expect(PALLEGGIO.params.posture.aerialLean).toBeLessThan(PALLEGGIO.params.posture.backLean / 3);
    expect(controller(SUL_POSTO).compute(syntheticInput('anticipate')).command.jointTargets['a_lombare_flex']).toBeCloseTo(
      -PALLEGGIO.params.posture.backLean,
      12,
    );

    const variant = derivePalleggio({ params: { posture: { aerialLean: 0.3 }, reception: { readyDrop: 0.1 } } });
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

  it('blend del tronco in fasi diverse da toRest/toReady: parte dall\'inclinazione d\'ingresso, continua', () => {
    const lean = (c: JuggleController, phase: PalleggioPhase, tick: number, start: number) =>
      -c.compute({ ...syntheticInput(phase, tick), armPhaseStart: start * 0.001 }).command.jointTargets['a_lombare_flex'] /
      PALLEGGIO.params.posture.backLean;
    // Riposo con blend (tronco eretto) raggiunto direttamente dall'anticipazione (tronco inclinato),
    // es. avanzamento `standDown` → rest: l'ultima acquisizione toRest/toReady (risalita, tronco eretto)
    // è obsoleta e prima della correzione il tronco saltava subito a 0.
    const restBlend = derivePalleggio(
      {
      phases: {
        rest: { blend: 'lowerDuration' },
        anticipate: {
          advance: [
            { to: 'rest', when: { kind: 'event', event: 'standDown' } },
            { to: 'contact', when: { kind: 'event', event: 'handBall' } },
          ],
        },
      },
      },
      SUL_POSTO,
    );
    const c = controller(restBlend);
    for (let t = 0; t <= 450; t++) lean(c, 'raising', t, 0);
    for (let t = 451; t <= 500; t++) expect(lean(c, 'anticipate', t, 451)).toBeCloseTo(1, 12);
    const first = lean(c, 'rest', 501, 501);
    expect(first).toBeCloseTo(1, 12); // continuità all'ingresso
    let prev = first;
    for (let t = 502; t <= 501 + 450; t++) {
      const l = lean(c, 'rest', t, 501);
      expect(l).toBeLessThanOrEqual(prev + 1e-12); // discesa monotona, senza salti
      expect(prev - l).toBeLessThan(0.01);
      prev = l;
    }
    expect(prev).toBeCloseTo(0, 12);

    // Contatto con blend verso il tronco eretto, entrato da una risalita interrotta a metà.
    const contactBlend = derivePalleggio({ phases: { contact: { blend: 'contactGoal', body: { trunk: 'upright' } } } }, SUL_POSTO);
    const k = controller(contactBlend);
    let mid = 0;
    for (let t = 0; t <= 225; t++) mid = lean(k, 'raising', t, 0);
    expect(mid).toBeGreaterThan(0.3);
    expect(mid).toBeLessThan(0.7);
    expect(lean(k, 'contact', 226, 226)).toBeCloseTo(mid, 12);
    expect(lean(k, 'contact', 226 + 120, 226)).toBeCloseTo(0, 12);
  });

  it('la variante non modifica la base né il controllore con la definizione di default', () => {
    const before = JSON.stringify(PALLEGGIO);
    const v = derivePalleggio({ params: { timing: { raiseDuration: 0.3 } } });
    expect(JSON.stringify(PALLEGGIO)).toBe(before);
    expect(v.params.timing.raiseDuration).toBe(0.3);
    expect(blendDuration(v, 'raising')).toBe(0.3);
    expect(blendDuration(PALLEGGIO, 'raising')).toBe(0.45);
    expect(blendDuration(PALLEGGIO, 'anticipate')).toBe(0);
    expect(palleggioMachineParams(v, 0.001).durationTicks.raiseDuration).toBe(300);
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
        if (sim.status().phase === 'contact') samples.push(sim.engine.qpos()[adr]);
      }
      expect(sim.status().losses).toBe(0);
      sim.dispose();
      return samples.reduce((a, b) => a + b, 0) / samples.length;
    };
    // Salto (base): tronco quasi verticale al contatto; sul posto: inclinato di backLean (0,18 rad).
    const base = leanAt(DEFAULT_CONFIG);
    const onPlace = leanAt({ ...PALLEGGIO_ONLY, palleggio: SUL_POSTO });
    const deeper = leanAt({ ...PALLEGGIO_ONLY, palleggio: derivePalleggio({ params: { posture: { aerialLean: 0.15 } } }) });
    expect(Math.abs(base)).toBeLessThan(0.07);
    expect(onPlace).toBeCloseTo(-0.18, 1);
    expect(deeper).toBeCloseTo(-0.15, 1);
  });

  it('variante dei tempi: la risalita più breve cambia l\'esecuzione senza perdere il pallone', () => {
    const a = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
    const b = new Simulation(mj, MODEL_XML, {
      ...PALLEGGIO_ONLY,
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

  it('fase iniziale e avanzamenti della variante consumati dalla simulazione completa', () => {
    // Avvio a riposo: le braccia risalgono solo con l'impatto imminente, il palleggio prosegue.
    const sim = new Simulation(mj, MODEL_XML, { ...PALLEGGIO_ONLY, palleggio: derivePalleggio({ initial: 'rest' }) });
    sim.start();
    expect(sim.status().phase).toBe('rest');
    const seen = new Set<string>();
    for (let i = 0; i < 5000; i++) {
      sim.tick();
      seen.add(String(sim.status().phase));
    }
    expect(seen).toContain('raising');
    expect(seen).toContain('release');
    expect(sim.status().losses).toBe(0);
    sim.dispose();
    // Riposo senza risalita: dopo il primo rilancio le braccia non tornano in ricezione, la palla è
    // persa e recuperata; nessun errore né presa senza contatto (sicurezza invariata).
    const stuck = new Simulation(mj, MODEL_XML, {
      ...PALLEGGIO_ONLY,
      palleggio: derivePalleggio({ phases: { rest: { advance: [] } } }),
    });
    stuck.start();
    let gripWithoutHands = 0;
    for (let i = 0; i < 8000; i++) {
      stuck.tick();
      const st = stuck.status();
      if (st.phase === 'rest' && stuck.players[0].controller.currentPlan) gripWithoutHands++;
    }
    expect(stuck.status().losses).toBeGreaterThanOrEqual(1);
    expect(stuck.status().state).toBe('running');
    expect(gripWithoutHands).toBe(0);
    stuck.dispose();
  });

  it('isolamento tra atleti: definizioni immutabili, nessun oggetto di stato condiviso', () => {
    const sim = new Simulation(mj, MODEL_XML, JUMP_SET_ONLY, undefined, { players: 3 });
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
    const fresh = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
    fresh.start();
    const ref = run(fresh, 2500);
    fresh.dispose();
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
    sim.start();
    run(sim, 1700); // a metà di un ciclo
    sim.reset();
    for (const p of sim.players) expect(p.controller.gestureState).toEqual(createGestureState());
    sim.start();
    expect(run(sim, 2500)).toBe(ref);
    sim.dispose();
  });
});
