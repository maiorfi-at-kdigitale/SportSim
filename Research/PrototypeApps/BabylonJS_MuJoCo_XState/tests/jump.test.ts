// Palleggio in salto (KDP-72): profilo verticale del corpo, consumo dello storyboard da parte di
// controllore e statechart, contatto reale in volo nel solver, ripetizioni ravvicinate a mani alte,
// varianti, reset, indipendenza tra atleti, recupero della palla e passaggi preservati.
import { createHash } from 'node:crypto';
import { beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { loadSolver, MODEL_XML } from './helpers';
import { derivePalleggio, PALLEGGIO, palleggioJump, palleggioSulPosto, type PalleggioDefinition } from '../src/fundamentals/palleggio';
import { jumpAt, jumpDuration, jumpProfile, standHipHeight } from '../src/controller/jump';
import { HIP_HEIGHT0 } from '../src/controller/gait';
import { JuggleController, type ArmMeasure, type ControllerInput } from '../src/controller/controller';
import { createGestureState } from '../src/controller/gestureState';
import { DEFAULT_CONFIG, type SimulationConfig } from '../src/model/config';
import { Simulation } from '../src/sim/simulation';

const g = DEFAULT_CONFIG.gravity;
const T = PALLEGGIO.params.timing;
const J = PALLEGGIO.params.jump;

describe('profilo verticale del salto', () => {
  it('caricamento → spinta → volo balistico → atterraggio ammortizzato, continuo in quota e velocità', () => {
    const j = palleggioJump(PALLEGGIO, g);
    const L1 = T.loadDuration * J.descentFraction;
    const bounds = [L1, T.loadDuration, T.loadDuration + T.airTime, jumpDuration(PALLEGGIO)];
    const eps = 1e-7;
    for (const b of bounds) {
      const a = jumpProfile(b - eps, PALLEGGIO, g);
      const c = jumpProfile(b + eps, PALLEGGIO, g);
      expect(Math.abs(a.lift - c.lift)).toBeLessThan(1e-5);
      expect(Math.abs(a.vel - c.vel)).toBeLessThan(1e-4);
    }
    const stages = [0.01, L1 + 0.01, T.loadDuration + 0.01, T.loadDuration + T.airTime + 0.01, jumpDuration(PALLEGGIO) + 0.01].map(
      (t) => jumpProfile(t, PALLEGGIO, g).stage,
    );
    expect(stages).toEqual(['descent', 'push', 'air', 'land', 'stand']);
    // Accosciata del caricamento alla profondità dichiarata; stacco a v0 = g·airTime/2.
    expect(jumpProfile(L1, PALLEGGIO, g).lift).toBeCloseTo(-J.loadDepth, 9);
    expect(jumpProfile(T.loadDuration, PALLEGGIO, g).vel).toBeCloseTo(j.takeoffSpeed, 9);
    // Volo: accelerazione -g, apice g·T²/8 a metà volo, atterraggio alla quota di stacco con -v0.
    const tf = (x: number) => T.loadDuration + x;
    const h = 1e-4;
    const acc = (jumpProfile(tf(0.1) + h, PALLEGGIO, g).vel - jumpProfile(tf(0.1) - h, PALLEGGIO, g).vel) / (2 * h);
    expect(acc).toBeCloseTo(-g, 6);
    expect(jumpProfile(tf(T.airTime / 2), PALLEGGIO, g).lift).toBeCloseTo(j.rise, 9);
    expect(jumpProfile(tf(T.airTime / 2 - J.contactBeforeApex), PALLEGGIO, g).lift).toBeCloseTo(j.contactLift, 9);
    expect(jumpProfile(tf(T.airTime) - 1e-9, PALLEGGIO, g).vel).toBeCloseTo(-j.takeoffSpeed, 6);
    // Ammortizzazione: il bacino scende sotto la quota d'appoggio e risale fermo.
    let minLand = 0;
    for (let t = tf(T.airTime); t < jumpDuration(PALLEGGIO); t += 0.001) minLand = Math.min(minLand, jumpProfile(t, PALLEGGIO, g).lift);
    expect(minLand).toBeLessThan(-0.03);
    expect(jumpProfile(jumpDuration(PALLEGGIO), PALLEGGIO, g).vel).toBe(0);
    // In appoggio il bacino non scende più in fretta della caduta libera (discesa e ammortizzazione).
    let maxDown = 0;
    for (let t = 0; t < T.loadDuration; t += 0.001) {
      maxDown = Math.max(maxDown, -(jumpProfile(t + 1e-4, PALLEGGIO, g).vel - jumpProfile(t, PALLEGGIO, g).vel) / 1e-4);
    }
    expect(maxDown).toBeLessThan(g);
    expect(() => derivePalleggio({ params: { jump: { loadDepth: 0.3 } } })).toThrow(/discesa troppo rapida/);
  });

  it('gambe: ginocchia flesse nel caricamento, gamba dello stacco conservata in volo, bacino sullo slide root_z', () => {
    const ath = DEFAULT_CONFIG.athlete;
    const stand = jumpAt(10, PALLEGGIO, ath, g);
    const crouch = jumpAt(T.loadDuration * J.descentFraction, PALLEGGIO, ath, g);
    const apex = jumpAt(T.loadDuration + T.airTime / 2, PALLEGGIO, ath, g);
    expect(crouch.left.knee).toBeGreaterThan(stand.left.knee + 0.5);
    expect(crouch.rootZ).toBeCloseTo(standHipHeight(ath) - J.loadDepth - HIP_HEIGHT0, 9);
    expect(apex.rootZ).toBeCloseTo(standHipHeight(ath) + palleggioJump(PALLEGGIO, g).rise - HIP_HEIGHT0, 9);
    // In volo la gamba non si allunga verso il suolo: i piedi salgono con il bacino.
    expect(apex.left.knee).toBeGreaterThan(0.2);
    expect(apex.left).toEqual(apex.right);
  });
});

/** Ingresso sintetico del controllore (senza solver). */
function input(phase: ControllerInput['phase'], tick: number, ball = { z: 3.0, vz: -3 }): ControllerInput {
  const arm: ArmMeasure = { abd: 0.2, flex: 1.5, rot: 0, elbow: 1, abdRate: 0, flexRate: 0, rotRate: 0, elbowRate: 0 };
  return {
    tick,
    time: tick * 0.001,
    phase,
    ballPosition: { x: 0.08, y: 0, z: ball.z },
    ballVelocity: { x: 0, y: 0, z: ball.vz },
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

const ctl = (gesture: PalleggioDefinition = PALLEGGIO, cfg: SimulationConfig = DEFAULT_CONFIG) =>
  new JuggleController(cfg, {}, { x: 0.05, y: 0, z: 1.8 }, { x: 0.08, y: 0 }, undefined, undefined, gesture);

describe('controllore: gambe e mani dallo storyboard', () => {
  /** Pallone in caduta libera che raggiunge la quota di contatto in salto dopo `tc` secondi. */
  const ballFor = (tc: number) => {
    const zc = PALLEGGIO.params.reception.catchHeight + palleggioJump(PALLEGGIO, g).contactLift;
    const vz = -1;
    return { z: zc - vz * tc + 0.5 * g * tc * tc, vz };
  };

  it('l\'ingresso in `load` avvia il salto: root_z segue il profilo, le mani salgono con il corpo', () => {
    const c = ctl();
    for (let t = 0; t < 100; t++) c.compute(input('raising', t));
    expect(c.jumpStage).toBeNull();
    const lead = palleggioJump(PALLEGGIO, g).lead;
    const b0 = ballFor(lead);
    c.compute({ ...input('load', 100, b0), armPhaseStart: 0.1 });
    expect(c.jumpStage).toBe('descent');
    const zAt: number[] = [];
    let lift = 0;
    const L = Math.round(T.loadDuration * 1000);
    for (let t = 101; t <= 100 + L + 100; t++) {
      const out = c.compute({ ...input(t <= 100 + L ? 'load' : 'anticipate', t), armPhaseStart: (t <= 100 + L ? 100 : 101 + L) * 0.001 });
      zAt.push(out.command.jointTargets['a_root_z']);
      lift = out.bodyLift;
    }
    // Dopo la transizione dalla corsa, il riferimento del bacino coincide con il profilo del salto.
    const prof = jumpAt((100 + L + 100) * 0.001 - 0.1, PALLEGGIO, DEFAULT_CONFIG.athlete, g);
    expect(c.jumpStage).toBe('air');
    expect(lift).toBeCloseTo(prof.profile.lift, 3);
    expect(Math.min(...zAt)).toBeLessThan(standHipHeight(DEFAULT_CONFIG.athlete) - HIP_HEIGHT0 - 0.09);
    // Mani nella posa di ricezione solidale con il corpo: palmi più alti della posa a terra dell'elevazione.
    const st = c.gestureState;
    expect(st.antZ ?? st.palmL!.z).toBeGreaterThan(PALLEGGIO.params.reception.catchHeight - PALLEGGIO.params.reception.palmBelowBall - 0.04);
  });

  it('caricamento in ritardo: la discesa si accorcia per tenere il contatto nella fase ascendente', () => {
    const late = ctl();
    late.compute(input('raising', 0));
    const L1 = T.loadDuration * J.descentFraction;
    late.compute({ ...input('load', 1, ballFor(palleggioJump(PALLEGGIO, g).lead - 0.08)), armPhaseStart: 0.001 });
    expect(late.gestureState.jumpStart).toBeCloseTo(0.001 - 0.08, 9);
    const veryLate = ctl();
    veryLate.compute(input('raising', 0));
    veryLate.compute({ ...input('load', 1, ballFor(0.05)), armPhaseStart: 0.001 });
    expect(veryLate.gestureState.jumpStart).toBeCloseTo(0.001 - L1, 9);
  });

  it('il volo non si interrompe: con `legs: run` (es. palla persa) si completa l\'atterraggio, poi corsa', () => {
    const c = ctl();
    c.compute(input('raising', 0));
    let t = 1;
    c.compute({ ...input('load', t, ballFor(palleggioJump(PALLEGGIO, g).lead)), armPhaseStart: 0.001 });
    for (t = 2; t < Math.round(T.loadDuration * 1000) + 60; t++) c.compute({ ...input('load', t), armPhaseStart: 0.001 });
    expect(c.jumpStage).toBe('air');
    const stages = new Set<string | null>();
    for (; t < 1500; t++) {
      c.compute({ ...input('recover', t), armPhaseStart: 0.3 });
      stages.add(c.jumpStage);
    }
    expect([...stages]).toEqual(['air', 'land', null]);
  });

  it('palleggio sul posto (variante): nessun salto, gambe sempre in corsa', () => {
    const c = ctl(palleggioSulPosto());
    for (const [t, p] of (['raising', 'anticipate', 'contact', 'push', 'release', 'lowering'] as const).entries()) {
      c.compute(input(p, t));
      expect(c.jumpStage).toBeNull();
    }
  });

  it('reset: anche a metà volo lo stato del gesto torna quello iniziale', () => {
    const c = ctl();
    c.compute(input('raising', 0));
    c.compute({ ...input('load', 1, ballFor(palleggioJump(PALLEGGIO, g).lead)), armPhaseStart: 0.001 });
    for (let t = 2; t < Math.round(T.loadDuration * 1000) + 80; t++) c.compute({ ...input('load', t), armPhaseStart: 0.001 });
    expect(c.jumpStage).toBe('air');
    c.reset();
    expect(c.gestureState).toEqual(createGestureState());
    expect(c.jumpStage).toBeNull();
  });
});

// --- Solver reale ---------------------------------------------------------------------------------

let mj: MainModule;
beforeAll(async () => {
  mj = await loadSolver();
});

interface ContactSample {
  stage: string | null;
  feet: string;
  rootZ: number;
  lumbar: number;
  grippedBefore: boolean;
}

/** Esegue `seconds` e raccoglie, per l'uomo `who`, i campioni all'ingresso in `contact` e metriche di fase. */
function observe(sim: Simulation, seconds: number, who = 0) {
  const e = sim.engine;
  const pl = sim.players[who];
  const pre = pl.prefix;
  const rz = e.model.jnt_qposadr[e.jointId(`${pre}root_z`)];
  const lb = e.model.jnt_qposadr[e.jointId(`${pre}lombare_flex`)];
  const palms = ['palmo_sx', 'palmo_dx'].map((n) => e.siteId(pre + n));
  const contacts: ContactSample[] = [];
  let prev = pl.phase;
  let gripOutside = 0;
  /** Spostamento orizzontale massimo del bacino durante un volo, rispetto allo stacco [m]. */
  let maxAirShift = 0;
  let takeoff: { x: number; y: number } | null = null;
  let landPalmMin = Infinity;
  let maxRootZ = -Infinity;
  let teleport = 0;
  let gen = sim.ballGeneration;
  let p0 = e.ballPosition();
  const phasesBetween: string[][] = [[]];
  const n = Math.round(seconds / sim.config.dt);
  for (let i = 0; i < n; i++) {
    expect(sim.tick()).toBe(true);
    const ph = pl.phase;
    const q = e.qpos();
    maxRootZ = Math.max(maxRootZ, q[rz]);
    if (ph === 'contact' && prev !== 'contact') {
      contacts.push({ stage: pl.controller.jumpStage, feet: pl.feet, rootZ: q[rz], lumbar: q[lb], grippedBefore: false });
      phasesBetween.push([]);
    } else if (ph && ph !== prev) phasesBetween[phasesBetween.length - 1].push(ph);
    // Presa solo dopo contatto reale e solo nelle fasi di gestione.
    if (e.gripActiveFor ? e.gripActiveFor(who) : e.gripActive) if (ph !== 'contact' && ph !== 'push') gripOutside++;
    if (pl.controller.airborne) {
      const b = pl.root.measuredPose();
      takeoff ??= { x: b.x, y: b.y };
      maxAirShift = Math.max(maxAirShift, Math.hypot(b.x - takeoff.x, b.y - takeoff.y));
    } else takeoff = null;
    if (ph === 'land') for (const s of palms) landPalmMin = Math.min(landPalmMin, e.sitePosition(s).z);
    // Pallone mai teletrasportato: spostamento per passo coerente con la velocità (salvo nuova palla).
    const p = e.ballPosition();
    const bv = e.ballVelocity();
    if (sim.ballGeneration === gen) {
      const d = Math.hypot(p.x - p0.x, p.y - p0.y, p.z - p0.z);
      if (d > Math.hypot(bv.x, bv.y, bv.z) * sim.config.dt + 0.01) teleport++;
    }
    gen = sim.ballGeneration;
    p0 = p;
    prev = ph;
  }
  return { contacts, gripOutside, maxAirShift, landPalmMin, maxRootZ, teleport, phasesBetween };
}

describe('palleggio in salto nel solver', () => {
  it('ogni contatto reale avviene in volo, con il corpo elevato e il tronco quasi verticale', () => {
    const sim = new Simulation(mj, MODEL_XML);
    sim.start();
    const o = observe(sim, 12);
    expect(sim.status().losses).toBe(0);
    expect(o.contacts.length).toBeGreaterThanOrEqual(6);
    const standZ = standHipHeight(DEFAULT_CONFIG.athlete) - HIP_HEIGHT0;
    const lift = palleggioJump(PALLEGGIO, g).contactLift;
    for (const c of o.contacts) {
      expect(c.stage).toBe('air');
      // Piedi staccati secondo i contatti del solver, bacino misurato all'elevazione prevista.
      expect(c.feet).toBe('none');
      expect(c.rootZ - standZ).toBeGreaterThan(lift - 0.04);
      expect(Math.abs(c.lumbar)).toBeLessThan(0.07);
    }
    // Presa solo in contatto/spinta, nessuna traslazione del bacino in volo (solo oscillazioni di
    // pochi mm per le reazioni delle braccia), nessun teletrasporto del pallone.
    expect(o.gripOutside).toBe(0);
    expect(o.maxAirShift).toBeLessThan(0.02);
    expect(o.teleport).toBe(0);
    expect(sim.flightAssistViolations).toBe(0);
    // Atterraggio con le mani alte (sopra la testa: ~1,8 m).
    expect(o.landPalmMin).toBeGreaterThan(1.75);
    // Contatto breve (nessuna presa anticipata o prolungata) e rilancio sul target.
    for (const c of sim.telemetry.cycles.toArray()) {
      expect(c.contactDuration).toBeLessThan(0.15);
      expect(Math.abs(c.apexError)).toBeLessThan(0.25);
    }
    sim.dispose();
  });

  it('ripetizioni ravvicinate (palla bassa): mani alte tra un contatto e l\'altro, ogni contatto in volo', () => {
    const close = derivePalleggio({ params: { target: { headMultiple: 0.7, sigma: 0.05, maxDeviation: 0.1 } } });
    const sim = new Simulation(mj, MODEL_XML, { ...DEFAULT_CONFIG, palleggio: close });
    sim.start();
    const o = observe(sim, 12);
    expect(sim.status().losses).toBe(0);
    expect(o.contacts.length).toBeGreaterThanOrEqual(10);
    for (const c of o.contacts) expect(c.stage).toBe('air');
    // Dopo il primo ciclo: nessuna discesa a riposo tra due ripetizioni (land → raising → load).
    for (const seq of o.phasesBetween.slice(2, -1)) {
      expect(seq).not.toContain('lowering');
      expect(seq).not.toContain('rest');
      expect(seq).toContain('land');
      expect(seq).toContain('load');
    }
    expect(o.teleport).toBe(0);
    sim.dispose();
  });

  it('varianti consumate: volo più lungo → elevazione misurata maggiore; sul posto → nessun salto', () => {
    const maxZ = (def: PalleggioDefinition) => {
      const sim = new Simulation(mj, MODEL_XML, { ...DEFAULT_CONFIG, palleggio: def });
      sim.start();
      const o = observe(sim, 5);
      expect(sim.status().losses).toBe(0);
      sim.dispose();
      return o;
    };
    const base = maxZ(PALLEGGIO);
    const longer = maxZ(derivePalleggio({ params: { timing: { airTime: 0.4 } } }));
    const onPlace = maxZ(palleggioSulPosto());
    expect(longer.maxRootZ).toBeGreaterThan(base.maxRootZ + 0.05);
    expect(onPlace.maxRootZ).toBeLessThan(0.05);
    expect(onPlace.contacts.every((c) => c.stage === null)).toBe(true);
  });

  it('reset a metà volo: la partita successiva ripete esattamente una partita nuova', () => {
    const hash = (sim: Simulation, ticks: number) => {
      const h = createHash('sha256');
      for (let i = 0; i < ticks; i++) {
        sim.tick();
        if (i % 10 === 0) h.update(Buffer.from(Float64Array.from(sim.engine.qpos()).buffer));
      }
      return h.digest('hex');
    };
    const fresh = new Simulation(mj, MODEL_XML);
    fresh.start();
    const ref = hash(fresh, 2500);
    fresh.dispose();
    const sim = new Simulation(mj, MODEL_XML);
    sim.start();
    let n = 0;
    while (!sim.players[0].controller.airborne && n++ < 3000) sim.tick();
    expect(sim.players[0].controller.airborne).toBe(true);
    sim.reset();
    expect(sim.players[0].controller.gestureState).toEqual(createGestureState());
    sim.start();
    expect(hash(sim, 2500)).toBe(ref);
    sim.dispose();
  });

  it('squadra: salta solo chi riceve, gli altri restano in corsa; passaggi e ricezioni preservati', () => {
    const sim = new Simulation(mj, MODEL_XML, DEFAULT_CONFIG, undefined, { players: 3 });
    sim.start();
    let overlap = 0;
    const jumpedBy = new Set<number>();
    const airborneContacts: boolean[] = [];
    const prev = sim.players.map((p) => p.phase);
    for (let i = 0; i < 12000; i++) {
      sim.tick();
      const air = sim.players.filter((p) => p.controller.airborne);
      if (air.length > 1) overlap++;
      for (const p of air) jumpedBy.add(p.id);
      sim.players.forEach((p, k) => {
        if (p.phase === 'contact' && prev[k] !== 'contact') airborneContacts.push(p.controller.jumpStage === 'air');
        prev[k] = p.phase;
      });
    }
    expect(sim.status().losses).toBe(0);
    expect(overlap).toBe(0);
    expect(jumpedBy.size).toBeGreaterThanOrEqual(2);
    expect(sim.passesToOthers).toBeGreaterThanOrEqual(2);
    expect(sim.receivedByDestination).toBeGreaterThanOrEqual(1);
    expect(airborneContacts.length).toBeGreaterThanOrEqual(5);
    expect(airborneContacts.filter(Boolean).length / airborneContacts.length).toBeGreaterThan(0.8);
    sim.dispose();
  });

  it('palla irraggiungibile: dopo l\'atterraggio l\'atleta corre, la palla persa è recuperata e il salto riprende', () => {
    const sim = new Simulation(mj, MODEL_XML);
    sim.start();
    sim.forceUnreachable(1);
    const o = observe(sim, 9);
    expect(sim.status().losses).toBe(1);
    expect(sim.status().state).toBe('running');
    expect(o.maxAirShift).toBeLessThan(0.02);
    expect(o.gripOutside).toBe(0);
    // Ripresa dopo la nuova palla: contatti successivi di nuovo in volo.
    expect(o.contacts.length).toBeGreaterThanOrEqual(3);
    expect(o.contacts.slice(-2).every((c) => c.stage === 'air')).toBe(true);
    sim.dispose();
  });
});
