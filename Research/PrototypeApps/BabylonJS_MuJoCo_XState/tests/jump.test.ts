// Palleggio in salto (KDP-72): profilo verticale del corpo, consumo dello storyboard da parte di
// controllore e statechart, contatto reale in volo nel solver, ripetizioni ravvicinate a mani alte,
// varianti, reset, indipendenza tra atleti, recupero della palla e passaggi preservati.
import { createHash } from 'node:crypto';
import { beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { loadSolver, MODEL_XML, PALLEGGIO_ONLY } from './helpers';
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
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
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
    const sim = new Simulation(mj, MODEL_XML, { ...PALLEGGIO_ONLY, palleggio: close });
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
      const sim = new Simulation(mj, MODEL_XML, { ...PALLEGGIO_ONLY, palleggio: def });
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
    const fresh = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
    fresh.start();
    const ref = hash(fresh, 2500);
    fresh.dispose();
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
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
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY, undefined, { players: 3 });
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
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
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

// --- Estensione delle braccia e accompagnamento (KDP-73) ----------------------------------------

interface ArmCycle {
  /** Gomito medio (sx/dx) all'ingresso in `contact`: flessione preparatoria [rad]. */
  prep: number;
  /** Gomito medio massimo in presa (frenata del contatto) [rad]. */
  cushion: number;
  /** Gomito medio all'ingresso in `release` (fine spinta) [rad]. */
  release: number;
  /** Gomito medio minimo nell'accompagnamento con entrambi i palmi sopra la testa [rad]. */
  follow: number;
  /** Quota massima dei palmi nell'accompagnamento [m] e quota della sommità della testa [m]. */
  palmTop: number;
  headTop: number;
  /** Il corpo era ancora in volo quando il gomito, sopra la testa, si era esteso di oltre 0,4 rad dal rilascio. */
  extendedInAir: boolean;
  /** Tempo trascorso nell'accompagnamento (rilascio + atterraggio) prima di un'altra intenzione [s]. */
  followTime: number;
  /** Tempo osservato nella discesa a riposo iniziata durante l'accompagnamento (al più 0,2 s) [s]. */
  lowering: number;
}

/** Gomiti, palmi e distanza mani-pallone per ciclo (uomo `who`); conta i contatti mani-pallone dopo il rilascio. */
function observeArms(sim: Simulation, seconds: number, who = 0) {
  const e = sim.engine;
  const pl = sim.players[who];
  const pre = pl.prefix;
  const adr = (n: string) => e.model.jnt_qposadr[e.jointId(pre + n)];
  const elL = adr('gomito_sx');
  const elR = adr('gomito_dx');
  const palms = ['palmo_sx', 'palmo_dx'].map((n) => e.siteId(pre + n));
  const head = e.siteId(`${pre}sommita_testa`);
  const cycles: ArmCycle[] = [];
  let cur: ArmCycle | null = null;
  let prev = pl.phase;
  /** Contatti mani-pallone con il pallone in salita dopo la separazione (nuovo colpo dopo il rilascio). */
  let rehits = 0;
  let separated = false;
  let following = false;
  let minClearance = Infinity;
  const n = Math.round(seconds / sim.config.dt);
  for (let i = 0; i < n; i++) {
    expect(sim.tick()).toBe(true);
    const ph = pl.phase;
    const q = e.qpos();
    const el = (q[elL] + q[elR]) / 2;
    if (ph === 'contact' && prev !== 'contact') {
      cur = { prep: el, cushion: el, release: NaN, follow: Infinity, palmTop: -Infinity, headTop: 0, extendedInAir: false, followTime: 0, lowering: 0 };
      cycles.push(cur);
      separated = false;
    }
    if (cur && (ph === 'contact' || ph === 'push')) cur.cushion = Math.max(cur.cushion, el);
    if (cur && ph === 'release' && prev !== 'release') cur.release = el;
    // Dopo la separazione, fino al contatto successivo (accompagnamento, discesa, corsa): nessun
    // contatto mani-pallone con il pallone in salita.
    if (cur && ph !== 'contact' && ph !== 'push' && !Number.isNaN(cur.release)) {
      const c = e.handBallClearance(sim.players.length > 1 ? who : undefined);
      if (c > 0.005) separated = true;
      if (separated && e.ballVelocity().z > 0) {
        minClearance = Math.min(minClearance, c);
        if (c <= 0) rehits++;
      }
    }
    // Accompagnamento: rilascio, atterraggio e i primi 0,2 s di una discesa a riposo iniziata da `land`.
    if (ph === 'release') following = true;
    else if (!(ph === 'land' || (ph === 'lowering' && (prev === 'land' || prev === 'lowering') && (cur?.lowering ?? 1) < 0.2))) following = false;
    if (cur && following) {
      if (ph === 'lowering') cur.lowering += sim.config.dt;
      else cur.followTime += sim.config.dt;
      const hz = e.sitePosition(head).z;
      const palmLow = Math.min(...palms.map((s) => e.sitePosition(s).z));
      // Estensione SOPRA LA TESTA (entrambi i palmi oltre la sommità di 10 cm): la discesa a riposo, che
      // apre anch'essa il gomito con le braccia lungo i fianchi, non conta.
      if (palmLow > hz + 0.1 && el < cur.follow) cur.follow = el;
      if (!cur.extendedInAir && palmLow > hz + 0.1 && cur.release - el > 0.4) cur.extendedInAir = pl.controller.airborne;
      for (const s of palms) cur.palmTop = Math.max(cur.palmTop, e.sitePosition(s).z);
      cur.headTop = Math.max(cur.headTop, hz);
    }
    prev = ph;
  }
  return { cycles: cycles.filter((c) => Number.isFinite(c.release)), rehits, minClearance };
}

describe('estensione delle braccia nel palleggio in salto (KDP-73)', () => {
  it('controllore: l\'accompagnamento estende le braccia senza mai portare i palmi contro il pallone in uscita', () => {
    const c = ctl();
    const ps = PALLEGGIO.params.posture;
    const below = PALLEGGIO.params.reception.palmBelowBall;
    // Pallone appena rilasciato, vicino ai palmi e in salita: il bersaglio resta sotto la sua superficie.
    const ballAt = (t: number) => ({ z: 2.1 + 6 * (t - 10) * 0.001, vz: 6 });
    for (let t = 0; t < 10; t++) c.compute(input('push', t, { z: 2.05, vz: 2 }));
    let top = -Infinity;
    for (let t = 10; t < 400; t++) {
      const b = ballAt(t);
      c.compute({ ...input(t < 11 ? 'release' : 'land', t, b), armPhaseStart: 0.01 });
      const palm = c.gestureState.palmL!.z;
      expect(palm).toBeLessThanOrEqual(b.z - below - ps.followClearance + 1e-9);
      top = Math.max(top, palm);
    }
    // Posa d'estensione: polso a followReach·(omero + avambraccio) dalla spalla (sintetica a 1,45 m).
    expect(top).toBeGreaterThan(1.45 + 0.4);
    // Reset durante l'accompagnamento: stato del gesto iniziale (nessuna posa d'estensione residua).
    expect(c.gestureState.follow).not.toBeNull();
    c.reset();
    expect(c.gestureState).toEqual(createGestureState());
  });

  it('variante: parametri dell\'accompagnamento validati; sul posto conserva il rilascio senza estensione', () => {
    expect(() => derivePalleggio({ params: { posture: { followReach: 1.2 } } })).toThrow(/followReach/);
    expect(() => derivePalleggio({ params: { timing: { followDuration: 0 } } })).toThrow(/followDuration/);
    expect(PALLEGGIO.phases.release.hands).toBe('follow');
    expect(PALLEGGIO.phases.land.hands).toBe('follow');
    expect(palleggioSulPosto().phases.release.hands).toBe('separate');
  });

  it('solver: gomiti flessi in preparazione e frenata, estesi sopra la testa a fine spinta e nell\'accompagnamento, senza ricolpire il pallone', () => {
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
    sim.start();
    const o = observeArms(sim, 12);
    expect(sim.status().losses).toBe(0);
    expect(o.cycles.length).toBeGreaterThanOrEqual(6);
    for (const c of o.cycles) {
      // Flessione preparatoria conservata e ammortizzazione: il gomito si flette ancora in frenata.
      expect(c.cushion).toBeGreaterThan(c.prep + 0.2);
      // Spinta: il gomito si estende già prima del rilascio.
      expect(c.release).toBeLessThan(c.cushion - 0.2);
      // Accompagnamento: la flessione diminuisce nettamente rispetto a preparazione e fine spinta
      // (confronto relativo, nessun angolo «misurato» dal video).
      expect(c.follow).toBeLessThan(c.prep - 0.6);
      expect(c.follow).toBeLessThan(c.release - 0.6);
      // Braccia sopra la testa, estese in larga parte già in volo.
      expect(c.palmTop).toBeGreaterThan(c.headTop + 0.15);
      expect(c.extendedInAir).toBe(true);
    }
    // L'estensione non colpisce di nuovo il pallone in uscita; rilanci sul target preservati.
    expect(o.rehits).toBe(0);
    expect(o.minClearance).toBeGreaterThan(0);
    for (const c of sim.telemetry.cycles.toArray()) {
      expect(c.contactDuration).toBeLessThan(0.15);
      expect(Math.abs(c.apexError)).toBeLessThan(0.25);
    }
    expect(sim.flightAssistViolations).toBe(0);
    sim.dispose();
  });

  it('solver: l\'estensione è consumata dai parametri (followReach minore → gomiti più flessi; senza `follow` → nessuna estensione)', () => {
    const run = (def: PalleggioDefinition) => {
      const sim = new Simulation(mj, MODEL_XML, { ...PALLEGGIO_ONLY, palleggio: def });
      sim.start();
      const o = observeArms(sim, 6);
      expect(sim.status().losses).toBe(0);
      expect(o.rehits).toBe(0);
      sim.dispose();
      const mean = (k: 'follow' | 'release') => o.cycles.reduce((a, c) => a + c[k], 0) / o.cycles.length;
      return { follow: mean('follow'), release: mean('release'), n: o.cycles.length };
    };
    const base = run(PALLEGGIO);
    const shorter = run(derivePalleggio({ params: { posture: { followReach: 0.82 } } }));
    const none = run(derivePalleggio({ phases: { release: { hands: 'separate' }, land: { hands: 'high' } } }));
    for (const r of [base, shorter, none]) {
      expect(r.n).toBeGreaterThanOrEqual(3);
      expect(Number.isFinite(r.follow)).toBe(true);
    }
    expect(shorter.follow).toBeGreaterThan(base.follow + 0.3);
    // Senza accompagnamento (posa di ricezione del prototipo) i gomiti restano flessi dopo il rilascio.
    expect(none.follow).toBeGreaterThan(base.follow + 0.5);
  });

  it('solver: squadra e palla persa/recuperata con l\'accompagnamento, nessun nuovo colpo dopo il rilascio', () => {
    // Squadra di 3 (run deterministici identici, osservati per uomo): nessuno ricolpisce i propri
    // rilanci (anche i passaggi) con le mani in estensione; passaggi e ricezioni preservati.
    let cycles = 0;
    for (const who of [0, 1, 2]) {
      const team = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY, undefined, { players: 3 });
      team.start();
      const o = observeArms(team, 9, who);
      expect(team.status().losses).toBe(0);
      expect(team.passesToOthers).toBeGreaterThanOrEqual(2);
      expect(o.rehits).toBe(0);
      // Chi passa a un altro uomo riceve `standDown` all'atterraggio (precedenza invariata): la discesa
      // a riposo parte dalla posa estesa, quindi anche il passaggio ha il suo accompagnamento.
      const full = o.cycles.filter((c) => c.followTime + c.lowering > PALLEGGIO.params.timing.followDuration + 0.05);
      for (const c of full) expect(c.follow).toBeLessThan(c.prep - 0.6);
      cycles += full.length;
      team.dispose();
    }
    expect(cycles).toBeGreaterThanOrEqual(5);
    const lost = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
    lost.start();
    lost.forceUnreachable(1);
    const l = observeArms(lost, 9);
    expect(lost.status().losses).toBe(1);
    expect(l.rehits).toBe(0);
    expect(l.cycles.length).toBeGreaterThanOrEqual(3);
    lost.dispose();
  });
});
