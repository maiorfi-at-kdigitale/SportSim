// Squadra: formazione circolare, identità e attori indipendenti, passaggi casuali (lanciatore incluso),
// un solo ricevitore e presa esclusiva, cambi del numero di uomini e ciclo di vita delle risorse.
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { loadSolver, MODEL_XML } from './helpers';
import {
  formationRadius,
  formationSlots,
  MAX_PLAYERS,
  MIN_PLAYERS,
  normalizePlayerCount,
  SLOT_ARC,
  slotIdealPoint,
} from '../src/sim/formation';
import { mulberry32, pickDestination, selectInterceptor, TIE_EPSILON, type Rng } from '../src/sim/passing';
import { athletePrefix, buildTeamXml } from '../src/model/team';
import { PhysicsEngine } from '../src/physics/engine';
import { Simulation } from '../src/sim/simulation';
import { AppRuntime, type FrameScheduler } from '../src/app/runtime';
import { DEFAULT_CONFIG } from '../src/model/config';
import { wrapAngle } from '../src/locomotion/planarMotion';

let mj: MainModule;
beforeAll(async () => {
  mj = await loadSolver();
});

const HANDLING = ['contact', 'push', 'release'];

describe('formazione circolare (funzioni pure)', () => {
  it('N = 2…6: raggio 5·N/(2π), circonferenza ≈ 5 m per uomo, posti equispaziati, tutti guardano il centro', () => {
    for (let n = 2; n <= MAX_PLAYERS; n++) {
      const r = formationRadius(n);
      expect(r).toBeCloseTo((SLOT_ARC * n) / (2 * Math.PI), 12);
      expect(2 * Math.PI * r).toBeCloseTo(5 * n, 12);
      const slots = formationSlots(n);
      expect(slots).toHaveLength(n);
      // Uomo 1 in (-R, 0) rivolto verso +X, come l'atleta della modalità singola.
      expect(slots[0].x).toBeCloseTo(-r, 12);
      expect(slots[0].y).toBeCloseTo(0, 12);
      expect(slots[0].yaw).toBeCloseTo(0, 12);
      const chord = 2 * r * Math.sin(Math.PI / n);
      for (let i = 0; i < n; i++) {
        const s = slots[i];
        expect(Math.hypot(s.x, s.y)).toBeCloseTo(r, 12);
        const next = slots[(i + 1) % n];
        expect(Math.hypot(next.x - s.x, next.y - s.y)).toBeCloseTo(chord, 10);
        // Orientamento: l'asse +x del corpo punta esattamente al centro.
        const toCenter = Math.atan2(-s.y, -s.x);
        expect(Math.abs(wrapAngle(s.yaw - toCenter))).toBeLessThan(1e-12);
        expect(s.yaw).toBeGreaterThan(-Math.PI - 1e-12);
        expect(s.yaw).toBeLessThanOrEqual(Math.PI + 1e-12);
      }
      // Il punto ideale di ricezione di ogni posto è davanti all'uomo, verso il centro.
      const ideal = slotIdealPoint(slots[1], { x: 0.3, y: 0 });
      expect(Math.hypot(ideal.x, ideal.y)).toBeCloseTo(r - 0.3, 10);
    }
  });

  it('N = 1 è la posa della modalità singola (origine, rivolto verso +X)', () => {
    expect(formationRadius(1)).toBe(0);
    expect(formationSlots(1)).toEqual([{ x: 0, y: 0, yaw: 0 }]);
  });

  it('valori non validi: normalizzati o rifiutati, mai un numero di uomini fuori dai limiti', () => {
    expect(normalizePlayerCount(3)).toBe(3);
    expect(normalizePlayerCount('4')).toBe(4);
    expect(normalizePlayerCount(2.4)).toBe(2);
    expect(normalizePlayerCount(2.6)).toBe(3);
    expect(normalizePlayerCount(0)).toBe(MIN_PLAYERS);
    expect(normalizePlayerCount(-5)).toBe(MIN_PLAYERS);
    expect(normalizePlayerCount(99)).toBe(MAX_PLAYERS);
    for (const bad of ['abc', '', '  ', NaN, Infinity, -Infinity, null, undefined, {}, [3, 4]]) {
      expect(normalizePlayerCount(bad, 3)).toBe(3);
    }
    expect(normalizePlayerCount('abc', 99)).toBe(MAX_PLAYERS);
    for (const bad of [0, 2.5, -1, NaN]) expect(() => formationSlots(bad)).toThrow();
  });
});

describe('passaggi e ricevitore (funzioni pure, RNG controllabile)', () => {
  it('il destinatario è estratto fra tutti, lanciatore incluso, in modo uniforme e riproducibile', () => {
    const team = [1, 2, 3, 4];
    const seq = (values: number[]): Rng => {
      let k = 0;
      return () => values[k++ % values.length];
    };
    const rng = seq([0, 0.25, 0.5, 0.75, 0.999999]);
    expect([1, 2, 3, 4, 5].map(() => pickDestination(team, rng))).toEqual([1, 2, 3, 4, 4]);
    // Valori fuori da [0, 1) o non finiti non producono indici fuori lista.
    expect(pickDestination(team, () => 1)).toBe(4);
    expect(pickDestination(team, () => -0.3)).toBe(1);
    expect(pickDestination(team, () => NaN)).toBe(1);
    expect(() => pickDestination([], () => 0.5)).toThrow();
    // Uniforme: ogni uomo (anche chi lancia) è estratto con frequenza ≈ 1/N.
    const counts = new Map<number, number>();
    const r = mulberry32(7);
    for (let i = 0; i < 12000; i++) {
      const d = pickDestination(team, r);
      counts.set(d, (counts.get(d) ?? 0) + 1);
    }
    for (const id of team) expect(Math.abs(counts.get(id)! / 12000 - 0.25)).toBeLessThan(0.02);
    // Stesso seme, stessa sequenza.
    const a = mulberry32(42);
    const b = mulberry32(42);
    expect(Array.from({ length: 20 }, () => pickDestination(team, a))).toEqual(Array.from({ length: 20 }, () => pickDestination(team, b)));
  });

  it('ricevitore = più vicino al punto di ricaduta; spareggio deterministico; isteresi', () => {
    const c = [
      { id: 3, point: { x: 1, y: 0 } },
      { id: 1, point: { x: -1, y: 0 } },
      { id: 2, point: { x: 0, y: 2 } },
    ];
    expect(selectInterceptor(c, { x: 0.9, y: 0 })).toBe(3);
    expect(selectInterceptor(c, { x: -0.2, y: 1.9 })).toBe(2);
    // Equidistanti da 3 e 1: vince l'identità più bassa, qualunque sia l'ordine dei candidati.
    expect(selectInterceptor(c, { x: 0, y: 0 })).toBe(1);
    expect(selectInterceptor([...c].reverse(), { x: 0, y: 0 })).toBe(1);
    expect(selectInterceptor(c, { x: TIE_EPSILON / 10, y: 0 })).toBe(1);
    // Isteresi: il ricevitore corrente resta finché un altro non è più vicino di almeno `margin`.
    expect(selectInterceptor(c, { x: 0.2, y: 0 }, 1, 0.5)).toBe(1);
    expect(selectInterceptor(c, { x: 0.3, y: 0 }, 1, 0.5)).toBe(3);
    expect(selectInterceptor(c, { x: 0.2, y: 0 }, null, 0.5)).toBe(3);
    // Ricevitore corrente non più in squadra: si sceglie il più vicino.
    expect(selectInterceptor(c, { x: 0.2, y: 0 }, 9, 0.5)).toBe(3);
    expect(selectInterceptor([], { x: 0, y: 0 })).toBeNull();
    expect(selectInterceptor(c, { x: NaN, y: 0 })).toBeNull();
  });
});

describe('modello di squadra', () => {
  it('N = 1 restituisce il modello singolo invariato; N ≥ 2 replica gli atleti con identità stabili e un solo pallone', () => {
    expect(buildTeamXml(MODEL_XML, [1])).toBe(MODEL_XML);
    const xml = buildTeamXml(MODEL_XML, [1, 2, 3]);
    const e = new PhysicsEngine(mj, xml, [1, 2, 3].map(athletePrefix));
    const single = new PhysicsEngine(mj, MODEL_XML);
    try {
      expect(e.athletes.map((a) => a.prefix)).toEqual(['', 'u2_', 'u3_']);
      // Un solo pallone attivo e lo stesso deposito di palloni a terra: nessuna palla per giocatore.
      expect(e.bodyNames.filter((n) => n === 'pallone')).toHaveLength(1);
      expect(e.bodyNames.filter((n) => n.includes('pallone'))).toEqual(single.bodyNames.filter((n) => n.includes('pallone')));
      // Ogni atleta ha gli stessi corpi, giunti e attuatori dell'atleta singolo.
      const athleteBodies = single.bodyNames.filter((n) => n !== 'world' && !n.includes('pallone'));
      for (const p of ['u2_', 'u3_']) for (const b of athleteBodies) expect(e.bodyNames).toContain(p + b);
      expect(e.model.nu).toBe(3 * single.model.nu);
      expect(e.model.nv - single.model.nv).toBe(2 * (single.model.nv - 6 - 6 * e.groundSlots.length));
      expect(e.grips).toHaveLength(3);
      // Guide del root allargate (il cerchio supera i ±5,5 m del modello singolo).
      expect(xml).not.toMatch(/root_x" type="slide" axis="1 0 0" range="-5\.5 5\.5"/);
      // Identità non valide o non ordinate rifiutate.
      expect(() => buildTeamXml(MODEL_XML, [2, 3])).toThrow();
      expect(() => buildTeamXml(MODEL_XML, [1, 3, 3])).toThrow();
      expect(() => athletePrefix(0)).toThrow();
    } finally {
      e.dispose();
      single.dispose();
    }
  });

  it('presa esclusiva: un solo vincolo attivo, la seconda richiesta è rifiutata', () => {
    const e = new PhysicsEngine(mj, buildTeamXml(MODEL_XML, [1, 2]), ['', 'u2_']);
    try {
      expect(e.gripHolder).toBe(-1);
      expect(e.setGrip(true, 1)).toBe(true);
      expect(e.gripHolder).toBe(1);
      expect(e.setGrip(true, 0)).toBe(false);
      expect(e.gripActiveFor(0)).toBe(false);
      expect(e.setGrip(true, 1)).toBe(true); // già sua: invariata
      e.setGrip(false, 1);
      expect(e.gripHolder).toBe(-1);
      expect(e.setGrip(true, 0)).toBe(true);
      e.setGrip(false);
      expect(e.gripActive).toBe(false);
    } finally {
      e.dispose();
    }
  });
});

describe('squadra nel solver reale', () => {
  let sim: Simulation;
  afterAll(() => sim?.dispose());

  it('collocazione iniziale in formazione, attori e controllori indipendenti per uomo', () => {
    sim = new Simulation(mj, MODEL_XML, DEFAULT_CONFIG, undefined, { players: 4 });
    const slots = formationSlots(4);
    expect(sim.players.map((p) => p.id)).toEqual([1, 2, 3, 4]);
    sim.players.forEach((p, i) => {
      const pose = p.root.measuredPose();
      expect(pose.x).toBeCloseTo(slots[i].x, 9);
      expect(pose.y).toBeCloseTo(slots[i].y, 9);
      expect(pose.yaw).toBeCloseTo(slots[i].yaw, 9);
      expect(p.actor.getSnapshot().value).toBe('ready');
    });
    // Nessun oggetto con stato mutabile condiviso tra due uomini.
    for (const key of ['actor', 'controller', 'motion', 'ik', 'root'] as const) {
      expect(new Set(sim.players.map((p) => p[key])).size).toBe(4);
    }
    // Il primo pallone cade sopra il punto di ricezione del destinatario estratto.
    const dest = sim.destination!;
    const at = slotIdealPoint(slots[dest - 1], sim.idealOffset);
    const b = sim.engine.ballPosition();
    expect(Math.hypot(b.x - at.x, b.y - at.y)).toBeLessThan(1e-9);
  });

  it('un solo ricevitore insegue e prende; gli altri restano in formazione con le braccia basse', () => {
    sim.start();
    let differentPhases = false;
    let flightTicks = 0;
    for (let k = 0; k < 9000; k++) {
      sim.tick();
      const st = sim.status();
      const handling = st.players.filter((p) => HANDLING.includes(p.phase ?? ''));
      expect(handling.length).toBeLessThanOrEqual(1);
      const chasing = sim.players.filter((p) => p.intentKind === 'intercept');
      expect(chasing.length).toBeLessThanOrEqual(1);
      if (chasing.length) expect(chasing[0].id).toBe(sim.interceptor);
      // Solo il ricevitore (o chi ha la palla) alza le braccia in ricezione.
      for (const p of st.players) {
        if (p.phase === 'raising' || p.phase === 'anticipate') expect(p.id).toBe(sim.interceptor);
      }
      if (handling.length === 0 && st.recovery === null && chasing.length === 1) {
        flightTicks++;
        for (const p of sim.players) if (p.id !== sim.interceptor && p.mode === 'auto') expect(p.intentKind).toBe('formation');
      }
      if (new Set(st.players.map((p) => p.phase)).size > 1) differentPhases = true;
    }
    expect(flightTicks).toBeGreaterThan(1000);
    // Macchine a stati indipendenti: nello stesso tick gli uomini sono in fasi diverse.
    expect(differentPhases).toBe(true);
    expect(sim.exclusivityViolations).toBe(0);
    expect(sim.gripRefusals).toBe(0);
    expect(sim.flightAssistViolations).toBe(0);
    expect(sim.state).toBe('running');
  });

  it('ricezione e rilancio fra uomini diversi: traiettoria diretta al destinatario estratto, palla mai teletrasportata', () => {
    const s2 = new Simulation(mj, MODEL_XML, DEFAULT_CONFIG, undefined, { players: 3 });
    try {
      s2.start();
      let prev = s2.engine.ballPosition();
      let gen = s2.ballGeneration;
      let maxStep = 0;
      for (let k = 0; k < 16000; k++) {
        s2.tick();
        const b = s2.engine.ballPosition();
        // Senza cambi di generazione (respawn dichiarato) il pallone si sposta solo per integrazione fisica.
        if (s2.ballGeneration === gen) maxStep = Math.max(maxStep, Math.hypot(b.x - prev.x, b.y - prev.y, b.z - prev.z));
        gen = s2.ballGeneration;
        prev = b;
      }
      expect(maxStep).toBeLessThan(0.02); // < 20 m/s · 1 ms
      const passes = s2.receptions.filter((r) => r.thrower !== r.receiver);
      expect(passes.length).toBeGreaterThanOrEqual(3);
      // Il destinatario estratto è quasi sempre chi riceve davvero (rilancio realmente diretto a lui).
      expect(s2.receivedByDestination / s2.receptions.length).toBeGreaterThan(0.8);
      for (const c of s2.telemetry.cycles.toArray().filter((x) => !x.lost && x.receiver !== x.thrower)) {
        expect(c.horizontalError).toBeLessThan(0.15); // il ricevitore ha il pallone davanti alla fronte
      }
      expect(s2.passes).toBe(s2.telemetry.ballEvents.toArray().filter((e) => e.event === 'pass').length);
      expect(s2.status().error).toBeNull();
    } finally {
      s2.dispose();
    }
  });

  it('RNG controllabile: destinatario sempre il lanciatore stesso (autopassaggio) o sempre un altro', () => {
    // u = 0,999 → sempre l'ultimo uomo: palla iniziale a lui e solo autopassaggi.
    const self = new Simulation(mj, MODEL_XML, DEFAULT_CONFIG, undefined, { players: 3, random: () => 0.999 });
    // u = 0 → sempre l'uomo 1: chi lo riceve rilancia all'uomo 1, che rilancia a se stesso.
    const one = new Simulation(mj, MODEL_XML, DEFAULT_CONFIG, undefined, { players: 3, random: () => 0 });
    try {
      for (const s of [self, one]) {
        s.start();
        for (let k = 0; k < 7000; k++) s.tick();
      }
      expect(self.receptions.length).toBeGreaterThanOrEqual(3);
      for (const r of self.receptions) expect(r).toMatchObject({ thrower: 3, destination: 3, receiver: 3 });
      expect(one.receptions.length).toBeGreaterThanOrEqual(3);
      for (const r of one.receptions) expect(r).toMatchObject({ destination: 1, receiver: 1 });
      expect(self.passesToOthers).toBe(0);
    } finally {
      self.dispose();
      one.dispose();
    }
  });
});

describe('cambi del numero di uomini e ciclo di vita', () => {
  it('aggiunta durante l\'esecuzione: stato fisico conservato, nuovi uomini fuori dal cerchio, tutti raggiungono il nuovo posto', () => {
    const sim = new Simulation(mj, MODEL_XML, DEFAULT_CONFIG, undefined, { players: 2 });
    try {
      sim.start();
      for (let k = 0; k < 1500; k++) sim.tick();
      const oldEngine = sim.engine;
      const before = sim.players.map((p) => p.root.measuredPose());
      const actors = sim.players.map((p) => p.actor);
      const ball = sim.engine.ballPosition();
      const t = sim.engine.time;
      expect(sim.setPlayerCount(4)).toBe(4);
      expect(oldEngine.isDisposed).toBe(true);
      expect(sim.rebuilds).toBe(1);
      expect(sim.engine.time).toBe(t);
      expect(sim.engine.ballPosition()).toEqual(ball);
      sim.players.slice(0, 2).forEach((p, i) => {
        expect(p.actor).toBe(actors[i]); // stessa identità e stessa macchina a stati
        const pose = p.root.measuredPose();
        expect(pose.x).toBeCloseTo(before[i].x, 12);
        expect(pose.y).toBeCloseTo(before[i].y, 12);
      });
      const r4 = formationRadius(4);
      for (const p of sim.players.slice(2)) {
        expect(Math.hypot(p.root.measuredPose().x, p.root.measuredPose().y)).toBeGreaterThan(r4 + 1);
        expect(p.state).toBe('running');
      }
      for (let k = 0; k < 7000; k++) sim.tick();
      const st = sim.status();
      expect(st.state).toBe('running');
      expect(st.playerCount).toBe(4);
      // Chi non è ricevitore né ha la palla è tornato al proprio posto sul nuovo cerchio.
      for (const p of st.players) if (!p.interceptor && !p.holder) expect(p.slotDistance).toBeLessThan(0.15);
      expect(sim.exclusivityViolations).toBe(0);
    } finally {
      sim.dispose();
    }
  });

  it('riduzione con il lanciatore o chi tiene la palla tolto: presa sciolta, la squadra prosegue', () => {
    const sim = new Simulation(mj, MODEL_XML, DEFAULT_CONFIG, undefined, { players: 4, random: () => 0.999 });
    try {
      sim.start();
      // Destinatario sempre l'uomo 4: si aspetta che abbia la palla in presa.
      let k = 0;
      while (sim.engine.gripHolder !== 3 && k++ < 8000) sim.tick();
      expect(sim.engine.gripHolder).toBe(3);
      const removed = sim.players[3];
      sim.setPlayerCount(2);
      expect(removed.actor.getSnapshot().status).toBe('stopped');
      expect(sim.engine.gripHolder).toBe(-1);
      expect(sim.players.map((p) => p.id)).toEqual([1, 2]);
      expect(sim.destination === null || sim.destination <= 2).toBe(true);
      for (let i = 0; i < 9000; i++) sim.tick();
      const st = sim.status();
      expect(st.state).toBe('running');
      expect(st.error).toBeNull();
      // La palla libera è stata ripresa o persa e sostituita: il gioco continua fra chi resta.
      expect(sim.receptions.some((r) => r.receiver <= 2)).toBe(true);
    } finally {
      sim.dispose();
    }
  });

  it('N impostato con cambi successivi prima dell\'avvio = stessa squadra costruita direttamente (stessa evoluzione)', () => {
    const direct = new Simulation(mj, MODEL_XML, DEFAULT_CONFIG, undefined, { players: 4 });
    const changed = new Simulation(mj, MODEL_XML);
    try {
      changed.setPlayerCount(6);
      changed.setPlayerCount(2);
      changed.setPlayerCount(4);
      for (const s of [direct, changed]) {
        s.start();
        for (let k = 0; k < 6000; k++) s.tick();
      }
      expect(changed.engine.ballPosition()).toEqual(direct.engine.ballPosition());
      expect(changed.receptions).toEqual(direct.receptions);
      expect(changed.players.map((p) => p.root.measuredPose())).toEqual(direct.players.map((p) => p.root.measuredPose()));
    } finally {
      direct.dispose();
      changed.dispose();
    }
  });

  it('pausa, reset, valori non validi e ritorno alla modalità singola', () => {
    const sim = new Simulation(mj, MODEL_XML, DEFAULT_CONFIG, undefined, { players: 3 });
    try {
      sim.start();
      for (let k = 0; k < 800; k++) sim.tick();
      sim.pause();
      expect(sim.setPlayerCount(5)).toBe(5);
      for (const p of sim.players) expect(p.state).toBe('paused');
      expect(sim.tick()).toBe(false);
      sim.start();
      for (const p of sim.players) expect(p.state).toBe('running');
      for (let k = 0; k < 500; k++) sim.tick();
      // Valori non validi: nessun cambiamento o limiti applicati.
      expect(sim.setPlayerCount('abc')).toBe(5);
      expect(sim.setPlayerCount(NaN)).toBe(5);
      expect(sim.rebuilds).toBe(1);
      expect(sim.setPlayerCount(99)).toBe(MAX_PLAYERS);
      expect(sim.setPlayerCount(-3)).toBe(1);
      expect(sim.players).toHaveLength(1);
      // Con un solo uomo il modello torna quello singolo.
      expect(sim.engine.athletes).toHaveLength(1);
      const single = new PhysicsEngine(mj, MODEL_XML);
      expect(sim.engine.model.nbody).toBe(single.model.nbody);
      single.dispose();
      sim.setPlayerCount(3);
      sim.reset();
      expect(sim.state).toBe('ready');
      const slots = formationSlots(3);
      sim.players.forEach((p, i) => {
        expect(p.state).toBe('ready');
        expect(p.root.measuredPose().x).toBeCloseTo(slots[i].x, 9);
        expect(p.root.measuredPose().y).toBeCloseTo(slots[i].y, 9);
      });
      expect(sim.telemetry.cycles.size).toBe(0);
      expect(sim.engine.tick).toBe(0);
      // Prima dell'avvio un cambio di N colloca direttamente tutti in formazione.
      sim.setPlayerCount(2);
      const s2 = formationSlots(2);
      sim.players.forEach((p, i) => expect(p.root.measuredPose().x).toBeCloseTo(s2[i].x, 9));
    } finally {
      sim.dispose();
    }
    for (const p of sim.players) expect(p.actor.getSnapshot().status).toBe('stopped');
    expect(sim.engine.isDisposed).toBe(true);
  });

  it('runtime: un solo ciclo di frame anche cambiando N, selezione e risorse liberate', () => {
    const callbacks: ((t: number) => void)[] = [];
    const scheduler: FrameScheduler = { request: (cb) => callbacks.push(cb), cancel: () => {} };
    const rt = new AppRuntime(() => {}, undefined, scheduler);
    rt.sim = new Simulation(mj, MODEL_XML, rt.config, rt.actor);
    (rt as unknown as { startFrameLoop(): void }).startFrameLoop();
    rt.onFrame(0);
    rt.start();
    rt.onFrame(30);
    expect(rt.setPlayerCount(3)).toBe(3);
    rt.selectPlayer(3);
    expect(rt.sim.selectedPlayer).toBe(3);
    rt.onFrame(60);
    expect(rt.setPlayerCount(2)).toBe(2);
    expect(rt.sim.selectedPlayer).toBe(1); // l'uomo selezionato è stato tolto
    rt.onFrame(90);
    expect(rt.activeLoops).toBe(1);
    expect(rt.sim.state).toBe('running');
    // Lo stato esportato descrive la squadra.
    const json = JSON.parse(rt.exportTelemetry());
    expect(json.playerCount).toBe(2);
    const sim = rt.sim;
    rt.dispose();
    expect(rt.activeLoops).toBe(0);
    expect(sim.engine.isDisposed).toBe(true);
    for (const p of sim.players) expect(p.actor.getSnapshot().status).toBe('stopped');
  });
});

describe('modalità singola invariata', () => {
  it('con un uomo nessuna osservazione di squadra e nessun evento di passaggio', () => {
    const sim = new Simulation(mj, MODEL_XML);
    try {
      expect(sim.playerCount).toBe(1);
      expect(sim.engine.athletes).toHaveLength(1);
      sim.start();
      for (let k = 0; k < 4000; k++) sim.tick();
      expect(sim.telemetry.ballEvents.toArray().filter((e) => e.event === 'pass')).toHaveLength(0);
      expect(sim.telemetry.transitions.toArray().every((t) => t.player === undefined)).toBe(true);
      expect(sim.telemetry.samples.toArray().every((s) => s.player === undefined)).toBe(true);
      expect(sim.status().interceptor).toBe(1);
      expect(sim.passes).toBeGreaterThan(0);
    } finally {
      sim.dispose();
    }
  });
});

