import { beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { loadSolver, MODEL_XML, PALLEGGIO_ONLY } from './helpers';
import { Simulation } from '../src/sim/simulation';
import { recoveryPhase } from '../src/machine/simMachine';

let mj: MainModule;
beforeAll(async () => {
  mj = await loadSolver();
});

const recovery = (sim: Simulation) => recoveryPhase(sim.actor.getSnapshot().value);

/** Avanza finché `until` è vera (o fino a `maxSeconds`), verificando che la simulazione resti in esecuzione. */
function runUntil(sim: Simulation, until: () => boolean, maxSeconds: number, each?: () => void): void {
  const n = Math.round(maxSeconds / sim.config.dt);
  for (let i = 0; i < n; i++) {
    expect(sim.tick()).toBe(true);
    each?.();
    if (until()) return;
  }
  throw new Error(`condizione non raggiunta entro ${maxSeconds} s`);
}

describe('recupero del pallone perso (solver reale)', () => {
  it('scenario irraggiungibile ripetuto: caduta fino al pavimento, nuova palla dall\'alto, il palleggio riprende', () => {
    const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
    const e = sim.engine;
    const r = sim.config.ball.radius;
    sim.start();
    let lastTime = -1;
    // Fasi delle braccia dall'ultimo rilascio (ingresso in `lowering`) fino alla perdita del pallone.
    let armsSinceRelease: string[] = [];
    const lostFlights: string[][] = [];
    let prevPhase = sim.phase;
    // Quota massima dei palmi a palla persa: le mani non devono protendersi verso il pallone.
    const palms = ['palmo_sx', 'palmo_dx'].map((n) => e.siteId(n));
    let maxPalmZLost = -Infinity;
    const checks = () => {
      const ph = sim.phase;
      if (ph === 'lowering' && prevPhase !== 'lowering') armsSinceRelease = [];
      if (ph && ph !== prevPhase) armsSinceRelease.push(ph);
      if (ph === 'recover' && prevPhase !== 'recover') lostFlights.push([...armsSinceRelease]);
      prevPhase = ph;
      // Tempo globale continuo (mai azzerato) e, a palla persa, nessuna presa né forza esterna.
      expect(e.time).toBeGreaterThan(lastTime);
      lastTime = e.time;
      if (sim.phase === 'recover') {
        const f = e.ballExternalForce();
        expect(e.gripActive).toBe(false);
        expect([f.x, f.y, f.z]).toEqual([0, 0, 0]);
        for (const id of palms) maxPalmZLost = Math.max(maxPalmZLost, e.sitePosition(id).z);
      }
    };
    for (let k = 1; k <= 2; k++) {
      sim.forceUnreachable(1);
      const start = sim.root.measuredPose();
      const cyclesBefore = sim.telemetry.cycles.size;
      // 1) La palla viene persa e cade fisicamente fino al pavimento.
      runUntil(sim, () => recovery(sim) === 'grounded', 8, checks);
      expect(sim.status().intercept).toBeNull();
      const grounded = sim.telemetry.ballEvents.last()!;
      expect(grounded.event).toBe('grounded');
      expect(grounded.position.z).toBeLessThan(r + 0.02);
      // L'atleta ha inseguito la palla (corsa dopo l'atterraggio), senza essere riposizionato: si è
      // allontanato dalla posizione del rilancio. (Con il salto la corsa parte all'atterraggio: la
      // distanza dall'origine del mondo non è più un indicatore, la deriva imposta punta verso di essa.)
      const pose = sim.root.measuredPose();
      expect(Math.hypot(pose.x - start.x, pose.y - start.y)).toBeGreaterThan(0.5);
      // Il ciclo perso è registrato (deriva imposta), lo storico precedente è conservato.
      const lost = sim.telemetry.cycles.last()!;
      expect(lost.lost).toBe(true);
      expect(lost.forcedDrift).toBe(true);
      expect(sim.telemetry.cycles.size).toBeGreaterThan(cyclesBefore);
      // 2) Dopo l'attesa compare una nuova palla (nuova generazione) sopra il punto ideale corrente.
      runUntil(sim, () => sim.ballGeneration === k + 1, 2, checks);
      const spawned = e.ballPosition();
      expect(spawned.x).toBeCloseTo(sim.axis.x, 3);
      expect(spawned.y).toBeCloseTo(sim.axis.y, 3);
      expect(spawned.z).toBeGreaterThan(5);
      expect(sim.telemetry.ballEvents.last()!.event).toBe('respawned');
      expect(sim.phase).toBe('rest');
      // La palla persa non scompare: è nel deposito dei palloni a terra e continua il suo moto.
      expect(sim.status().groundBalls).toBe(k);
      const retired = e.groundBalls().find((b) => b.generation === k)!;
      expect(retired).toBeDefined();
      let touchdowns = 0;
      let onFloor = retired.position.z < r + 0.002;
      let maxZ = retired.position.z;
      const followRetired = () => {
        checks();
        const b = e.groundBalls().find((g) => g.generation === k)!;
        const on = b.position.z < r + 0.002;
        if (on && !onFloor) touchdowns++;
        onFloor = on;
        maxZ = Math.max(maxZ, b.position.z);
      };
      // 3) La nuova palla viene ricevuta e rilanciata (presa solo dopo il contatto reale).
      runUntil(sim, () => (sim.telemetry.cycles.last()?.generation ?? 0) === k + 1, 6, followRetired);
      // Nel frattempo la palla persa ha continuato a rimbalzare sul pavimento (nessuna forza oltre all'aria).
      expect(touchdowns).toBeGreaterThanOrEqual(1);
      expect(maxZ).toBeGreaterThan(0.3);
      const resumed = sim.telemetry.cycles.last()!;
      expect(resumed.lost).toBe(false);
      expect(resumed.assisted).toBe(true);
      expect(Math.abs(resumed.apexError)).toBeLessThan(0.25);
    }
    // Pallone destinato a essere irraggiungibile: le braccia non risalgono mai in posa di ricezione,
    // restano nell'oscillazione della corsa (`rest`) fino alla perdita.
    expect(lostFlights).toHaveLength(2);
    for (const f of lostFlights) {
      expect(f).toEqual(['lowering', 'rest', 'recover']);
    }
    // Anche alla perdita (`rest` → `recover`) le braccia restano nella postura dell'andatura (davanti al
    // corpo, leggermente flesse, ~0,95–1,2 m; in corsa con il gomito flesso): nessuna ritrazione alla quota
    // di presa (~1,9 m) che le farebbe risalire verso il pallone. Margine ≥ 0,6 m dalla quota di presa.
    expect(maxPalmZLost).toBeLessThan(1.3);
    const st = sim.status();
    expect(st.losses).toBe(2);
    expect(st.respawns).toBe(2);
    expect(st.fault).toBeNull();
    expect(sim.lostBallForceViolations).toBe(0);
    expect(sim.flightAssistViolations).toBe(0);
    expect(sim.telemetry.ballEvents.toArray().map((b) => b.event).filter((x) => x !== 'technique')).toEqual([
      'lost', 'grounded', 'retired', 'respawned', 'lost', 'grounded', 'retired', 'respawned',
    ]);
    // Due palle perse ancora nel mondo, ferme o in moto libero, oltre alla palla in gioco.
    expect(e.groundBalls().map((b) => b.generation)).toEqual([1, 2]);
    // Il reset esplicito toglie i palloni a terra.
    sim.reset();
    expect(sim.status().groundBalls).toBe(0);
    sim.dispose();
  });

  it('pausa durante caduta, a terra e subito dopo la comparsa: deterministica, nessun avanzamento in pausa', () => {
    // `respawn` è atomico: la nuova palla è posta nello stesso tick in cui la macchina vi entra
    // (BALL_RESPAWNED), quindi la pausa si prova a palla persa in caduta, a terra e appena comparsa.
    const trace = (pauseInRecovery: boolean) => {
      const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
      sim.start();
      sim.forceUnreachable(1);
      const pausedIn = new Set<string>();
      for (let i = 0; i < 9000; i++) {
        const rp = recovery(sim) ?? (sim.ballGeneration === 2 ? 'spawned' : null);
        if (pauseInRecovery && rp && !pausedIn.has(rp)) {
          pausedIn.add(rp);
          sim.pause();
          const t = sim.engine.time;
          const gen = sim.ballGeneration;
          const ball = sim.engine.ballPosition();
          expect(sim.tick()).toBe(false);
          expect(sim.engine.time).toBe(t);
          expect(sim.ballGeneration).toBe(gen);
          expect(sim.engine.ballPosition()).toEqual(ball);
          sim.start();
          // History profonda: stessa fase del recupero (o del pallone libero appena comparso).
          expect(recovery(sim) ?? 'spawned').toBe(rp);
        }
        expect(sim.tick()).toBe(true);
      }
      const out = { q: Array.from(sim.engine.qpos()), gen: sim.ballGeneration, paused: [...pausedIn] };
      sim.dispose();
      return out;
    };
    const a = trace(false);
    const b = trace(true);
    expect(b.paused).toEqual(['dropping', 'grounded', 'spawned']);
    expect(b.gen).toBe(2);
    expect(b.q).toEqual(a.q);
  });
});
