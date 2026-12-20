import { beforeAll, describe, expect, it } from 'vitest';
import type { MainModule } from '@mujoco/mujoco';
import { loadSolver } from './helpers';
import { GAIT_SCENARIOS, runGaitScenario, type GaitResult } from './gaitScenarios';
import { worldToLocal, wrapAngle } from '../src/locomotion/planarMotion';

/**
 * Passo misurato NEL SOLVER (definizioni in `gaitMetrics.ts`, scenari in `gaitScenarios.ts`).
 *
 * Tolleranze (slittamento = scorrimento del vertice della suola su cui il piede fa perno):
 *  - attesa: mediana < 2 cm/s, scorrimento per appoggio < 1 cm, nessun volo, deriva < 3 cm;
 *  - camminata a 4 km/h (avvio da fermo compreso): mediana < 8 cm/s, media per appoggio < 3,5 cm,
 *    massimo per appoggio < 8 cm (l'urto dell'atterraggio di un piede rigido a riferimenti di posizione
 *    concentra lo slittamento nei primi ~20 ms dell'appoggio);
 *  - rotazione sul posto e corsa: media per appoggio < 3 cm, massimo < 6 cm;
 *  - sempre: compenetrazione piede-pavimento < 1,5 cm, valori finiti, nessun salto dei riferimenti
 *    articolari delle gambe oltre 0,35 rad per tick (1 ms).
 */
let mj: MainModule;
const results = new Map<string, GaitResult>();
beforeAll(async () => {
  mj = await loadSolver();
});
const run = (name: string): GaitResult => {
  if (!results.has(name)) results.set(name, runGaitScenario(mj, GAIT_SCENARIOS.find((s) => s.name === name)!));
  return results.get(name)!;
};

const common = (r: GaitResult) => {
  expect(r.state).toBe('running');
  expect(r.slip.finite).toBe(true);
  expect(r.slip.maxPenetration).toBeLessThan(0.015);
  expect(r.slip.maxLegTargetStep).toBeLessThan(0.35);
  expect(r.maxTrackError).toBeLessThan(0.05);
};

describe('passo nel solver reale (pallone parcheggiato lontano)', () => {
  it('attesa reattiva: passi alternati con doppio appoggio, nessun volo, spostamento netto nullo, postura', () => {
    const r = run('attesa');
    common(r);
    expect(r.modes).toEqual(['ready']);
    expect(Object.keys(r.states).sort()).toEqual(['ready.doubleSupport', 'ready.leftStance', 'ready.rightStance']);
    // Contatti del solver: mai entrambi i piedi staccati; appoggio singolo alternato e doppio appoggio.
    expect(r.solverSupport.flight).toBe(0);
    expect(r.solverSupport.single).toBeGreaterThan(0.3);
    expect(r.solverSupport.double).toBeGreaterThan(0.2);
    expect(r.maxExcursion).toBeLessThan(0.03);
    expect(Math.hypot(r.end.x - r.start.x, r.end.y - r.start.y)).toBeLessThan(0.02);
    expect(r.slip.medianSlipSpeed).toBeLessThan(0.02);
    expect(r.slip.maxStanceSlip).toBeLessThan(0.01);
    // Postura: bacino più basso (seduta), busto in avanti, braccia davanti e leggermente flesse.
    expect(r.posture.pelvisDrop).toBeGreaterThan(0.05);
    expect(r.posture.lumbar).toBeGreaterThan(0.15);
    expect(r.posture.shoulderFlex).toBeGreaterThan(0.2);
    expect(r.posture.elbow).toBeGreaterThan(0.5);
    expect(r.posture.elbow).toBeLessThan(1.2);
  });

  const walks: [string, number][] = [
    ['avanti 4 km/h', 0],
    ['laterale destra 4 km/h', -Math.PI / 2],
    ['laterale sinistra 4 km/h', Math.PI / 2],
    ['diagonale 45° destra 4 km/h', -Math.PI / 4],
    ['indietro 4 km/h', Math.PI],
  ];
  for (const [name, dir] of walks) {
    it(`camminata ${name}: direzione locale con yaw 0,6 senza voltarsi, appoggi ancorati, mai volo da corsa`, () => {
      const r = run(name);
      common(r);
      expect(r.modes).toEqual(['ready', 'walking']);
      for (const s of Object.keys(r.states)) expect(s).toMatch(/^(ready|walking)\.(doubleSupport|leftStance|rightStance)$/);
      const d = worldToLocal({ x: r.end.x - r.start.x, y: r.end.y - r.start.y }, r.start.yaw);
      expect(Math.abs(wrapAngle(Math.atan2(d.y, d.x) - dir))).toBeLessThan(0.05);
      expect(Math.abs(r.end.yaw - r.start.yaw)).toBeLessThan(0.05);
      expect(r.solverSupport.flight).toBeLessThan(0.03);
      expect(r.slip.medianSlipSpeed).toBeLessThan(0.08);
      expect(r.slip.meanStanceSlip).toBeLessThan(0.035);
      expect(r.slip.maxStanceSlip).toBeLessThan(0.08);
      expect(r.maxStanceClamp).toBeLessThan(0.02);
    });
  }

  it('rotazione sul posto: piedi riposizionati con lo yaw, nessuna traslazione', () => {
    const r = run('rotazione sul posto 1,5 rad/s');
    common(r);
    expect(r.modes).toEqual(['ready', 'turning']);
    expect(r.end.yaw - r.start.yaw).toBeGreaterThan(5);
    expect(r.maxExcursion).toBeLessThan(0.05);
    expect(r.slip.meanStanceSlip).toBeLessThan(0.03);
    expect(r.slip.maxStanceSlip).toBeLessThan(0.06);
  });

  it('corsa orientata e frenata: ri-orientamento, corsa con volo, frenata, ritorno in attesa', () => {
    const r = run("corsa orientata (comando all'indietro, 2,5 m/s) e frenata");
    common(r);
    expect(r.modes.slice(0, 4)).toEqual(['ready', 'turning', 'running', 'braking']);
    expect(r.modes[r.modes.length - 1]).toBe('ready');
    expect(r.states['running.flight']).toBeGreaterThan(100);
    // Corsa leggera: fase di volo misurata nel solver (contatti), assente nelle andature a piedi.
    expect(r.solverSupport.flight).toBeGreaterThan(0.08);
    // Corso nella direzione comandata (all'indietro rispetto allo yaw iniziale) dopo essersi girato.
    expect(r.end.x - r.start.x).toBeLessThan(-3);
    expect(r.finalSpeed).toBeLessThan(0.15);
    expect(r.slip.meanStanceSlip).toBeLessThan(0.03);
    expect(r.slip.maxStanceSlip).toBeLessThan(0.06);
  });
});
