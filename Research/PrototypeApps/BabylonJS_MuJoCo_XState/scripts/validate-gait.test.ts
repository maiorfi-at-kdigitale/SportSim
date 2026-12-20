// Validazione del passo (KDP-75) con il solver MuJoCo WASM reale.
// Uso: npm run validate  -> scrive validation/gait.json
// Scenari in tests/gaitScenarios.ts (pallone parcheggiato lontano, avvio da fermo compreso):
// attesa reattiva, camminata a 4 km/h avanti/laterale/diagonale/indietro con yaw 0,6, rotazione sul
// posto, corsa orientata con frenata. Slittamento misurato nel solver (definizione in tests/gaitMetrics.ts).
import { writeFileSync } from 'node:fs';
import { expect, test } from 'vitest';
import { loadSolver } from '../tests/helpers';
import { GAIT_SCENARIOS, runGaitScenario } from '../tests/gaitScenarios';
import { DEFAULT_CONFIG } from '../src/model/config';

test('validazione del passo nel solver', async () => {
  const mj = await loadSolver();
  const rows = GAIT_SCENARIOS.map((sc) => runGaitScenario(mj, sc));
  const out = {
    generatedAt: new Date().toISOString(),
    definition:
      'Slittamento = spostamento orizzontale, tra due tick consecutivi con il piede in contatto col pavimento, del vertice più basso della suola (perno del piede; il cambio di perno, cioè il rullare, è escluso). Velocità in m/s; scorrimento per appoggio = somma degli spostamenti in un contatto continuo (m).',
    gaitConfig: DEFAULT_CONFIG.locomotion.gait,
    scenarios: rows,
  };
  writeFileSync(new URL('../validation/gait.json', import.meta.url), JSON.stringify(out, null, 2));
  for (const r of rows) {
    expect(r.state).toBe('running');
    expect(r.slip.finite).toBe(true);
    expect(r.slip.maxPenetration).toBeLessThan(0.015);
  }
}, 900000);
