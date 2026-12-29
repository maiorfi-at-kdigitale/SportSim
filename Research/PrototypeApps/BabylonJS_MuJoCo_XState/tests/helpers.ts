import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import loadMujoco, { type MainModule } from '@mujoco/mujoco';
import { DEFAULT_CONFIG, type SimulationConfig } from '../src/model/config';
import type { TechniqueMode } from '../src/sim/technique';

export const MODEL_XML = readFileSync(fileURLToPath(new URL('../src/model/athlete.xml', import.meta.url)), 'utf8');

let cached: Promise<MainModule> | null = null;
/** Carica il vero modulo MuJoCo WASM (single-thread) in Node. */
export function loadSolver(): Promise<MainModule> {
  cached ??= loadMujoco();
  return cached;
}

/** Configurazione predefinita con la scelta del fondamentale fissata. */
export const withTechnique = (mode: TechniqueMode, seed = DEFAULT_CONFIG.technique.seed): SimulationConfig => ({
  ...DEFAULT_CONFIG,
  technique: { ...DEFAULT_CONFIG.technique, mode, seed },
});

/** Solo palleggio: per le verifiche del palleggio, della corsa e del recupero indipendenti dal bagher. */
export const PALLEGGIO_ONLY = withTechnique('palleggio');

/** Solo palleggio in salto: verifiche specifiche del salto. */
export const JUMP_SET_ONLY: SimulationConfig = {
  ...PALLEGGIO_ONLY,
  technique: { ...PALLEGGIO_ONLY.technique, groundedSetShare: 0 },
};
