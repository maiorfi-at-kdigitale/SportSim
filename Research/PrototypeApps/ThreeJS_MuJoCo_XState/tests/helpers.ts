import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import loadMujoco, { type MainModule } from '@mujoco/mujoco';

export const MODEL_XML = readFileSync(fileURLToPath(new URL('../src/model/athlete.xml', import.meta.url)), 'utf8');

let cached: Promise<MainModule> | null = null;
/** Carica il vero modulo MuJoCo WASM (single-thread) in Node. */
export function loadSolver(): Promise<MainModule> {
  cached ??= loadMujoco();
  return cached;
}
