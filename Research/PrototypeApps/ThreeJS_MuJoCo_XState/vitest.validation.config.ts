import { defineConfig } from 'vitest/config';

/** Configurazione per la validazione lunga (60 s simulati) e le sonde diagnostiche in scripts/. */
export default defineConfig({
  test: {
    include: ['scripts/**/*.test.ts'],
    environment: 'node',
    testTimeout: 900000,
  },
});
