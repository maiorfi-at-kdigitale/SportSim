import { defineConfig, mergeConfig } from 'vite';
import base from './vite.config';

// Build per la profilazione (npm run profile): non minificata e con le librerie in chunk separati,
// così il profilo CPU attribuisce il tempo a renderer, MuJoCo, XState, Vue e codice dell'app.
export default mergeConfig(
  base,
  defineConfig({
    build: {
      outDir: 'dist-profile',
      minify: false,
      rollupOptions: {
        output: {
          manualChunks(id: string) {
            if (/node_modules\/(@babylonjs|three)\//.test(id)) return 'lib-renderer';
            if (id.includes('node_modules/@mujoco/')) return 'lib-mujoco';
            if (id.includes('node_modules/xstate/')) return 'lib-xstate';
            if (/node_modules\/(@vue|vue)\//.test(id)) return 'lib-vue';
            return undefined;
          },
        },
      },
    },
  }),
);
