// Carico di rendering dell'app in Chromium: draw call al secondo, pixel del canvas e tempo del processo
// GPU (con SwiftShader è CPU: indice relativo del lavoro chiesto alla GPU, non una misura di GPU reale).
// Uso: npm run build && node scripts/gpu-load.mjs [nome-output] [--qualita-piena]   → validation/gpu-load-<nome>.json
import { spawn } from 'node:child_process';
import { writeFileSync } from 'node:fs';
import { chromium } from 'playwright';

const NAME = process.argv[2] ?? 'dopo';
// --qualita-piena: disattiva la riduzione automatica della qualità (confronto a parità di immagine).
const FULL = process.argv.includes('--qualita-piena');
const PORT = 4187;
const URL_APP = `http://127.0.0.1:${PORT}/?modo=allenamento`;
const SECONDS = 8;
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const server = spawn(new URL('../node_modules/.bin/vite', import.meta.url).pathname, ['preview', '--port', String(PORT), '--strictPort'], {
  cwd: new URL('..', import.meta.url),
  stdio: 'ignore',
});
const rows = [];
let browser;
try {
  for (let i = 0; i < 60; i++) {
    try {
      if ((await fetch(URL_APP)).ok) break;
    } catch {}
    await sleep(250);
  }
  browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const cdp = await browser.newBrowserCDPSession();
  const gpuTime = async () => (await cdp.send('SystemInfo.getProcessInfo')).processInfo.find((p) => p.type === 'GPU').cpuTime;
  for (const deviceScaleFactor of [1, 2]) {
    for (const players of [1, 4, 6]) {
      const page = await browser.newPage({ viewport: { width: 1600, height: 900 }, deviceScaleFactor });
      await page.addInitScript(() => {
        window.__dc = 0;
        for (const fn of ['drawElements', 'drawArrays', 'drawElementsInstanced', 'drawArraysInstanced']) {
          const orig = WebGL2RenderingContext.prototype[fn];
          WebGL2RenderingContext.prototype[fn] = function (...a) {
            window.__dc++;
            return orig.apply(this, a);
          };
        }
      });
      await page.goto(URL_APP);
      await page.getByTestId('hud-state').filter({ hasText: 'Pronto' }).waitFor({ timeout: 60000 });
      await page.evaluate(([n, full]) => {
        if (full) window.__runtime.adaptiveQuality = false;
        window.__runtime.setPlayerCount(n);
      }, [players, FULL]);
      for (const state of ['ferma', 'in esecuzione']) {
        if (state === 'in esecuzione') await page.evaluate(() => window.__runtime.start());
        await sleep(3000);
        if (state === 'ferma') {
          // La camera che segue l'uomo si assesta in un centinaio di fotogrammi e SwiftShader deve smaltire
          // quelli già in coda: si attende che non ci sia più lavoro (al massimo 160 s).
          for (let i = 0, last = await gpuTime(); i < 40; i++) {
            await sleep(4000);
            const now = await gpuTime();
            if (now - last < 0.2) break;
            last = now;
          }
        }
        const probe = () => page.evaluate(() => ({ dc: window.__dc, t: performance.now(), f: window.__runtime.view.scene.getFrameId(), sim: window.__runtime.sim.engine.time }));
        const [a, g0] = [await probe(), await gpuTime()];
        await sleep(SECONDS * 1000);
        const [b, g1] = [await probe(), await gpuTime()];
        const s = (b.t - a.t) / 1000;
        const canvas = await page.evaluate(() => [window.__runtime.view.canvas.width, window.__runtime.view.canvas.height]);
        const row = {
          densita: deviceScaleFactor,
          uomini: players,
          simulazione: state,
          canvas: canvas.join('×'),
          megapixel: +((canvas[0] * canvas[1]) / 1e6).toFixed(2),
          fotogrammiAlSecondo: +((b.f - a.f) / s).toFixed(1),
          velocitaSimulazione: +((b.sim - a.sim) / s).toFixed(2),
          qualita: await page.evaluate(() => window.__runtime.view.quality ?? 0),
          drawCallPerFotogramma: b.f > a.f ? Math.round((b.dc - a.dc) / (b.f - a.f)) : 0,
          drawCallAlSecondo: Math.round((b.dc - a.dc) / s),
          processoGpuSecondiAlSecondo: +((g1 - g0) / s).toFixed(2),
        };
        rows.push(row);
        console.log(JSON.stringify(row));
      }
      await page.close();
    }
  }
  writeFileSync(new URL(`../validation/gpu-load-${NAME}.json`, import.meta.url), `${JSON.stringify(rows, null, 2)}\n`);
} finally {
  await browser?.close();
  server.kill();
}
