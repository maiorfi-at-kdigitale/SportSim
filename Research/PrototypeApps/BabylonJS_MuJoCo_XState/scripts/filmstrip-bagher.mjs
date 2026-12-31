// Sequenza di fotogrammi laterali del bagher nell'app reale (Chromium via Playwright, build di
// produzione), da confrontare con il video di riferimento (KDP-76), più uno smoke del selettore.
// Uso: npm run build && npm run filmstrip:bagher   (avvia `vite preview` su 127.0.0.1:4176)
// Output: validation/filmstrip-bagher.png e validation/filmstrip-bagher.json.
import { spawn } from 'node:child_process';
import { mkdirSync, writeFileSync } from 'node:fs';
import { chromium } from 'playwright';

const OUT = new URL('../validation/', import.meta.url);
mkdirSync(OUT, { recursive: true });
const PORT = 4176;
const URL_APP = `http://127.0.0.1:${PORT}/?modo=allenamento`;
const FRAMES = 12;
const STEP_MS = 80;
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

const server = spawn(new URL('../node_modules/.bin/vite', import.meta.url).pathname, ['preview', '--port', String(PORT), '--strictPort'], {
  cwd: new URL('..', import.meta.url),
  stdio: 'ignore',
});
const result = { stepMs: STEP_MS, checks: {}, frames: [], errors: [] };
let browser;
try {
  for (let i = 0; i < 60; i++) {
    try {
      if ((await fetch(URL_APP)).ok) break;
    } catch {}
    await sleep(250);
  }
  browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const page = await browser.newPage({ viewport: { width: 1200, height: 900 } });
  page.on('console', (m) => m.type() === 'error' && result.errors.push(m.text()));
  page.on('pageerror', (e) => result.errors.push(String(e)));
  await page.goto(URL_APP);
  await page.getByTestId('hud-state').filter({ hasText: 'Pronto' }).waitFor({ timeout: 30000 });
  // Immagini confrontabili: niente riduzione automatica della grafica (qui il rendering è software).
  await page.evaluate(() => (window.__runtime.adaptiveQuality = false));
  // Selettore del fondamentale, da tastiera e per etichetta accessibile.
  const select = page.getByLabel('Fondamentale di ricezione');
  result.checks.defaultAuto = (await select.inputValue()) === 'auto';
  await select.selectOption('bagher');
  await page.waitForFunction(() => window.__runtime.sim.techniqueMode === 'bagher');
  await page.getByTestId('btn-run').click();
  await page.getByTestId('hud-state').filter({ hasText: 'In esecuzione' }).waitFor();

  /** Avanza a passo fisso fino a `stop` (o `max` tick) e inquadra di lato il giocatore. */
  const advance = (arg) =>
    page.evaluate(({ stop, max }) => {
      const rt = window.__runtime;
      const sim = rt.sim;
      sim.start();
      for (let i = 0; i < max; i++) {
        sim.tick();
        if (stop && sim.phase === stop) break;
      }
      const phase = sim.phase; // in pausa la macchina conserva le fasi nella history
      const technique = sim.status().technique?.technique ?? null;
      sim.pause();
      const b = sim.root.measuredPose();
      rt.view.setCameraView({ x: b.x + 0.35, y: b.y - 3.8, z: 1.2 }, { x: b.x + 0.35, y: b.y, z: 1.05 });
      const p = sim.engine.ballPosition();
      return { t: sim.engine.time, phase, ballZ: p.z, technique };
    }, arg);
  await advance({ stop: 'impact', max: 8000 });
  await advance({ stop: 'platform', max: 4000 });
  await advance({ stop: null, max: 240 });
  result.hudTechnique = await page.getByTestId('hud-technique').innerText();
  result.checks.hudShowsBagher = /Bagher/.test(result.hudTechnique);
  await sleep(800);
  await page.getByTestId('scene').screenshot();
  const shots = [];
  for (let k = 0; k < FRAMES; k++) {
    result.frames.push(await advance({ stop: null, max: STEP_MS }));
    await sleep(400);
    shots.push((await page.getByTestId('scene').screenshot()).toString('base64'));
  }
  const phases = result.frames.map((f) => f.phase);
  result.checks.wholeGesture = ['platform', 'crouch', 'strike', 'follow'].every((p) => phases.includes(p));
  result.hudCounts = await page.getByTestId('hud-technique-counts').innerText();
  result.checks.counted = Number(result.hudCounts.split('/')[1]) >= 2;
  const cols = 4;
  const html = `<html><body style="margin:0;background:#fff"><div style="display:grid;grid-template-columns:repeat(${cols},300px)">${shots
    .map((s, i) => `<div style="position:relative"><img src="data:image/png;base64,${s}" style="width:300px;height:300px;object-fit:cover"><span style="position:absolute;left:4px;top:2px;font:12px sans-serif">${i} ${result.frames[i].phase}</span></div>`)
    .join('')}</div></body></html>`;
  const sheet = await browser.newPage({ viewport: { width: cols * 300, height: Math.ceil(FRAMES / cols) * 300 } });
  await sheet.setContent(html);
  await sheet.screenshot({ path: new URL('filmstrip-bagher.png', OUT).pathname });
  result.ok = result.errors.length === 0 && Object.values(result.checks).every(Boolean);
} catch (e) {
  result.error = String(e?.stack ?? e);
  result.ok = false;
} finally {
  await browser?.close();
  server.kill();
  writeFileSync(new URL('filmstrip-bagher.json', OUT), JSON.stringify(result, null, 2));
  console.log(JSON.stringify({ ok: result.ok, error: result.error, checks: result.checks, errors: result.errors }));
  process.exit(result.ok ? 0 : 1);
}
