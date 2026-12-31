// Sequenza di fotogrammi laterali della corsa nell'app reale (Chromium via Playwright, build di
// produzione), da confrontare con il video di riferimento della corsa (KDP-75).
// Uso: npm run build && npm run filmstrip   (avvia `vite preview` su 127.0.0.1:4175)
// Opzioni: FILMSTRIP_SPEED (m/s, default 2.5), FILMSTRIP_FRAMES (default 12), FILMSTRIP_STEP_MS (default 33).
// Output: validation/filmstrip-corsa.png (griglia 4 colonne) e validation/filmstrip-corsa.json.
import { spawn } from 'node:child_process';
import { mkdirSync, writeFileSync } from 'node:fs';
import { chromium } from 'playwright';

const OUT = new URL('../validation/', import.meta.url);
mkdirSync(OUT, { recursive: true });
const PORT = 4175;
const URL_APP = `http://127.0.0.1:${PORT}/?modo=allenamento`;
const SPEED = Number(process.env.FILMSTRIP_SPEED ?? 2.5);
const FRAMES = Number(process.env.FILMSTRIP_FRAMES ?? 12);
const STEP_MS = Number(process.env.FILMSTRIP_STEP_MS ?? 33);
const NAME = process.env.FILMSTRIP_NAME ?? 'filmstrip-corsa';
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

const server = spawn(new URL('../node_modules/.bin/vite', import.meta.url).pathname, ['preview', '--port', String(PORT), '--strictPort'], {
  cwd: new URL('..', import.meta.url),
  stdio: 'ignore',
});
const result = { speed: SPEED, frames: [], errors: [] };
let browser;
try {
  for (let i = 0; i < 60; i++) {
    try {
      if ((await fetch(URL_APP)).ok) break;
    } catch {}
    await sleep(250);
  }
  browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const page = await browser.newPage({ viewport: { width: 900, height: 900 } });
  page.on('pageerror', (e) => result.errors.push(String(e)));
  await page.goto(URL_APP);
  await page.getByTestId('hud-state').filter({ hasText: 'Pronto' }).waitFor({ timeout: 30000 });
  // Immagini confrontabili: niente riduzione automatica della grafica (qui il rendering è software).
  await page.evaluate(() => (window.__runtime.adaptiveQuality = false));
  await page.evaluate(() => {
    const sim = window.__runtime.sim;
    sim.setLocomotionMode('manual');
    const tick = sim.tick.bind(sim);
    sim.tick = () => {
      const q = sim.root.measuredPose();
      sim.engine.respawnBall({ x: q.x + 30, y: q.y, z: 30 });
      return tick();
    };
  });
  await page.getByTestId('btn-run').click();
  await page.getByTestId('hud-state').filter({ hasText: 'In esecuzione' }).waitFor();
  // Corsa rettilinea lungo +X del mondo; cattura dopo 1,8 s (il campo è ±5,5 m).
  await page.evaluate(async (speed) => {
    const rt = window.__runtime;
    const sim = rt.sim;
    rt.pause();
    sim.start();
    sim.setManualIntent({ kind: 'move', direction: 0, frame: 'world', speed, heading: { mode: 'hold' } });
    for (let i = 0; i < 1800; i++) sim.tick();
    sim.pause();
  }, SPEED);
  const shots = [];
  // Primo fotogramma dopo un cambio di telecamera: il canvas può essere ancora vuoto.
  await page.evaluate(() => {
    const b = window.__runtime.sim.root.measuredPose();
    window.__runtime.view.setCameraView({ x: b.x, y: b.y - 3.6, z: 1.0 }, { x: b.x, y: b.y, z: 0.95 });
  });
  await sleep(800);
  await page.getByTestId('scene').screenshot();
  for (let k = 0; k < FRAMES; k++) {
    const info = await page.evaluate((stepMs) => {
      const sim = window.__runtime.sim;
      sim.start();
      for (let i = 0; i < stepMs; i++) sim.tick();
      sim.pause();
      const b = sim.root.measuredPose();
      window.__runtime.view.setCameraView({ x: b.x, y: b.y - 3.6, z: 1.0 }, { x: b.x, y: b.y, z: 0.95 });
      const loco = sim.players[0].locomotion;
      return { t: sim.engine.time, mode: loco.mode, support: loco.observation().support, phase: sim.players[0].phase, speed: Math.hypot(sim.root.measuredTwist().vx, sim.root.measuredTwist().vy) };
    }, STEP_MS);
    await sleep(500);
    shots.push((await page.getByTestId('scene').screenshot()).toString('base64'));
    result.frames.push(info);
  }
  const cols = 4;
  const html = `<html><body style="margin:0;background:#fff"><div style="display:grid;grid-template-columns:repeat(${cols},300px)">${shots
    .map((s, i) => `<div style="position:relative"><img src="data:image/png;base64,${s}" style="width:300px;height:300px;object-fit:cover"><span style="position:absolute;left:4px;top:2px;font:12px sans-serif">${i} ${result.frames[i].support ?? 'volo'}</span></div>`)
    .join('')}</div></body></html>`;
  const sheet = await browser.newPage({ viewport: { width: cols * 300, height: Math.ceil(FRAMES / cols) * 300 } });
  await sheet.setContent(html);
  await sheet.screenshot({ path: new URL(`${NAME}.png`, OUT).pathname });
  result.ok = result.errors.length === 0;
} catch (e) {
  result.error = String(e?.stack ?? e);
  result.ok = false;
} finally {
  await browser?.close();
  server.kill();
  writeFileSync(new URL(`${NAME}.json`, OUT), JSON.stringify(result, null, 2));
  console.log(JSON.stringify({ ok: result.ok, error: result.error, frames: result.frames.length }));
  process.exit(result.ok ? 0 : 1);
}
