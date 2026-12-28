// Sequenza di fotogrammi laterali della schiacciata nell'app reale (Chromium via Playwright, build di
// produzione), da confrontare con i video di riferimento (KDP-78), più uno smoke del selettore.
// Uso: npm run build && npm run filmstrip:spike   (avvia `vite preview` su 127.0.0.1:4177)
// Output: validation/filmstrip-spike.png e validation/filmstrip-spike.json.
import { spawn } from 'node:child_process';
import { mkdirSync, writeFileSync } from 'node:fs';
import { chromium } from 'playwright';

const OUT = new URL('../validation/', import.meta.url);
mkdirSync(OUT, { recursive: true });
const PORT = 4177;
const URL_APP = `http://127.0.0.1:${PORT}/`;
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

const server = spawn(new URL('../node_modules/.bin/vite', import.meta.url).pathname, ['preview', '--port', String(PORT), '--strictPort'], {
  cwd: new URL('..', import.meta.url),
  stdio: 'ignore',
});
const result = { checks: {}, frames: [], errors: [] };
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
  await page.evaluate(() => (window.__runtime.adaptiveQuality = false));
  const select = page.getByLabel('Fondamentale di ricezione');
  await select.selectOption('schiacciata');
  await page.waitForFunction(() => window.__runtime.sim.techniqueMode === 'schiacciata');
  await page.getByTestId('btn-run').click();
  await page.getByTestId('hud-state').filter({ hasText: 'In esecuzione' }).waitFor();

  /** Avanza fino alla fase `stop` dello schiacciatore (o di `ticks` passi) e lo inquadra di lato. */
  const advance = (arg) =>
    page.evaluate(({ stop, ticks }) => {
      const rt = window.__runtime;
      const sim = rt.sim;
      sim.start();
      for (let i = 0; i < (stop ? 40000 : ticks); i++) {
        sim.tick();
        if (stop && sim.players[0].phase === stop) break;
      }
      const phase = sim.players[0].phase;
      sim.pause();
      const b = sim.players[0].root.measuredPose();
      rt.view.setCameraView({ x: b.x + 0.4, y: b.y - 7, z: 2.2 }, { x: b.x + 0.4, y: b.y, z: 2 });
      const p = sim.engine.ballPosition();
      return { t: Number(sim.engine.time.toFixed(2)), phase, ballZ: Number(p.z.toFixed(2)) };
    }, arg);
  const shots = [];
  const capture = async (arg) => {
    result.frames.push(await advance(arg));
    await sleep(500);
    shots.push((await page.getByTestId('scene').screenshot()).toString('base64'));
  };
  await capture({ stop: 'approach' });
  for (const ticks of [350, 350]) await capture({ ticks });
  await capture({ stop: 'takeoff' });
  await capture({ ticks: 500 });
  await capture({ stop: 'cock' });
  await capture({ ticks: 200 });
  await capture({ stop: 'swing' });
  await capture({ ticks: 90 });
  await capture({ stop: 'finish' });
  await capture({ ticks: 200 });
  await capture({ ticks: 400 });

  const phases = result.frames.map((f) => f.phase);
  result.checks.wholeGesture = ['approach', 'takeoff', 'cock', 'swing', 'finish'].every((p) => phases.includes(p));
  result.lastSpike = await page.getByTestId('hud-last-spike').innerText();
  result.checks.hudShowsSpike = /km\/h/.test(result.lastSpike);
  result.hudCounts = await page.getByTestId('hud-technique-counts').innerText();
  result.checks.counted = Number(result.hudCounts.split('/')[2]) >= 1;
  const cols = 4;
  const html = `<html><body style="margin:0;background:#fff"><div style="display:grid;grid-template-columns:repeat(${cols},400px)">${shots
    .map((s, i) => `<div style="position:relative"><img src="data:image/png;base64,${s}" style="width:400px;height:400px;object-fit:cover"><span style="position:absolute;left:4px;top:2px;font:14px sans-serif;background:#fff">${i} ${result.frames[i].phase} palla ${result.frames[i].ballZ} m</span></div>`)
    .join('')}</div></body></html>`;
  const sheet = await browser.newPage({ viewport: { width: cols * 400, height: Math.ceil(shots.length / cols) * 400 } });
  await sheet.setContent(html);
  await sheet.screenshot({ path: new URL('filmstrip-spike.png', OUT).pathname });
  await page.screenshot({ path: new URL('filmstrip-spike-app.png', OUT).pathname });
  result.ok = result.errors.length === 0 && Object.values(result.checks).every(Boolean);
} catch (e) {
  result.error = String(e?.stack ?? e);
  result.ok = false;
} finally {
  await browser?.close();
  server.kill();
  writeFileSync(new URL('filmstrip-spike.json', OUT), JSON.stringify(result, null, 2));
  console.log(JSON.stringify({ ok: result.ok, error: result.error, checks: result.checks, errors: result.errors, lastSpike: result.lastSpike, frames: result.frames }));
  process.exit(result.ok ? 0 : 1);
}
