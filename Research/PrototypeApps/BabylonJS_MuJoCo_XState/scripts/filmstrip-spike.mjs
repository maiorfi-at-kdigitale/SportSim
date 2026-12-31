// Sequenza di fotogrammi laterali della schiacciata nell'app reale (Chromium via Playwright, build di
// produzione), da confrontare con i video di riferimento (KDP-79), più uno smoke del selettore.
// Uso: npm run build && npm run filmstrip:spike   (avvia `vite preview` su 127.0.0.1:4177)
// Output: validation/filmstrip-spike.png e validation/filmstrip-spike.json.
import { spawn } from 'node:child_process';
import { mkdirSync, writeFileSync } from 'node:fs';
import { chromium } from 'playwright';

const OUT = new URL('../validation/', import.meta.url);
mkdirSync(OUT, { recursive: true });
const PORT = 4177;
const URL_APP = `http://127.0.0.1:${PORT}/?modo=allenamento`;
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

  /**
   * Avanza fino a `tau` secondi dall'impatto previsto della schiacciata (il primo fotogramma ne attende
   * una nuova) e inquadra lo schiacciatore: di lato o da dietro, con la camera ferma sul punto d'impatto.
   */
  const advance = (arg) =>
    page.evaluate(({ tau, fresh, view, hand }) => {
      const rt = window.__runtime;
      const sim = rt.sim;
      const pl = sim.players[0];
      pl.hand = hand;
      pl.controller.hand = hand;
      sim.start();
      if (fresh) {
        for (let i = 0; i < 60000 && sim.attack; i++) sim.tick();
        for (let i = 0; i < 60000 && !(sim.attack && !sim.attack.plan.standing && pl.phase === 'approach'); i++) sim.tick();
        window.__spike = { ...sim.attack.plan.contact, yaw: sim.attack.plan.yaw, time: sim.attack.plan.time };
      }
      for (let i = 0; i < 60000; i++) {
        if (sim.attack) window.__spike.time = sim.attack.plan.time;
        if (sim.engine.time - window.__spike.time >= tau) break;
        sim.tick();
      }
      const phase = pl.phase;
      sim.pause();
      const c = window.__spike;
      // Di lato: dalla parte del braccio che colpisce; da dietro: alle spalle.
      const a = view === 'side' ? c.yaw + (hand === 'right' ? -Math.PI / 2 : Math.PI / 2) : c.yaw + Math.PI;
      const at = { x: c.x - 0.8 * Math.cos(c.yaw), y: c.y - 0.8 * Math.sin(c.yaw) };
      rt.view.setCameraView({ x: at.x + 6.5 * Math.cos(a), y: at.y + 6.5 * Math.sin(a), z: 2.1 }, { ...at, z: 1.9 });
      const b = pl.root.measuredPose();
      const p = sim.engine.ballPosition();
      return { tau, view, hand, phase, ballZ: Number(p.z.toFixed(2)), x: Number(b.x.toFixed(2)), y: Number(b.y.toFixed(2)) };
    }, arg);
  const shots = [];
  const capture = async (arg) => {
    result.frames.push(await advance(arg));
    await sleep(500);
    shots.push((await page.getByTestId('scene').screenshot()).toString('base64'));
  };
  const TAUS = [-1.5, -0.82, -0.62, -0.42, -0.24, -0.1, 0.0, 0.1, 0.22, 0.34, 0.55, 0.85];
  for (const [view, hand] of [['side', 'right'], ['back', 'right'], ['back', 'left']]) {
    for (const [i, tau] of TAUS.entries()) await capture({ tau, fresh: i === 0, view, hand });
  }

  const phases = result.frames.map((f) => f.phase);
  result.checks.wholeGesture = ['approach', 'takeoff', 'cock', 'swing', 'finish'].every((p) => phases.includes(p));
  result.lastSpike = await page.getByTestId('hud-last-spike').innerText();
  result.checks.hudShowsSpike = /km\/h/.test(result.lastSpike);
  result.hudCounts = await page.getByTestId('hud-technique-counts').innerText();
  result.checks.counted = Number(result.hudCounts.split('/')[2]) >= 1;
  const cols = 6;
  const html = `<html><body style="margin:0;background:#fff"><div style="display:grid;grid-template-columns:repeat(${cols},400px)">${shots
    .map((s, i) => `<div style="position:relative"><img src="data:image/png;base64,${s}" style="width:400px;height:400px;object-fit:cover"><span style="position:absolute;left:4px;top:2px;font:14px sans-serif;background:#fff">${result.frames[i].hand} ${result.frames[i].tau} s ${result.frames[i].phase} palla ${result.frames[i].ballZ} m</span></div>`)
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
