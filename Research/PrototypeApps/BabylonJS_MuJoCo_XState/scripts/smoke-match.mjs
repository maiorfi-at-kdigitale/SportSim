// Smoke test della PARTITA in browser reale (Chromium via Playwright) sulla build di produzione.
// Uso: npm run build && npm run smoke:match   (avvia `vite preview` su 127.0.0.1:4178)
// Verifica campo e rete, uomini per lato, altezza e tensione, scambi nel MuJoCo del browser, cambio di modalità.
import { spawn } from 'node:child_process';
import { mkdirSync, writeFileSync } from 'node:fs';
import { chromium } from 'playwright';

const OUT = new URL('../validation/', import.meta.url);
mkdirSync(OUT, { recursive: true });
const PORT = 4178;
const URL_APP = `http://127.0.0.1:${PORT}/`;
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const server = spawn(new URL('../node_modules/.bin/vite', import.meta.url).pathname, ['preview', '--port', String(PORT), '--strictPort'], {
  cwd: new URL('..', import.meta.url),
  stdio: 'ignore',
});
const result = { url: URL_APP, startedAt: new Date().toISOString(), checks: {}, consoleErrors: [], pageErrors: [] };
let browser;
try {
  for (let i = 0; i < 60; i++) {
    try {
      if ((await fetch(URL_APP)).ok) break;
    } catch {}
    await sleep(250);
  }
  browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const page = await browser.newPage({ viewport: { width: 1400, height: 900 } });
  page.on('console', (m) => m.type() === 'error' && result.consoleErrors.push(m.text()));
  page.on('pageerror', (e) => result.pageErrors.push(String(e)));
  await page.goto(URL_APP);
  const hud = (id) => page.getByTestId(id).innerText();
  const shot = (name) => page.getByTestId('scene').screenshot({ path: new URL(`screenshot-partita-${name}.png`, OUT).pathname });
  const sim = (fn) => page.evaluate(fn);
  await page.getByTestId('hud-state').filter({ hasText: 'Pronto' }).waitFor({ timeout: 60000 });
  await sim(() => (window.__runtime.adaptiveQuality = false));
  result.checks.matchByDefault = await page.getByTestId('mode-match').isChecked();
  result.checks.defaults =
    (await page.getByTestId('match-sideA').inputValue()) === '3' &&
    (await page.getByTestId('match-sideB').inputValue()) === '3' &&
    (await page.getByTestId('match-net-height').inputValue()) === '240';
  await sleep(1500);
  await shot('pronta');

  const set = async (id, value) => {
    const field = page.getByTestId(id);
    await field.fill(value);
    await field.press('Enter');
    await sleep(400);
    return field.inputValue();
  };
  result.checks.sideA = (await set('match-sideA', '4')) === '4';
  result.checks.sideClamped = (await set('match-sideB', '9')) === '6';
  result.checks.sideB = (await set('match-sideB', '2')) === '2';
  result.checks.players = await sim(() => window.__runtime.sim.playerCount === 6);
  result.checks.netHeight = (await set('match-net-height', '224')) === '224' && (await sim(() => window.__runtime.sim.net.height === 2.24));
  result.checks.netClamped = (await set('match-net-height', '50')) === '100';
  await set('match-net-height', '240');
  await page.getByTestId('match-net-tension').fill('800');
  await sleep(300);
  result.checks.tension = await sim(() => window.__runtime.sim.net.tension === 800);
  await set('match-sideA', '3');
  await set('match-sideB', '3');

  await page.getByTestId('btn-run').click();
  await page.waitForFunction(() => window.__runtime.sim.hits.length >= 2, null, { timeout: 120000 });
  await shot('scambio');
  await page.getByTestId('hud-set-speed').filter({ hasText: 'di 10' }).waitFor({ timeout: 120000 });
  result.call = `${await hud('hud-set-speed')} · ${await hud('hud-set-position')}`;
  result.checks.setCall = /^(10|[1-9]) di 10 · [+−]?[0-5][RP] \(squadra [AB]\)$/.test(result.call);
  await page.getByTestId('hud-set-position').scrollIntoViewIfNeeded();
  await page.screenshot({ path: new URL('screenshot-partita-chiamata.png', OUT).pathname });
  await page.waitForFunction(() => window.__runtime.sim.points.length >= 2 && window.__runtime.sim.hits.length >= 6, null, { timeout: 240000 });
  result.stats = await sim(() => {
    const s = window.__runtime.sim;
    return { time: s.engine.time, hits: s.hits.map((h) => `${h.rally}:p${h.player}:${h.touch}:${h.kind}`), score: s.score, spikes: s.spikes.length };
  });
  result.checks.running = (await hud('hud-state')) === 'In esecuzione';
  result.checks.score = /^\d+ – \d+$/.test(await hud('hud-score'));

  // Rete da vicino, con il pallone lanciato contro la maglia.
  await sim(() => {
    const r = window.__runtime;
    r.view.setCameraView({ x: -5, y: -6.5, z: 3.2 }, { x: 0, y: 1, z: 2 });
    // I tick sono eseguiti qui, fuori dal ciclo dei frame, per fermarsi a rete deformata.
    r.start();
    r.sim.engine.qpos().set([-1.2, 1, 2], r.sim.engine.ballQposAdr);
    r.sim.engine.strikeBall({ x: 14, y: 0, z: 1.2 });
    for (let i = 0; i < 600 && r.sim.net.maxDeflection() < 0.09; i++) r.sim.tick();
    r.pause();
  });
  await sleep(1500);
  result.deflection = await sim(() => window.__runtime.sim.net.maxDeflection());
  result.checks.netDeforms = result.deflection > 0.02;
  await shot('rete');

  await page.getByTestId('mode-training').check();
  await sleep(1500);
  result.checks.training = await sim(() => window.__runtime.sim.playerCount === 1 && window.__runtime.sim.net === undefined);
  await shot('allenamento');
  await page.getByTestId('mode-match').check();
  await sleep(1500);
  result.checks.backToMatch = await sim(() => window.__runtime.sim.playerCount === 6 && window.__runtime.activeLoops === 1);
  result.checks.noErrors = !result.consoleErrors.length && !result.pageErrors.length;
} catch (e) {
  result.error = String(e);
} finally {
  await browser?.close();
  server.kill();
}
result.ok = !result.error && Object.values(result.checks).every(Boolean);
writeFileSync(new URL('smoke-match.json', OUT), JSON.stringify(result, null, 2));
console.log(JSON.stringify(result, null, 2));
process.exit(result.ok ? 0 : 1);
