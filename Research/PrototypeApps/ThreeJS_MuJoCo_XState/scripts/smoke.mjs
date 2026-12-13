// Smoke test in browser reale (Chromium via Playwright) sulla build di produzione.
// Uso: npm run build && npm run smoke   (avvia `vite preview` su 127.0.0.1:4173)
import { spawn } from 'node:child_process';
import { mkdirSync, writeFileSync } from 'node:fs';
import { chromium } from 'playwright';

const OUT = new URL('../validation/', import.meta.url);
mkdirSync(OUT, { recursive: true });
const URL_APP = 'http://127.0.0.1:4173/';
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

const server = spawn('npx', ['vite', 'preview'], { cwd: new URL('..', import.meta.url), stdio: 'pipe' });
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
  result.browser = `${browser.browserType().name()} ${browser.version()}`;
  const page = await browser.newPage({ viewport: { width: 1400, height: 900 } });
  page.on('console', (m) => {
    if (m.type() === 'error') result.consoleErrors.push(m.text());
  });
  page.on('pageerror', (e) => result.pageErrors.push(String(e)));
  await page.goto(URL_APP);

  const hud = (id) => page.getByTestId(id).innerText();
  await page.getByTestId('hud-state').filter({ hasText: 'Pronto' }).waitFor({ timeout: 30000 });
  result.checks.wasmInitializedAndModelLoaded = true;
  result.gpu = await page.evaluate(() => {
    const gl = document.querySelector('canvas')?.getContext('webgl2');
    const ext = gl?.getExtension('WEBGL_debug_renderer_info');
    return gl ? { vendor: gl.getParameter(ext ? ext.UNMASKED_VENDOR_WEBGL : gl.VENDOR), renderer: gl.getParameter(ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER) } : null;
  });
  result.userAgent = await page.evaluate(() => navigator.userAgent);
  result.checks.sceneCanvasVisible = await page.locator('canvas').isVisible();

  // Tastiera a pagina appena caricata: il primo Tab raggiunge "Avvia", Invio avvia la simulazione.
  await page.keyboard.press('Tab');
  result.firstTabFocus = await page.evaluate(() => `${document.activeElement?.tagName}:${document.activeElement?.textContent?.trim() ?? ''}`);
  result.checks.firstTabFocusIsStart = result.firstTabFocus === 'BUTTON:Avvia';
  result.checks.focusVisibleOutline = await page.evaluate(() => getComputedStyle(document.activeElement).outlineStyle !== 'none');
  await page.keyboard.press('Enter');
  await page.getByTestId('hud-state').filter({ hasText: 'In esecuzione' }).waitFor();
  result.checks.keyboardStart = true;
  result.checks.activeLoopsAfterStart = await page.evaluate(() => window.__runtime.activeLoops);

  // Attende il primo rilancio e cattura lo screenshot vicino all'apice.
  const t0 = Date.now();
  let apexShot = false;
  while (Date.now() - t0 < 40000) {
    // Controllo e pausa nello stesso turno JS della pagina (stessa azione del pulsante Pausa):
    // a pochi fps un clic esterno arriverebbe troppo tardi rispetto all'apice.
    const paused = await page.evaluate(() => {
      const e = window.__runtime.sim.engine;
      if (e.ballPosition().z > 5.0 && e.ballVelocity().z > -1.5) {
        window.__runtime.pause();
        return true;
      }
      return false;
    });
    if (paused) {
      await page.getByTestId('hud-state').filter({ hasText: 'In pausa' }).waitFor();
      await sleep(400);
      result.screenshotApexBallZ = await page.evaluate(() => window.__runtime.sim.engine.ballPosition().z);
      await page.screenshot({ path: new URL('screenshot-apice.png', OUT).pathname });
      await page.getByTestId('btn-run').click();
      await page.getByTestId('hud-state').filter({ hasText: 'In esecuzione' }).waitFor();
      apexShot = true;
      break;
    }
    await sleep(20);
  }
  result.checks.apexScreenshot = apexShot;

  // FPS osservato su 5 s di esecuzione; dopo 20 s di tempo reale si leggono i rilanci.
  await sleep(5000);
  result.fpsObserved = await page.evaluate(() => window.__runtime.sim && Number(document.querySelector('[data-testid=hud-fps]').textContent));
  result.cyclesAfterRun = Number(await hud('hud-cycles'));

  // Pausa/ripresa: il tempo simulato non avanza in pausa.
  await page.getByTestId('btn-run').click();
  await page.getByTestId('hud-state').filter({ hasText: 'In pausa' }).waitFor();
  const tPause = await page.evaluate(() => window.__runtime.sim.engine.time);
  await sleep(700);
  const tPause2 = await page.evaluate(() => window.__runtime.sim.engine.time);
  result.checks.pauseFreezesTime = tPause === tPause2;
  await page.getByTestId('btn-run').click();
  await page.getByTestId('hud-state').filter({ hasText: 'In esecuzione' }).waitFor();
  await sleep(500);
  result.checks.resumeAdvancesTime = (await page.evaluate(() => window.__runtime.sim.engine.time)) > tPause2;

  // Scheletro on/off + screenshot.
  await page.getByTestId('chk-skeleton').check();
  await sleep(300);
  await page.screenshot({ path: new URL('screenshot-scheletro.png', OUT).pathname });
  await page.getByTestId('chk-skeleton').uncheck();

  // Reset ripetuto: torna a "Pronto", tempo 0, nessun ciclo di frame duplicato.
  for (let i = 0; i < 3; i++) {
    await page.getByTestId('btn-reset').click();
    await page.getByTestId('hud-state').filter({ hasText: 'Pronto' }).waitFor();
    await page.getByTestId('btn-run').click();
    await sleep(200);
  }
  result.checks.activeLoopsAfterResets = await page.evaluate(() => window.__runtime.activeLoops);
  await page.getByTestId('btn-reset').click();
  await page.getByTestId('hud-state').filter({ hasText: 'Pronto' }).waitFor();
  result.checks.timeAfterReset = await page.evaluate(() => window.__runtime.sim.engine.time);

  await page.screenshot({ path: new URL('screenshot-pronto.png', OUT).pathname });
  result.ok =
    result.consoleErrors.length === 0 &&
    result.pageErrors.length === 0 &&
    Object.values(result.checks).every((v) => v !== false) &&
    result.checks.activeLoopsAfterStart === 1 &&
    result.checks.activeLoopsAfterResets === 1;
} catch (e) {
  result.ok = false;
  result.failure = String(e?.stack ?? e);
} finally {
  await browser?.close();
  server.kill();
  result.finishedAt = new Date().toISOString();
  writeFileSync(new URL('smoke.json', OUT), JSON.stringify(result, null, 2));
  console.log(JSON.stringify(result, null, 2));
  process.exit(result.ok ? 0 : 1);
}
