// Smoke test in browser reale (Chromium via Playwright) sulla build di produzione.
// Uso: npm run build && npm run smoke   (avvia `vite preview` su 127.0.0.1:4174)
import { spawn } from 'node:child_process';
import { mkdirSync, writeFileSync } from 'node:fs';
import { chromium } from 'playwright';

const OUT = new URL('../validation/', import.meta.url);
mkdirSync(OUT, { recursive: true });
const URL_APP = 'http://127.0.0.1:4174/';
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

// vite lanciato direttamente (non via npx): così server.kill() termina davvero il server e non resta
// un `vite preview` orfano che blocca i comandi successivi (lock di Vite sulla cartella).
// stdio 'ignore': un pipe non letto si riempie e può bloccare il server.
const server = spawn(new URL('../node_modules/.bin/vite', import.meta.url).pathname, ['preview'], {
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

  // Primi piani delle texture procedurali (atleta davanti/dietro, pallone), poi camera ripristinata.
  const closeUps = [
    ['screenshot-texture-atleta.png', { x: 1.6, y: -0.3, z: 1.4 }, { x: 0, y: 0, z: 1.2 }],
    ['screenshot-texture-schiena.png', { x: -1.6, y: 0.3, z: 1.4 }, { x: 0, y: 0, z: 1.2 }],
    ['screenshot-texture-pallone.png', { x: 0.5, y: -0.3, z: 3.7 }, { x: 0.06, y: 0, z: 3.6 }],
  ];
  const initialView = await page.evaluate(() => window.__runtime.view.cameraView());
  for (const [file, pos, target] of closeUps) {
    await page.evaluate(([p, t]) => window.__runtime.view.setCameraView(p, t), [pos, target]);
    await sleep(600);
    await page.getByTestId('scene').screenshot({ path: new URL(file, OUT).pathname });
  }
  await page.evaluate((v) => window.__runtime.view.setCameraView(v.position, v.target), initialView);
  result.checks.textureCloseUps = true;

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
      const sim = window.__runtime.sim;
      const e = sim.engine;
      // Vicino all'apice del rilancio corrente (target estratto per ogni ciclo, 5,4 ± 1 m).
      if (sim.telemetry.cycles.size > 0 && sim.status().ballPhase && e.ballPosition().z > sim.targetZ - 0.6 && e.ballVelocity().z > -1.5) {
        window.__runtime.pause();
        return true;
      }
      return false;
    });
    if (paused) {
      await page.getByTestId('hud-state').filter({ hasText: 'In pausa' }).waitFor();
      await sleep(400);
      result.screenshotApexBallZ = await page.evaluate(() => window.__runtime.sim.engine.ballPosition().z);
      result.screenshotTargetZ = await page.evaluate(() => window.__runtime.sim.targetZ);
      result.screenshotArms = await hud('hud-phase');
      await page.screenshot({ path: new URL('screenshot-apice.png', OUT).pathname });
      await page.getByTestId('btn-run').click();
      await page.getByTestId('hud-state').filter({ hasText: 'In esecuzione' }).waitFor();
      apexShot = true;
      break;
    }
    await sleep(20);
  }
  result.checks.apexScreenshot = apexShot;

  // Impatto: vista laterale ravvicinata (schiena inclinata, mani davanti alla fronte), poi camera ripristinata.
  let contactShot = false;
  const t1 = Date.now();
  while (Date.now() - t1 < 40000) {
    const paused = await page.evaluate(() => {
      const rt = window.__runtime;
      const ph = rt.sim.phase;
      if (ph === 'contact' || ph === 'push') {
        rt.pause();
        return true;
      }
      return false;
    });
    if (paused) {
      await page.getByTestId('hud-state').filter({ hasText: 'In pausa' }).waitFor();
      result.contactPhase = await hud('hud-phase');
      result.contactArmsHudWhilePaused = result.contactPhase;
      result.contactLocomotionHudWhilePaused = await hud('hud-locomotion');
      // Sguardo come volontà IK in ricezione: l'HUD riporta se è realizzabile o al limite del collo.
      result.gazeHudAtContact = await hud('hud-gaze');
      result.checks.gazeIkShownInHud = ['realizzabile', 'al limite del collo'].includes(result.gazeHudAtContact);
      await page.evaluate(() => {
        const v = window.__runtime.view;
        v.userData = v.cameraView();
        v.setCameraView({ x: 0.3, y: -3.0, z: 1.75 }, { x: 0.0, y: 0, z: 1.55 });
      });
      await sleep(600);
      await page.screenshot({ path: new URL('screenshot-contatto.png', OUT).pathname });
      await page.evaluate(() => {
        const v = window.__runtime.view;
        v.setCameraView(v.userData.position, v.userData.target);
      });
      await page.getByTestId('btn-run').click();
      await page.getByTestId('hud-state').filter({ hasText: 'In esecuzione' }).waitFor();
      contactShot = true;
      break;
    }
    await sleep(10);
  }
  result.checks.contactScreenshot = contactShot;
  result.checks.pausedHudKeepsPhases = contactShot && result.contactPhase !== '—' && result.contactLocomotionHudWhilePaused !== '—';

  // FPS osservato su 5 s di esecuzione; dopo 20 s di tempo reale si leggono i rilanci.
  await sleep(5000);
  result.fpsObserved = await page.evaluate(() => window.__runtime.sim && Number(document.querySelector('[data-testid=hud-fps]').textContent));
  result.cyclesAfterRun = Number(await hud('hud-cycles'));

  // Pannello della macchina a stati: albero con stati attivi di entrambe le sottomacchine e registro.
  result.stateTree = await page.evaluate(() => {
    const tree = document.querySelector('[data-testid=state-tree]');
    return {
      activeLeaves: [...tree.querySelectorAll('li[aria-current=true] > .node')].map((n) => n.textContent.replace(/\s+/g, ' ').trim()),
      transitionsShown: document.querySelectorAll('[data-testid=transitions] li').length,
      locomotionHud: document.querySelector('[data-testid=hud-locomotion]').textContent.trim(),
    };
  });
  result.checks.stateTreeShowsBothSubmachines =
    result.stateTree.activeLeaves.some((l) => /appoggio|volo|ammortizzazione|spinta/.test(l)) &&
    result.stateTree.activeLeaves.length >= 2;
  result.checks.transitionsLogged = result.stateTree.transitionsShown >= 5;
  // Target diversi tra i rilanci registrati.
  result.cycleTargets = await page.evaluate(() => window.__runtime.sim.telemetry.cycles.toArray().map((c) => +c.target.toFixed(3)));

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
