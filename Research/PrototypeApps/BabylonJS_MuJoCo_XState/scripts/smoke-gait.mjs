// Smoke del passo (KDP-75) in browser reale (Chromium via Playwright) sulla build di produzione.
// Uso: npm run build && npm run smoke:gait   (avvia `vite preview` su 127.0.0.1:4174)
// Pallone tenuto fermo lontano (braccia a riposo, nessun salto), poi in modalità manuale: attesa
// reattiva, camminata laterale a 4 km/h, corsa orientata (con volo) e frenata. Per ogni stato:
// HUD (andatura, regione `locomotion`), screenshot laterale ravvicinato, assenza di errori.
import { spawn } from 'node:child_process';
import { mkdirSync, writeFileSync } from 'node:fs';
import { chromium } from 'playwright';

const OUT = new URL('../validation/', import.meta.url);
mkdirSync(OUT, { recursive: true });
const URL_APP = 'http://127.0.0.1:4174/?modo=allenamento';
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

const server = spawn(new URL('../node_modules/.bin/vite', import.meta.url).pathname, ['preview'], {
  cwd: new URL('..', import.meta.url),
  stdio: 'ignore',
});
const result = { url: URL_APP, startedAt: new Date().toISOString(), checks: {}, states: {}, consoleErrors: [], pageErrors: [] };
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
  // Immagini confrontabili: niente riduzione automatica della grafica (qui il rendering è software).
  await page.evaluate(() => (window.__runtime.adaptiveQuality = false));
  // Pallone parcheggiato 30 m sopra e davanti all'atleta prima di ogni passo fisico.
  await page.evaluate(() => {
    const sim = window.__runtime.sim;
    // Modalità manuale (ferma): l'inseguimento automatico correrebbe verso il pallone parcheggiato.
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

  /** Attende (tempo simulato) che la condizione sull'atleta sia vera, poi mette in pausa e fotografa. */
  const shot = async (key, file, cond, timeoutS = 12) => {
    const ok = await page.evaluate(
      ([c, timeout]) =>
        new Promise((resolve) => {
          const rt = window.__runtime;
          const sim = rt.sim;
          const t0 = sim.engine.time;
          const test = new Function('sim', 'loco', `return ${c};`);
          const poll = () => {
            const loco = sim.players[0].locomotion;
            if (test(sim, loco)) {
              rt.pause();
              resolve(true);
            } else if (sim.engine.time - t0 > timeout) resolve(false);
            else requestAnimationFrame(poll);
          };
          poll();
        }),
      [cond, timeoutS],
    );
    if (!ok) {
      result.states[key] = { reached: false };
      return false;
    }
    await page.getByTestId('hud-state').filter({ hasText: 'In pausa' }).waitFor();
    const info = await page.evaluate(() => {
      const sim = window.__runtime.sim;
      const loco = sim.players[0].locomotion;
      const b = sim.root.measuredPose();
      const v = window.__runtime.view;
      v.setCameraView({ x: b.x + 0.4, y: b.y - 3.2, z: 1.5 }, { x: b.x, y: b.y, z: 1.0 });
      const tw = sim.root.measuredTwist();
      return { mode: loco.mode, support: loco.observation().support, speed: Math.hypot(tw.vx, tw.vy), yaw: b.yaw, time: sim.engine.time };
    });
    await sleep(700);
    await page.getByTestId('scene').screenshot({ path: new URL(file, OUT).pathname });
    result.states[key] = { reached: true, ...info, hudGait: await hud('hud-gait'), hudLocomotion: await hud('hud-locomotion'), hudRequested: await hud('hud-requested-speed'), screenshot: file };
    await page.getByTestId('btn-run').click();
    await page.getByTestId('hud-state').filter({ hasText: 'In esecuzione' }).waitFor();
    return true;
  };

  // 1) Attesa reattiva: appoggio singolo nel passo sul posto (piede libero alzato).
  await shot('attesa', 'screenshot-attesa-reattiva.png', "sim.engine.time > 1.5 && loco.mode === 'ready' && loco.observation().support === 'sx'");
  result.checks.readyHud = /Attesa reattiva/.test(result.states.attesa?.hudGait ?? '') && /Attesa reattiva · appoggio sinistro/.test(result.states.attesa?.hudLocomotion ?? '');

  // 2) Camminata laterale a destra a 4 km/h, senza voltarsi.
  await page.evaluate(() => {
    const sim = window.__runtime.sim;
    sim.setManualIntent({ kind: 'move', direction: -Math.PI / 2, frame: 'local', speed: 4 / 3.6, heading: { mode: 'hold' } });
    window.__yaw0 = sim.root.measuredPose().yaw;
  });
  await shot('camminataLaterale', 'screenshot-camminata-laterale.png', "loco.mode === 'walking' && Math.hypot(sim.motion.velocity.vx, sim.motion.velocity.vy) > 1.0 && loco.observation().support === 'dx'");
  result.checks.lateralWalkHud = /Camminata/.test(result.states.camminataLaterale?.hudGait ?? '') && !/volo/i.test(result.states.camminataLaterale?.hudLocomotion ?? '');
  result.checks.lateralWalkKeepsYaw = Math.abs((result.states.camminataLaterale?.yaw ?? 99) - (await page.evaluate(() => window.__yaw0))) < 0.05;

  // 3) Corsa orientata (comando all'indietro a 2,5 m/s): ri-orientamento, poi corsa con fase di volo.
  await page.evaluate(() => window.__runtime.sim.setManualIntent({ kind: 'move', direction: Math.PI, frame: 'world', speed: 2.5, heading: { mode: 'hold' } }));
  await shot('rotazione', 'screenshot-riorientamento.png', "loco.mode === 'turning'");
  await shot('corsaVolo', 'screenshot-corsa-volo.png', "loco.mode === 'running' && loco.gaitWeights.run > 0.95 && loco.observation().support === null");
  result.checks.runFlightHud = /Corsa/.test(result.states.corsaVolo?.hudGait ?? '') && /Corsa · volo/.test(result.states.corsaVolo?.hudLocomotion ?? '');

  // 4) Frenata e ritorno in attesa.
  await page.evaluate(() => window.__runtime.sim.setManualIntent({ kind: 'stop', heading: { mode: 'hold' } }));
  await shot('frenata', 'screenshot-frenata.png', "loco.mode === 'braking'");
  await shot('ritornoAttesa', 'screenshot-ritorno-attesa.png', "loco.mode === 'ready' && Math.hypot(sim.motion.velocity.vx, sim.motion.velocity.vy) === 0");
  result.checks.brakingThenReady = result.states.frenata?.reached === true && result.states.ritornoAttesa?.reached === true;
  result.checks.allStatesReached = Object.values(result.states).every((s) => s.reached);
  result.checks.noErrors = result.consoleErrors.length === 0 && result.pageErrors.length === 0;
  result.ok = Object.values(result.checks).every(Boolean);
} catch (e) {
  result.error = String(e?.stack ?? e);
  result.ok = false;
} finally {
  await browser?.close();
  server.kill();
  result.finishedAt = new Date().toISOString();
  writeFileSync(new URL('smoke-gait.json', OUT), JSON.stringify(result, null, 2));
  console.log(JSON.stringify(result.checks, null, 2));
  process.exit(result.ok ? 0 : 1);
}
