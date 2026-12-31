// Prova nel browser delle impostazioni grafiche sulla build di produzione: ogni parametro viene cambiato a scena
// ferma e deve modificare l'immagine (o il valore che governa) senza errori, senza toccare la simulazione.
// Uso: npm run build && npm run smoke:graphics   → validation/smoke-graphics.json e screenshot-grafica-*.png
import { spawn } from 'node:child_process';
import { writeFileSync } from 'node:fs';
import { chromium } from 'playwright';

const OUT = new URL('../validation/', import.meta.url);
const PORT = 4189;
const URL_APP = `http://127.0.0.1:${PORT}/?modo=allenamento`;
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const server = spawn(new URL('../node_modules/.bin/vite', import.meta.url).pathname, ['preview', '--port', String(PORT), '--strictPort'], {
  cwd: new URL('..', import.meta.url),
  stdio: 'ignore',
});
const result = { startedAt: new Date().toISOString(), checks: {}, effects: {}, problems: [], errors: [] };
let browser;
try {
  for (let i = 0; i < 60; i++) {
    try {
      if ((await fetch(URL_APP)).ok) break;
    } catch {}
    await sleep(250);
  }
  browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const context = await browser.newContext({ viewport: { width: 1400, height: 900 } });
  await context.grantPermissions(['clipboard-read', 'clipboard-write'], { origin: URL_APP });
  const page = await context.newPage();
  // Gli avvisi di WebGL (shader, texture) contano come errori.
  page.on('console', (m) => {
    if (m.type() === 'error' || /BJS -|WebGL|GL_INVALID/.test(m.text())) {
      if (!/GPU stall due to ReadPixels|Babylon\.js v/.test(m.text())) result.errors.push(m.text());
    }
  });
  page.on('pageerror', (e) => result.errors.push(String(e)));
  const ready = () => page.getByTestId('hud-state').filter({ hasText: 'Pronto' }).waitFor({ timeout: 60000 });
  await page.goto(URL_APP);
  await ready();

  /** Attende che la scena ferma smetta di ridisegnarsi, poi riduce l'immagine a un riquadro confrontabile. */
  const shot = async () => {
    for (let i = 0, last = -1; i < 80; i++) {
      const f = await page.evaluate(() => window.__runtime.view.scene.getFrameId());
      if (f === last) break;
      last = f;
      await sleep(250);
    }
    return page.evaluate(() => {
      const { view } = window.__runtime;
      const c = document.createElement('canvas');
      [c.width, c.height] = [400, 300];
      const ctx = c.getContext('2d', { willReadFrequently: true });
      view.render(); // il canvas si legge nello stesso turno in cui è stato disegnato
      ctx.drawImage(view.canvas, 0, 0, c.width, c.height);
      window.__last = window.__now;
      window.__now = ctx.getImageData(0, 0, c.width, c.height).data;
      return true;
    });
  };
  /** Pixel diversi (in millesimi) tra le ultime due immagini e scarto massimo di un canale. */
  const diff = () =>
    page.evaluate(() => {
      const [a, b] = [window.__last, window.__now];
      let n = 0;
      let max = 0;
      for (let i = 0; i < a.length; i += 4) {
        const d = Math.max(Math.abs(a[i] - b[i]), Math.abs(a[i + 1] - b[i + 1]), Math.abs(a[i + 2] - b[i + 2]));
        if (d > 2) n++;
        max = Math.max(max, d);
      }
      return { permille: +((n * 4000) / a.length).toFixed(2), max };
    });
  const set = (patch) => page.evaluate((p) => window.__runtime.setGraphics(p), patch);
  const simState = () => page.evaluate(() => JSON.stringify([window.__runtime.sim.engine.time, Array.from(window.__runtime.sim.engine.qpos())]));

  // Scena con un uomo che insegue la palla e un pallone perso a terra, poi pausa e vista ravvicinata.
  await set({ adaptiveQuality: false });
  await page.evaluate(() => {
    const rt = window.__runtime;
    rt.start();
    rt.sim.forceUnreachable(1);
    for (let i = 0; i < 60000 && !(rt.sim.engine.groundBalls().length > 0 && rt.sim.status().ballPhase && rt.sim.focusPlayer.interceptPlan?.bodyTarget); i++) rt.sim.tick();
    rt.pause();
    rt.view.followAthlete = false;
    // Dentro l'inquadratura: uomo selezionato, pallone in gioco e pallone a terra.
    const b = rt.sim.root.measuredPose();
    const ball = rt.sim.engine.ballPosition();
    const mid = { x: (b.x + ball.x) / 2, y: (b.y + ball.y) / 2 };
    rt.view.setCameraView({ x: mid.x + 5, y: mid.y - 6, z: 4 }, { x: mid.x, y: mid.y, z: 1.6 });
  });
  const before = await simState();
  await shot();
  await shot();
  result.checks.stableWhenIdle = (await diff()).max <= 2;
  await page.getByTestId('scene').screenshot({ path: new URL('screenshot-grafica-predefinita.png', OUT).pathname });

  // Ogni parametro: valore lontano da quello predefinito, con ciò che serve perché abbia effetto.
  const schema = await page.evaluate(() => window.__graphicsSchema);
  const BIG_SHADOW = { shadowFilter: 'pcss' };
  const needsFirst = {
    shadowSoftness: BIG_SHADOW,
    // Con le luci predefinite il parquet è già al massimo della luminosità; il riflesso stretto è fuori vista.
    reliefFloor: { sunIntensity: 0.5, skyIntensity: 0.3 },
    specularFloor: { specularPower: 4, sunIntensity: 0.5, skyIntensity: 0.3 },
  };
  /** Elementi fuori dall'inquadratura principale: la camera li guarda da vicino. */
  const lookAt = { specularBall: 'ball', ballTexture: 'ball', reliefBall: 'ball', ballDetail: 'ball', ballTextureScale: 'ball', showBall: 'ball', reliefPlayers: 'player', reliefFloor: 'target_floor', showGroundBalls: 'ground', showTargetRings: 'target', showMotionMarkers: 'catch' };
  const mainView = await page.evaluate(() => window.__runtime.view.cameraView());
  const look = (what) =>
    page.evaluate(
      ([w, main]) => {
        const { sim, view } = window.__runtime;
        const ideal = sim.idealPointOf(sim.focusPlayer);
        const p = w === 'ground' ? sim.engine.groundBalls()[0].position : w === 'target' ? { ...ideal, z: sim.targetZ } : w === 'ball' ? sim.engine.ballPosition() : w === 'player' ? { ...sim.root.measuredPose(), z: 1.2 } : w === 'target_floor' ? { ...ideal, z: 0 } : w === 'catch' ? { ...sim.focusPlayer.interceptPlan.bodyTarget, z: 0 } : null;
        const k = w === 'ball' ? 0.4 : 1.5;
        if (p) view.setCameraView({ x: p.x + k, y: p.y - k, z: p.z + k }, p);
        else view.setCameraView(main.position, main.target);
      },
      [what, mainView],
    );
  const values = {
    maxPixelRatio: 0.5, maxMegapixels: 0.5, renderScale: 0.4, shadowMode: 'blob', shadowFilter: 'pcfHigh', shadowMapSize: 256, shadowSoftness: 0.5,
    shadowStrength: 0.2, shadowBias: 0.01, shadowNormalBias: 0.05, sunElevation: 25, sunAzimuth: 120, sunIntensity: 2.5, skyIntensity: 0.1,
    sunColor: '#ff4040', skyColor: '#4040ff', groundColor: '#00ff00', fillLight: 0, specularPower: 4, specularPlayers: 1, specularBall: 1, specularFloor: 1,
    floorColor: '#3060a0', reliefStrength: 3, textureFilter: 'nearest', anisotropyFloor: 16, anisotropyBodies: 16, playerDetail: 0.5, ballDetail: 0.5,
    playerTextureScale: 0.5, ballTextureScale: 0.5, floorTextureScale: 0.25, background: '#203040', fogDensity: 0.1, fogColor: '#ff0000', exposure: 1.8,
    contrast: 2, toneMapping: 'aces', bloomWeight: 1, bloomThreshold: 0.3, bloomKernel: 128, sharpenAmount: 2, chromaticAmount: 100, grainIntensity: 50,
    cameraFov: 70, viewDistance: 20, antialias: 'none',
  };
  // Non cambiano l'immagine ferma: si verifica ciò che governano, più sotto.
  const OTHER = ['adaptiveQuality', 'fpsLimit', 'gpuTimer', 'shadowRefresh', 'showTeamMarkers'];
  for (const [key, field] of Object.entries(schema)) {
    if (OTHER.includes(key)) continue;
    const base = { ...(needsFirst[key] ?? {}) };
    if (key === 'reliefStrength') Object.assign(base, { reliefFloor: true, reliefPlayers: true, reliefBall: true });
    // Attiva le impostazioni da cui questa dipende.
    for (let need = field.needs; need; need = schema[need.key].needs) base[need.key] ??= need.values[0];
    if (key === 'selfShadows') base.sunElevation = 35;
    const value = field.kind === 'toggle' ? !field.default : values[key];
    if (value === undefined) {
      result.problems.push(`${key}: nessun valore di prova`);
      continue;
    }
    await set({ ...(await page.evaluate(() => window.__graphicsDefaults)), adaptiveQuality: false, ...base });
    await look(lookAt[key]);
    await shot();
    const errors = result.errors.length;
    await set({ [key]: value });
    await shot();
    const d = await diff();
    result.effects[key] = { valore: value, ...d };
    if (d.max <= 2) result.problems.push(`${key}: immagine invariata`);
    if (result.errors.length > errors) result.problems.push(`${key}: errori in console`);
  }

  // Tornare ai valori predefiniti riporta esattamente l'immagine iniziale.
  await look();
  const defaults = { ...(await page.evaluate(() => window.__graphicsDefaults)), adaptiveQuality: false };
  await set(defaults);
  await shot();
  await page.evaluate(() => (window.__ref = window.__now));
  for (const name of ['minimal', 'light', 'high', 'ultra']) {
    await page.getByTestId('gfx-preset').selectOption(name);
    await set({ adaptiveQuality: false });
    await shot();
    await page.getByTestId('scene').screenshot({ path: new URL(`screenshot-grafica-${name}.png`, OUT).pathname });
  }
  await set(defaults);
  await shot();
  await page.evaluate(() => (window.__last = window.__ref));
  result.checks.defaultsRestoreImage = (await diff()).max <= 2;
  result.checks.simulationUntouched = (await simState()) === before;

  // Squadra: le impostazioni restano dopo il cambio del numero di uomini, e i marcatori si possono togliere.
  await set({ playerTexture: false, reliefPlayers: true, shadowRefresh: 3 });
  await page.evaluate(() => window.__runtime.setPlayerCount(3));
  await shot();
  result.checks.settingsSurvivePlayerCount = await page.evaluate(() => {
    const men = window.__runtime.view.scene.meshes.filter((m) => /atleta$/.test(m.name));
    return men.length === 3 && men.every((m) => !m.material.diffuseTexture && !!m.material.bumpTexture);
  });
  await set({ showTeamMarkers: false });
  await shot();
  result.effects.showTeamMarkers = { valore: false, ...(await diff()) };
  result.checks.teamMarkersToggle = result.effects.showTeamMarkers.max > 2;
  await set(defaults);
  await page.evaluate(() => window.__runtime.setPlayerCount(1));

  // Antialiasing 4×: contesto WebGL ricreato, stessa inquadratura, un solo canvas e un solo ciclo di frame.
  const aa = () => page.evaluate(() => ({
    msaa: window.__runtime.view.gl._gl.getContextAttributes().antialias,
    canvases: document.querySelectorAll('canvas').length,
    loops: window.__runtime.activeLoops,
    camera: JSON.stringify(window.__runtime.view.cameraView(), (_k, v) => (typeof v === 'number' ? +v.toFixed(4) : v)),
  }));
  await set({ antialias: 'none' });
  const without = await aa();
  await set({ antialias: 'msaa' });
  const withAa = await aa();
  result.checks.antialiasSwitchesContext = !without.msaa && withAa.msaa && withAa.canvases === 1 && withAa.loops === 1 && without.camera === withAa.camera;

  // Limite di fotogrammi: riguarda il disegno, non il ciclo che fa avanzare la fisica.
  result.checks.fpsLimitIsDrawOnly = await page.evaluate(() => {
    const rt = window.__runtime;
    rt.setGraphics({ fpsLimit: 20 });
    let drawn = 0;
    const render = rt.view.renderIfNeeded;
    rt.view.renderIfNeeded = () => (drawn++, false);
    const frame = rt.onFrame.bind(rt);
    for (let i = 1; i <= 60; i++) frame(1e7 + (i * 1000) / 60);
    rt.view.renderIfNeeded = render;
    rt.setGraphics({ fpsLimit: 60 });
    return Math.abs(drawn - 20) <= 1;
  });

  // Ombre ricalcolate ogni N fotogrammi e cronometro della GPU (che può non essere disponibile).
  result.checks.shadowRefresh = await page.evaluate(() => {
    const rt = window.__runtime;
    rt.setGraphics({ shadowRefresh: 3 });
    const rate = rt.view.shadows.getShadowMap().refreshRate;
    rt.setGraphics({ shadowMapSize: 512 }); // la mappa si ricrea: la cadenza deve restare
    const kept = rt.view.shadows.getShadowMap().refreshRate;
    rt.setGraphics({ shadowRefresh: 1, shadowMapSize: 1024 });
    return rate === 3 && kept === 3;
  });
  await set({ gpuTimer: true });
  await page.getByTestId('hud-gpu').waitFor({ timeout: 10000 });
  result.gpuTimer = await page.getByTestId('hud-gpu').innerText();
  await set({ gpuTimer: false });

  // Pannello: controlli da tastiera e mouse, dipendenze, stato, salvataggio e ripristino.
  await page.getByTestId('gfx-reset').click();
  await page.getByTestId('gfx-group-atmosphere').locator('summary').focus();
  await page.keyboard.press('Enter');
  const density = page.getByTestId('gfx-fogDensity');
  result.checks.dependentDisabled = await density.isDisabled();
  await page.getByTestId('gfx-fog').check();
  await density.waitFor();
  await page.waitForFunction(() => !document.querySelector('[data-testid=gfx-fogDensity]').disabled);
  await density.focus();
  await page.keyboard.press('ArrowRight');
  await page.getByTestId('gfx-group-shadows').locator('summary').click();
  await page.getByTestId('gfx-shadowMapSize').selectOption('2048');
  await page.waitForFunction(() => window.__runtime.graphics.shadowMapSize === 2048);
  const chosen = await page.evaluate(() => window.__runtime.graphics);
  result.checks.keyboardRange = Math.abs(chosen.fogDensity - 0.022) < 1e-9;
  result.checks.customShown = (await page.getByTestId('gfx-preset').inputValue()) === '';
  await page.getByTestId('gfx-copy').click();
  await page.getByTestId('gfx-message').filter({ hasText: 'copiate' }).waitFor();
  result.checks.copy = JSON.parse(await page.evaluate(() => navigator.clipboard.readText())).fogDensity === chosen.fogDensity;
  result.checks.unlabelled = await page.evaluate(
    () => [...document.querySelectorAll('[data-testid=graphics-panel] :is(input, select)')].filter((e) => !e.labels?.length).length,
  );
  await page.getByTestId('graphics-panel').evaluate((e) => e.scrollIntoView());
  await page.screenshot({ path: new URL('screenshot-grafica-pannello.png', OUT).pathname });
  await page.reload();
  await ready();
  result.checks.persisted = await page.evaluate((c) => JSON.stringify(window.__runtime.graphics) === JSON.stringify(c), chosen);
  await page.getByTestId('gfx-reset').click();
  await page.waitForFunction(() => document.querySelector('[data-testid=gfx-preset]').value === 'standard');

  // In corsa: preset cambiati uno dopo l'altro, la simulazione prosegue.
  await page.getByTestId('btn-run').click();
  const t0 = await page.evaluate(() => window.__runtime.sim.engine.time);
  for (const name of ['light', 'high', 'minimal', 'standard']) {
    await page.getByTestId('gfx-preset').selectOption(name);
    await sleep(1500);
  }
  result.checks.runsWhileChanging = await page.evaluate((t) => window.__runtime.sim.state === 'running' && window.__runtime.sim.engine.time > t, t0);
  result.checks.resolutionShown = /\d+ × \d+/.test(await page.getByTestId('hud-resolution').innerText());
  result.ok = result.problems.length === 0 && result.errors.length === 0 && result.checks.unlabelled === 0 && Object.values(result.checks).every((v) => v !== false);
} catch (e) {
  result.ok = false;
  result.failure = String(e?.stack ?? e);
} finally {
  await browser?.close();
  server.kill();
  writeFileSync(new URL('smoke-graphics.json', OUT), `${JSON.stringify(result, null, 2)}\n`);
  console.log(JSON.stringify(result, null, 1));
  process.exit(result.ok ? 0 : 1);
}
