// Smoke test della SQUADRA in browser reale (Chromium via Playwright) sulla build di produzione.
// Uso: npm run build && npm run smoke:team   (avvia `vite preview` su 127.0.0.1:4175)
// Verifica controlli (numero di uomini, valori non validi, uomo selezionato), cambi di N in esecuzione e
// in pausa, un solo ciclo di frame, passaggi reali fra uomini diversi nel MuJoCo WASM del browser, reset.
import { spawn } from 'node:child_process';
import { mkdirSync, writeFileSync } from 'node:fs';
import { chromium } from 'playwright';

const OUT = new URL('../validation/', import.meta.url);
mkdirSync(OUT, { recursive: true });
const PORT = 4175;
const URL_APP = `http://127.0.0.1:${PORT}/?modo=allenamento`;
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
  result.browser = `${browser.browserType().name()} ${browser.version()}`;
  const page = await browser.newPage({ viewport: { width: 1400, height: 900 } });
  page.on('console', (m) => {
    if (m.type() === 'error') result.consoleErrors.push(m.text());
  });
  page.on('pageerror', (e) => result.pageErrors.push(String(e)));
  await page.goto(URL_APP);
  const hud = (id) => page.getByTestId(id).innerText();
  const rows = () => page.locator('[data-testid^="team-row-"]').count();
  await page.getByTestId('hud-state').filter({ hasText: 'Pronto' }).waitFor({ timeout: 30000 });
  // Immagini confrontabili: niente riduzione automatica della grafica (qui il rendering è software).
  await page.evaluate(() => (window.__runtime.adaptiveQuality = false));

  // Il primo Tab raggiunge ancora «Avvia» (i nuovi controlli non cambiano l'ordine di tabulazione iniziale).
  await page.keyboard.press('Tab');
  result.checks.firstTabFocusIsStart = (await page.evaluate(() => document.activeElement?.textContent?.trim())) === 'Avvia';

  // Numero di uomini da tastiera (campo numerico + Invio), prima dell'avvio: tutti in formazione.
  const count = page.getByTestId('player-count');
  await count.fill('4');
  await count.press('Enter');
  await page.getByTestId('team-table').waitFor({ timeout: 30000 });
  result.checks.fourRows = (await rows()) === 4;
  result.radius4 = await hud('hud-radius');
  result.checks.radius4 = result.radius4 === '3.18 m';
  result.formationError = await page.evaluate(() =>
    Math.max(...window.__runtime.sim.status().players.map((p) => p.slotDistance)),
  );
  result.checks.placedInFormation = result.formationError < 1e-6;
  await sleep(800);
  await page.getByTestId('scene').screenshot({ path: new URL('screenshot-squadra-pronta.png', OUT).pathname });

  // Valori non validi: campo vuoto rifiutato (messaggio d'errore), fuori limite portato al massimo.
  await count.fill('');
  await count.press('Enter');
  result.invalidMessage = await hud('player-count-msg');
  result.checks.emptyRejected = /non valido/.test(result.invalidMessage) && (await rows()) === 4;
  result.checks.errorIsAlert = (await page.getByTestId('player-count-msg').getAttribute('role')) === 'alert';
  await count.fill('9');
  await count.press('Enter');
  await page.locator('[data-testid="team-row-6"]').waitFor({ timeout: 30000 });
  result.adjustedMessage = await hud('player-count-msg');
  result.checks.clampedToMax = (await rows()) === 6 && /portato a 6/.test(result.adjustedMessage);
  await page.getByTestId('btn-more').isDisabled().then((d) => (result.checks.moreDisabledAtMax = d));
  // Pulsanti −/+: due uomini in meno.
  await page.getByTestId('btn-fewer').click();
  await page.locator('[data-testid="team-row-6"]').waitFor({ state: 'detached', timeout: 30000 });
  await page.getByTestId('btn-fewer').click();
  await page.locator('[data-testid="team-row-5"]').waitFor({ state: 'detached', timeout: 30000 });
  result.checks.stepButtons = (await rows()) === 4;

  // Avvio e tempo reale nel browser (SwiftShader: pochi fps, la fisica avanza con tempo scartato).
  await page.getByTestId('btn-run').click();
  await page.getByTestId('hud-state').filter({ hasText: 'In esecuzione' }).waitFor();
  await sleep(3000);
  result.realTime = await page.evaluate(() => ({
    simTime: window.__runtime.sim.engine.time,
    fps: window.__runtime.sim && document.querySelector('[data-testid="hud-fps"]')?.textContent,
    tick: window.__runtime.sim.telemetry.tickDurationsMs.toArray().slice(-500).sort((a, b) => a - b)[250],
  }));
  result.checks.advancesInRealTime = result.realTime.simTime > 0.3;

  // Uomo selezionato: HUD e riga della tabella.
  await page.getByTestId('selected-player').selectOption('3');
  await page.getByRole('heading', { name: /uomo 3/ }).waitFor({ timeout: 30000 });
  result.checks.selectPlayer = (await page.getByTestId('team-row-3').getAttribute('class'))?.includes('selected') ?? false;

  // Passaggi reali nel MuJoCo WASM del browser: si avanza la stessa simulazione a passo fisso (in pagina)
  // fino ad almeno 3 ricezioni fra uomini diversi; poi screenshot con la palla in volo verso il destinatario.
  result.passes = await page.evaluate(async () => {
    const sim = window.__runtime.sim;
    const t0 = performance.now();
    while (sim.receptions.filter((r) => r.thrower !== r.receiver).length < 3 && sim.engine.time < 60 && sim.state === 'running') {
      for (let k = 0; k < 500; k++) sim.tick();
      await new Promise((r) => setTimeout(r, 0));
    }
    const wall = performance.now() - t0;
    return {
      simTime: sim.engine.time,
      wallMs: wall,
      receptions: sim.receptions.slice(0, 10),
      passes: sim.passes,
      toOthers: sim.passesToOthers,
      receivedByDestination: sim.receivedByDestination,
      exclusivityViolations: sim.exclusivityViolations,
      gripRefusals: sim.gripRefusals,
      flightAssistViolations: sim.flightAssistViolations,
      losses: sim.lossCounts,
      state: sim.state,
    };
  });
  result.checks.passesBetweenDifferentPlayers = result.passes.receptions.filter((r) => r.thrower !== r.receiver).length >= 3;
  result.checks.noExclusivityViolations = result.passes.exclusivityViolations === 0 && result.passes.gripRefusals === 0;
  // Screenshot durante un passaggio: palla in volo, lanciatore ≠ destinatario.
  result.passShot = await page.evaluate(async () => {
    const sim = window.__runtime.sim;
    for (let k = 0; k < 20000; k++) {
      sim.tick();
      const st = sim.status();
      if (st.thrower && st.destination && st.thrower !== st.destination && st.holder === null && st.ballZ > 4.5) {
        return { thrower: st.thrower, destination: st.destination, receiver: st.interceptor, ballZ: st.ballZ };
      }
    }
    return null;
  });
  await page.getByTestId('btn-run').click(); // pausa per uno screenshot stabile
  await page.getByTestId('hud-state').filter({ hasText: 'In pausa' }).waitFor();
  await page.evaluate(() => window.__runtime.view.frameFormation(window.__runtime.sim.status().formationRadius));
  await sleep(1500);
  await page.screenshot({ path: new URL('screenshot-squadra-passaggio.png', OUT).pathname });
  result.hudDuringPass = { lastPass: await hud('hud-last-pass'), receiver: await hud('hud-receiver'), passes: await hud('hud-passes') };
  result.checks.passShot = result.passShot !== null;

  // Cambio di N in pausa: i nuovi uomini restano in pausa con gli altri, poi si riprende.
  await count.fill('5');
  await count.press('Enter');
  await page.locator('[data-testid="team-row-5"]').waitFor({ timeout: 30000 });
  result.pausedStates = await page.evaluate(() => window.__runtime.sim.players.map((p) => p.state));
  result.checks.addedWhilePaused = result.pausedStates.every((s) => s === 'paused');
  await page.getByTestId('btn-run').click();
  await page.getByTestId('hud-state').filter({ hasText: 'In esecuzione' }).waitFor();
  await sleep(1000);

  // Cambio di N in esecuzione (riduzione): selezionato tolto → torna l'uomo 1; un solo ciclo di frame.
  await count.fill('2');
  await count.press('Enter');
  await page.locator('[data-testid="team-row-3"]').waitFor({ state: 'detached', timeout: 30000 });
  await sleep(1500);
  result.afterReduce = await page.evaluate(() => ({
    players: window.__runtime.sim.players.map((p) => `${p.id}:${p.state}`),
    selected: window.__runtime.sim.selectedPlayer,
    loops: window.__runtime.activeLoops,
    meshes: window.__runtime.view.scene.meshes.filter((m) => /^u\d+_atleta$/.test(m.name)).map((m) => m.name.split('_')[0]),
  }));
  result.checks.reducedWhileRunning =
    result.afterReduce.players.join(',') === '1:running,2:running' && result.afterReduce.selected === 1;
  result.checks.sceneRebuilt = result.afterReduce.meshes.every((p) => p === 'u2');
  result.checks.singleFrameLoop = result.afterReduce.loops === 1;

  // Reset: «Pronto», tempo 0, tutti al proprio posto.
  await page.getByTestId('btn-reset').click();
  await page.getByTestId('hud-state').filter({ hasText: 'Pronto' }).waitFor();
  result.afterReset = await page.evaluate(() => ({
    time: window.__runtime.sim.engine.time,
    slot: Math.max(...window.__runtime.sim.status().players.map((p) => p.slotDistance)),
  }));
  result.checks.resetToFormation = result.afterReset.time === 0 && result.afterReset.slot < 1e-6;

  // Ritorno a un solo uomo: la tabella dei ruoli sparisce, il modello torna quello singolo.
  await count.fill('1');
  await count.press('Enter');
  await page.getByTestId('team-table').waitFor({ state: 'detached', timeout: 30000 });
  result.checks.backToSingle = await page.evaluate(() => window.__runtime.sim.engine.athletes.length === 1);

  result.ok =
    result.consoleErrors.length === 0 && result.pageErrors.length === 0 && Object.values(result.checks).every((v) => v === true);
} catch (e) {
  result.ok = false;
  result.failure = String(e?.stack ?? e);
} finally {
  await browser?.close();
  server.kill();
  result.finishedAt = new Date().toISOString();
  writeFileSync(new URL('smoke-team.json', OUT), JSON.stringify(result, null, 2));
  console.log(JSON.stringify(result, null, 2));
  process.exit(result.ok ? 0 : 1);
}
