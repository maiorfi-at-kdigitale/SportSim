// Smoke test in browser reale (Chromium via Playwright) sulla build di produzione.
// Uso: npm run build && npm run smoke   (avvia `vite preview` su 127.0.0.1:4174)
import { spawn } from 'node:child_process';
import { mkdirSync, writeFileSync } from 'node:fs';
import { chromium } from 'playwright';

const OUT = new URL('../validation/', import.meta.url);
mkdirSync(OUT, { recursive: true });
const URL_APP = 'http://127.0.0.1:4174/?modo=allenamento';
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
  // Verifiche del palleggio (salto, recupero): il fondamentale è fissato, come nei test unitari.
  await page.evaluate(() => window.__runtime.setTechniqueMode('palleggio'));
  // Immagini confrontabili: niente riduzione automatica della grafica (qui il rendering è software).
  await page.evaluate(() => (window.__runtime.adaptiveQuality = false));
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
        // Vista laterale relativa all'atleta (che si sposta per inseguire il pallone).
        const b = window.__runtime.sim.root.measuredPose();
        v.setCameraView({ x: b.x + 0.3, y: b.y - 3.0, z: 1.75 }, { x: b.x, y: b.y, z: 1.55 });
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

  // Palleggio in salto (KDP-72/KDP-73): preparazione (caricamento), contatto-spinta in volo, fine spinta e
  // accompagnamento con le braccia estese sopra la testa, atterraggio a braccia alte. La condizione è valutata dentro il passo della simulazione (pausa nello stesso tick): a pochi
  // fps in SwiftShader un controllo per frame perderebbe fasi di pochi centesimi di secondo.
  const jumpShot = async (key, file, condition) => {
    await page.evaluate(
      ([k, cond]) => {
        const rt = window.__runtime;
        const sim = rt.sim;
        const tick = sim.tick.bind(sim);
        const test = new Function('sim', 'e', 'pl', 'rz', 'el', `return (${cond});`);
        const e = sim.engine;
        const adr = e.model.jnt_qposadr[e.jointId('root_z')];
        const elbows = () => ['gomito_sx', 'gomito_dx'].map((n) => e.qpos()[e.model.jnt_qposadr[e.jointId(n)]]);
        window.__jumpHit = null;
        sim.tick = () => {
          const r = tick();
          const pl = sim.players[0];
          const el = elbows();
          if (!window.__jumpHit && test(sim, e, pl, e.qpos()[adr], (el[0] + el[1]) / 2)) {
            const lb = e.qpos()[e.model.jnt_qposadr[e.jointId('lombare_flex')]];
            const palms = ['palmo_sx', 'palmo_dx'].map((n) => e.sitePosition(e.siteId(n)).z);
            window.__jumpHit = {
              key: k,
              time: +e.time.toFixed(3),
              phase: pl.phase,
              jumpStage: pl.controller.jumpStage,
              feet: pl.feet,
              rootZ: +e.qpos()[adr].toFixed(4),
              lumbar: +lb.toFixed(4),
              palmZ: palms.map((z) => +z.toFixed(3)),
              elbow: el.map((a) => +a.toFixed(3)),
              headTopZ: +e.headTop(0).z.toFixed(3),
              ballZ: +e.ballPosition().z.toFixed(3),
            };
            sim.tick = tick;
            rt.pause();
          }
          return r;
        };
      },
      [key, condition],
    );
    const t = Date.now();
    while (Date.now() - t < 60000) {
      const hit = await page.evaluate(() => window.__jumpHit);
      if (hit) {
        await page.getByTestId('hud-state').filter({ hasText: 'In pausa' }).waitFor();
        hit.hudPhase = await hud('hud-phase');
        await page.evaluate(() => {
          const v = window.__runtime.view;
          v.userData = v.cameraView();
          const b = window.__runtime.sim.root.measuredPose();
          // Vista laterale a distanza sufficiente per mani sopra la testa e piedi interi.
          v.setCameraView({ x: b.x + 0.3, y: b.y - 5.2, z: 1.25 }, { x: b.x, y: b.y, z: 1.15 });
        });
        await sleep(600);
        await page.getByTestId('scene').screenshot({ path: new URL(file, OUT).pathname });
        await page.evaluate(() => {
          const v = window.__runtime.view;
          v.setCameraView(v.userData.position, v.userData.target);
        });
        await page.getByTestId('btn-run').click();
        await page.getByTestId('hud-state').filter({ hasText: 'In esecuzione' }).waitFor();
        return hit;
      }
      await sleep(50);
    }
    await page.evaluate(() => {
      const sim = window.__runtime.sim;
      delete sim.tick;
    });
    return null;
  };
  // Fotogrammi del salto: niente palleggi a piedi a terra, che a pochi fps esaurirebbero l'attesa.
  const setGroundedShare = (share) => page.evaluate((x) => (window.__runtime.sim.config.technique.groundedSetShare = x), share);
  const groundedShare = await page.evaluate(() => window.__runtime.sim.config.technique.groundedSetShare);
  await setGroundedShare(0);
  result.jump = {};
  result.jump.preparazione = await jumpShot('preparazione', 'screenshot-salto-preparazione.png', "pl.phase === 'load' && pl.controller.jumpStage === 'descent' && rz < -0.11");
  result.jump.contattoSpinta = await jumpShot('contattoSpinta', 'screenshot-salto-contatto-spinta.png', "pl.phase === 'push' && pl.controller.jumpStage === 'air'");
  result.jump.fineSpintaAccompagnamento = await jumpShot(
    'fineSpintaAccompagnamento',
    'screenshot-salto-fine-spinta-accompagnamento.png',
    "pl.phase === 'land' && pl.controller.jumpStage === 'air' && pl.feet === 'none' && el < 1.0",
  );
  result.jump.atterraggio = await jumpShot('atterraggio', 'screenshot-salto-atterraggio.png', "pl.phase === 'land' && pl.controller.jumpStage === 'land' && rz < -0.05");
  await setGroundedShare(groundedShare);
  const j = result.jump;
  result.checks.jumpPreparationShot = !!j.preparazione && j.preparazione.rootZ < -0.1;
  result.checks.jumpContactInAirShot = !!j.contattoSpinta && j.contattoSpinta.feet === 'none' && j.contattoSpinta.rootZ > 0.05;
  result.checks.jumpLandingHandsHighShot =
    !!j.atterraggio && j.atterraggio.feet !== 'none' && Math.min(...j.atterraggio.palmZ) > j.atterraggio.headTopZ;
  // Estensione (KDP-73): gomiti meno flessi dopo la spinta che in preparazione, mani sopra la testa, in volo.
  const meanElbow = (h) => (h.elbow[0] + h.elbow[1]) / 2;
  result.checks.jumpArmsExtendedAfterPushShot =
    !!j.fineSpintaAccompagnamento &&
    !!j.preparazione &&
    j.fineSpintaAccompagnamento.feet === 'none' &&
    Math.min(...j.fineSpintaAccompagnamento.palmZ) > j.fineSpintaAccompagnamento.headTopZ + 0.15 &&
    meanElbow(j.fineSpintaAccompagnamento) < meanElbow(j.preparazione) - 0.3;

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

  // Locomozione automatica: l'atleta si è spostato per inseguire il pallone (HUD e solver concordi).
  result.locomotion = await page.evaluate(() => {
    const sim = window.__runtime.sim;
    const c = sim.telemetry.cycles.toArray();
    return {
      hudPos: document.querySelector('[data-testid=hud-body-pos]').textContent.trim(),
      hudMode: document.querySelector('[data-testid=hud-loco-mode]').textContent.trim(),
      maxBodyTravel: Math.max(0, ...c.map((x) => x.bodyTravel)),
      maxCatchOffset: Math.max(0, ...c.map((x) => x.horizontalError)),
      losses: sim.status().losses,
    };
  });
  result.checks.autoLocomotionMovesBody = result.locomotion.maxBodyTravel > 0.05 && /automatica/.test(result.locomotion.hudMode);

  // Scenario verificabile dal pannello: palla resa irraggiungibile -> persa, a terra, nuova palla, ripresa.
  {
    const gen0 = await page.evaluate(() => window.__runtime.sim.ballGeneration);
    // Per lo screenshot: pausa 0,4 s simulati dopo la comparsa della nuova palla (la palla persa
    // rimbalza ancora vicino all'atleta). In SwiftShader l'attesa reale sarebbe di alcuni secondi.
    await page.evaluate((g) => {
      const rt = window.__runtime;
      const sim = rt.sim;
      const tick = sim.tick.bind(sim);
      let spawnTick = -1;
      sim.tick = () => {
        const r = tick();
        if (spawnTick < 0 && sim.ballGeneration > g) spawnTick = sim.engine.tick;
        if (spawnTick >= 0 && sim.engine.tick - spawnTick >= 400 && !window.__groundShot) {
          window.__groundShot = true;
          rt.pause();
        }
        return r;
      };
    }, gen0);
    await page.getByTestId('btn-force-unreachable').click();
    await page.getByTestId('hud-ball-life').filter({ hasText: 'Persa' }).waitFor({ timeout: 90000 });
    result.recoveryHudLost = await hud('hud-ball-life');
    await page.screenshot({ path: new URL('screenshot-recupero.png', OUT).pathname });
    await page.waitForFunction(() => window.__groundShot === true && window.__runtime.sim.state === 'paused', null, { timeout: 60000 });
    result.recoveryHudNewBall = await hud('hud-ball-life');
    await page.screenshot({ path: new URL('screenshot-palloni-a-terra.png', OUT).pathname });
    result.groundBallsAtShot = await page.evaluate(() => {
      const sim = window.__runtime.sim;
      return { balls: sim.engine.groundBalls().map((b) => b.position), activeBall: sim.engine.ballPosition(), athlete: sim.root.measuredPose() };
    });
    await page.evaluate(() => window.__runtime.start());
    // La nuova palla viene ricevuta: un ciclo chiuso della nuova generazione.
    await page.waitForFunction(
      (g) => window.__runtime.sim.telemetry.cycles.toArray().some((c) => c.generation > g && !c.lost),
      gen0,
      { timeout: 90000 },
    );
    result.recoveryHudLosses = await hud('hud-losses');
    result.recoveryHudGroundBalls = await hud('hud-ground-balls');
    result.recovery = await page.evaluate(() => {
      const rt = window.__runtime;
      const sim = rt.sim;
      const ground = sim.engine.groundBalls();
      // Mesh visibili dei palloni a terra nella scena Babylon (solo i corpi del deposito attivi).
      const visible = rt.view.scene.meshes.filter((m) => m.name.startsWith('g_pallone_a_terra_') && m.isEnabled()).map((m) => m.name);
      return {
        state: sim.state,
        events: sim.telemetry.ballEvents.toArray().map((b) => b.event),
        violations: sim.lostBallForceViolations,
        groundBalls: ground.map((b) => ({ name: b.name, generation: b.generation, position: b.position })),
        visibleGroundBallMeshes: visible,
      };
    });
    result.checks.recoveryViaUi =
      result.recovery.state === 'running' &&
      result.recovery.violations === 0 &&
      ['lost', 'grounded', 'retired', 'respawned'].every((ev) => result.recovery.events.includes(ev));
    // La palla persa resta nel mondo (deposito), visibile nella scena e contata nel pannello.
    result.checks.lostBallStaysInWorld =
      result.recovery.groundBalls.length >= 1 &&
      result.recovery.visibleGroundBallMeshes.length === result.recovery.groundBalls.length &&
      Number(result.recoveryHudGroundBalls) === result.recovery.groundBalls.length;
  }

  // Modalità manuale dai controlli: direzione continua 37° nel mondo, velocità 1 m/s, yaw fisso 90°.
  {
    await page.getByTestId('loco-manual').check();
    await page.getByTestId('loco-manual-controls').waitFor();
    const p0 = await page.evaluate(() => window.__runtime.sim.root.measuredPose());
    await page.getByTestId('loco-direction').fill('37');
    await page.getByTestId('loco-frame-world').check();
    await page.getByTestId('loco-heading-yaw').check();
    await page.getByTestId('loco-yaw').fill('90');
    await page.getByTestId('loco-speed').fill('1');
    // Avanza di ~2 s simulati (indipendente dai fps del browser): un gesto in corso ritarda la rotazione.
    const tStart = await page.evaluate(() => window.__runtime.sim.engine.time);
    await page.waitForFunction((t) => window.__runtime.sim.engine.time > t + 2, tStart, { timeout: 90000 });
    result.manual = await page.evaluate((p) => {
      const sim = window.__runtime.sim;
      const q = sim.root.measuredPose();
      return {
        dx: q.x - p.x,
        dy: q.y - p.y,
        dirDeg: (Math.atan2(q.y - p.y, q.x - p.x) * 180) / Math.PI,
        yawDeg: (q.yaw * 180) / Math.PI,
        hudYaw: document.querySelector('[data-testid=hud-body-yaw]').textContent.trim(),
        hudDirection: document.querySelector('[data-testid=loco-direction-value]').textContent.trim(),
      };
    }, p0);
    await page.screenshot({ path: new URL('screenshot-manuale.png', OUT).pathname });
    await page.getByTestId('loco-stop').click();
    result.checks.manualDirectionAndYaw =
      Math.hypot(result.manual.dx, result.manual.dy) > 0.3 &&
      Math.abs(result.manual.dirDeg - 37) < 15 &&
      Math.abs(result.manual.yawDeg - 90) < 10 &&
      result.manual.hudDirection === '37°';
    await page.getByTestId('loco-auto').check();
    // L'HUD si aggiorna al frame successivo (pochi fps con SwiftShader): attesa esplicita.
    await page.getByTestId('hud-loco-mode').filter({ hasText: 'automatica' }).waitFor({ timeout: 30000 });
    result.checks.backToAuto = true;
  }

  // Pausa/ripresa: il tempo simulato non avanza in pausa.
  await page.getByTestId('btn-run').click();
  await page.getByTestId('hud-state').filter({ hasText: 'In pausa' }).waitFor();
  const tPause = await page.evaluate(() => window.__runtime.sim.engine.time);
  await sleep(700);
  const tPause2 = await page.evaluate(() => window.__runtime.sim.engine.time);
  result.checks.pauseFreezesTime = tPause === tPause2;

  // A scena ferma non si disegna (GPU a riposo); camera, scheletro e ridimensionamento ridisegnano.
  const frames = () => page.evaluate(() => window.__runtime.view.scene.getFrameId());
  /** Attende che non arrivino più fotogrammi (la camera che segue l'atleta si assesta). */
  const settle = async () => {
    for (let i = 0; i < 60; i++) {
      const f = await frames();
      await sleep(1200);
      if ((await frames()) === f) return true;
    }
    return false;
  };
  result.checks.idleStopsDrawing = await settle();
  const viewKey = () => page.evaluate(() => JSON.stringify(window.__runtime.view.cameraView()));
  const box = await page.getByTestId('scene').boundingBox();
  const redraws = async (act) => {
    const [f, v] = [await frames(), await viewKey()];
    await act();
    await page.waitForFunction((n) => window.__runtime.view.scene.getFrameId() > n, f, { timeout: 20000 });
    const settled = await settle();
    return { settled, moved: (await viewKey()) !== v };
  };
  const ok = async (act) => {
    const r = await redraws(act).catch(() => null);
    return !!r?.settled && r.moved;
  };
  await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
  result.checks.idleDragRedraws = await ok(async () => {
    await page.mouse.down();
    await page.mouse.move(box.x + box.width / 2 + 60, box.y + box.height / 2, { steps: 4 });
    await page.mouse.up();
  });
  result.checks.idleWheelRedraws = await ok(() => page.mouse.wheel(0, 200));
  result.checks.idleSkeletonRedraws = !!(await redraws(() => page.getByTestId('chk-skeleton').check()).catch(() => null))?.settled;
  await page.getByTestId('chk-skeleton').uncheck();
  const size = page.viewportSize();
  result.checks.idleResizeRedraws = !!(await redraws(() => page.setViewportSize({ width: size.width - 80, height: size.height })).catch(() => null))?.settled;
  await page.setViewportSize(size);
  await settle();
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
