// Profilazione del frame in browser reale (Chromium via Playwright) sulla build di produzione.
// Uso: npm run profile [-- --seconds 6 --gpu --headed --only <parte del nome> --extra scenari.json]
// (lo script npm compila prima la build non minificata di vite.profile.config.ts in dist-profile/)
//
// Per ogni scenario misura, sullo stesso tratto di simulazione (Reset → Avvia → riscaldamento):
//  - fps e durata media/p95 dell'intervallo tra frame;
//  - tempo per frame speso in fisica+controllo (Simulation.tick), nel rendering (view.render) e
//    nell'aggiornamento dell'HUD (publish);
//  - velocità della simulazione rispetto al tempo reale (1 = tempo reale) e tempo scartato.
// Gli scenari cambiano solo la vista (ombre, normal map, texture, risoluzione…) o escludono un
// componente per misurarne il costo: fisica, controllo, IK e macchina a stati restano identici.
// Infine registra un profilo CPU (CDP) del thread principale e aggrega il tempo «self» per voce.
import { spawn } from 'node:child_process';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { chromium } from 'playwright';

const arg = (name, def) => {
  const i = process.argv.indexOf(`--${name}`);
  return i < 0 ? def : (process.argv[i + 1] ?? true);
};
const SECONDS = Number(arg('seconds', 6));
const WARMUP = Number(arg('warmup', 2));
// --gpu: GPU reale invece di SwiftShader; --headed: finestra visibile (consigliato con --gpu su desktop).
const USE_GPU = process.argv.includes('--gpu');
const HEADED = process.argv.includes('--headed');
const ONLY = arg('only', null);
// Scenari aggiuntivi da file JSON { "nome": "codice eseguito nella pagina con `rt` = AppRuntime" }.
const EXTRA = arg('extra', null);
const pkg = JSON.parse(readFileSync(new URL('../package.json', import.meta.url), 'utf8'));
const RENDERER = pkg.dependencies['@babylonjs/core'] ? 'babylon' : 'three';
const PORT = RENDERER === 'babylon' ? 4184 : 4183;
const URL_APP = `http://127.0.0.1:${PORT}/`;
const OUT = new URL('../validation/', import.meta.url);
mkdirSync(OUT, { recursive: true });
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

/** Varianti della sola vista, per renderer. Ogni voce è codice eseguito nella pagina. */
const VIEW_VARIANTS = {
  babylon: {
    'senza ombre': `rt.view.scene.shadowsEnabled = false;`,
    'senza normal map': `for (const m of rt.view.scene.materials) if (m.bumpTexture) m.bumpTexture = null;`,
    'senza texture (colori piatti)': `for (const m of rt.view.scene.materials) { if (m.diffuseTexture) { m.diffuseTexture = null; m.diffuseColor.set(0.7,0.7,0.7); } m.bumpTexture = null; }`,
    'risoluzione 50%': `rt.view.gl.setHardwareScalingLevel(rt.view.gl.getHardwareScalingLevel() * 2);`,
    'risoluzione 75%': `rt.view.gl.setHardwareScalingLevel(rt.view.gl.getHardwareScalingLevel() / 0.75);`,
    'ombre off + normal map off': `rt.view.scene.shadowsEnabled = false; for (const m of rt.view.scene.materials) if (m.bumpTexture) m.bumpTexture = null;`,
    'ombre off + normal map off + 75%': `rt.view.scene.shadowsEnabled = false; for (const m of rt.view.scene.materials) if (m.bumpTexture) m.bumpTexture = null; rt.view.gl.setHardwareScalingLevel(rt.view.gl.getHardwareScalingLevel() / 0.75);`,
    'senza anelli/assi di riferimento': `for (const m of rt.view.scene.meshes) if (/anello|asse|linea/.test(m.name)) m.setEnabled(false);`,
    'HUD per frame + ombre off + normal map off': `window.__hudPerFrame = true; rt.view.scene.shadowsEnabled = false; for (const m of rt.view.scene.materials) if (m.bumpTexture) m.bumpTexture = null;`,
    'scheletro visibile': `rt.setSkeleton(true);`,
  },
  three: {
    'senza ombre': `rt.view.renderer.shadowMap.enabled = false; rt.view.scene.traverse((o) => { if (o.material) o.material.needsUpdate = true; });`,
    'risoluzione 50%': `rt.view.renderer.setPixelRatio(rt.view.renderer.getPixelRatio() * 0.5);`,
    'risoluzione 75%': `rt.view.renderer.setPixelRatio(rt.view.renderer.getPixelRatio() * 0.75);`,
    'HUD per frame + ombre off': `window.__hudPerFrame = true; rt.view.renderer.shadowMap.enabled = false; rt.view.scene.traverse((o) => { if (o.material) o.material.needsUpdate = true; });`,
    'scheletro visibile': `rt.setSkeleton(true);`,
  },
};

/** Scenari di scomposizione: escludono un componente per misurarne il costo. */
const BREAKDOWN = {
  'solo fisica (render disattivato)': `rt.view.render = () => {};`,
  'solo render (simulazione in pausa)': `window.__profPaused = true;`,
  // Correzione dell'HUD (nessun effetto su fisica e controllo): un solo aggiornamento per frame.
  'HUD una volta per frame': `window.__hudPerFrame = true;`,
  'HUD una volta per frame + solo fisica': `window.__hudPerFrame = true; rt.view.render = () => {};`,
};

// vite lanciato direttamente (non via npx), così kill() termina davvero il server.
const server = spawn(new URL('../node_modules/.bin/vite', import.meta.url).pathname, ['preview', '--outDir', 'dist-profile', '--port', String(PORT), '--strictPort'], {
  cwd: new URL('..', import.meta.url),
  stdio: 'ignore', // un pipe non letto si riempie e blocca il server dopo alcuni minuti
});
const result = {
  renderer: RENDERER,
  startedAt: new Date().toISOString(),
  measureSeconds: SECONDS,
  warmupSeconds: WARMUP,
  scenarios: [],
};
let browser;
try {
  for (let i = 0; i < 80; i++) {
    try {
      if ((await fetch(URL_APP)).ok) break;
    } catch {}
    await sleep(250);
  }
  const args = USE_GPU ? ['--enable-gpu', '--ignore-gpu-blocklist'] : ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'];
  browser = await chromium.launch({ args, headless: !HEADED });
  result.browser = `${browser.browserType().name()} ${browser.version()}`;
  result.cpu = (await import('node:os')).cpus()[0]?.model;

  /** Apre una pagina nuova (stato pulito), applica la variante e misura. */
  const runScenario = async (name, code, { profile = false } = {}) => {
    const page = await browser.newPage({ viewport: { width: 1400, height: 900 } });
    const errors = [];
    page.on('pageerror', (e) => errors.push(String(e)));
    // Conta le draw call WebGL (inclusa la passata delle ombre) prima che l'app crei il contesto.
    await page.addInitScript(() => {
      window.__drawCalls = 0;
      for (const C of [WebGLRenderingContext, WebGL2RenderingContext]) {
        for (const fn of ['drawElements', 'drawArrays', 'drawElementsInstanced', 'drawArraysInstanced']) {
          const orig = C.prototype[fn];
          if (!orig) continue;
          C.prototype[fn] = function (...a) {
            window.__drawCalls++;
            return orig.apply(this, a);
          };
        }
      }
    });
    await page.goto(URL_APP);
    await page.getByTestId('hud-state').filter({ hasText: 'Pronto' }).waitFor({ timeout: 60000 });
    if (!result.gpu) {
      result.gpu = await page.evaluate(() => {
        const gl = document.createElement('canvas').getContext('webgl2');
        const ext = gl?.getExtension('WEBGL_debug_renderer_info');
        return gl ? gl.getParameter(ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER) : null;
      });
    }
    // Strumentazione: avvolge tick, render, publish e onFrame dell'istanza AppRuntime.
    await page.evaluate(() => {
      const rt = window.__runtime;
      const now = () => performance.now();
      const P = (window.__prof = { frames: [], phys: 0, ticks: 0, render: 0, publish: 0, publishCalls: 0, recording: false });
      const sim = rt.sim;
      const tick = sim.tick.bind(sim);
      sim.tick = () => {
        // L'HUD può essere aggiornato anche dentro il tick (sottoscrizione all'attore XState):
        // quel tempo va all'HUD, non alla fisica.
        const t0 = now();
        const pub0 = P.publish;
        const r = tick();
        P.phys += now() - t0 - (P.publish - pub0);
        P.ticks++;
        return r;
      };
      const pub = rt.publish.bind(rt);
      rt.publish = (f) => {
        // Variante «HUD una volta per frame»: le chiamate segnano solo lo stato come da aggiornare.
        if (window.__hudPerFrame && !P.flushing) {
          P.hudDirty = true;
          return;
        }
        const t0 = now();
        pub(f);
        P.publish += now() - t0;
        P.publishCalls++;
      };
      const onFrame = rt.onFrame.bind(rt);
      rt.onFrame = (t) => {
        P.phys = P.render = P.publish = 0;
        P.ticks = P.publishCalls = 0;
        const view = rt.view;
        const render = view.render;
        view.render = function () {
          const t0 = now();
          render.call(view);
          P.render += now() - t0;
        };
        const t0 = now();
        const dc0 = window.__drawCalls;
        onFrame(t);
        if (window.__hudPerFrame && P.hudDirty) {
          P.flushing = true;
          rt.publish(true);
          P.flushing = P.hudDirty = false;
        }
        const total = now() - t0;
        P.dc = window.__drawCalls - dc0;
        view.render = render;
        if (P.recording) P.frames.push({ t, total, phys: P.phys, ticks: P.ticks, render: P.render, publish: P.publish, publishCalls: P.publishCalls, drawCalls: P.dc });
      };
    });
    if (code) await page.evaluate((c) => new Function('rt', c)(window.__runtime), code);
    result.sceneInfo ??= await page.evaluate((r) => {
      const v = window.__runtime.view;
      if (r === 'babylon') {
        const s = v.scene;
        return {
          meshes: s.meshes.length,
          vertices: s.getTotalVertices(),
          materials: s.materials.length,
          textures: s.textures.length,
          textureMB: +(s.textures.reduce((a, t) => a + (t.getSize().width * t.getSize().height * 4 * 4) / 3, 0) / 1e6).toFixed(1),
          canvas: `${v.gl.getRenderWidth()}×${v.gl.getRenderHeight()}`,
        };
      }
      const info = v.renderer.info;
      return { drawCalls: info.render.calls, triangles: info.render.triangles, geometries: info.memory.geometries, canvas: `${v.renderer.domElement.width}×${v.renderer.domElement.height}` };
    }, RENDERER);
    const paused = await page.evaluate(() => window.__profPaused === true);
    await page.evaluate(() => window.__runtime.reset());
    if (!paused) await page.evaluate(() => window.__runtime.start());
    await sleep(WARMUP * 1000);
    let cdp;
    if (profile) {
      cdp = await page.context().newCDPSession(page);
      await cdp.send('Profiler.enable');
      await cdp.send('Profiler.setSamplingInterval', { interval: 200 });
      await cdp.send('Profiler.start');
    }
    const s0 = await page.evaluate(() => {
      window.__prof.recording = true;
      return { simT: window.__runtime.sim.engine.time, wall: performance.now(), dropped: window.__runtime.acc.droppedTime };
    });
    await sleep(SECONDS * 1000);
    const raw = await page.evaluate(() => {
      window.__prof.recording = false;
      const rt = window.__runtime;
      return { frames: window.__prof.frames, simT: rt.sim.engine.time, wall: performance.now(), dropped: rt.acc.droppedTime, state: rt.sim.state, cycles: rt.sim.telemetry.cycles.size };
    });
    let cpuProfile = null;
    if (cdp) {
      const { profile: prof } = await cdp.send('Profiler.stop');
      cpuProfile = aggregateProfile(prof);
    }
    await page.close();
    const f = raw.frames;
    const intervals = f.slice(1).map((x, i) => x.t - f[i].t);
    const mean = (a) => (a.length ? a.reduce((s, x) => s + x, 0) / a.length : NaN);
    const pct = (a, p) => {
      if (!a.length) return NaN;
      const s = [...a].sort((x, y) => x - y);
      return s[Math.min(s.length - 1, Math.floor(s.length * p))];
    };
    const wall = (raw.wall - s0.wall) / 1000;
    const r2 = (x) => Math.round(x * 100) / 100;
    const out = {
      name,
      fps: r2(f.length / wall),
      frameIntervalMs: { mean: r2(mean(intervals)), p95: r2(pct(intervals, 0.95)) },
      perFrameMs: {
        fisica: r2(mean(f.map((x) => x.phys))),
        render: r2(mean(f.map((x) => x.render))),
        hud: r2(mean(f.map((x) => x.publish))),
        altro: r2(mean(f.map((x) => x.total - x.phys - x.render - x.publish))),
        totaleJS: r2(mean(f.map((x) => x.total))),
      },
      ticksPerFrame: r2(mean(f.map((x) => x.ticks))),
      hudUpdatesPerFrame: r2(mean(f.map((x) => x.publishCalls))),
      drawCallsPerFrame: r2(mean(f.map((x) => x.drawCalls))),
      tickMs: r2(f.reduce((s, x) => s + x.phys, 0) / Math.max(1, f.reduce((s, x) => s + x.ticks, 0))),
      simSpeed: r2((raw.simT - s0.simT) / wall),
      droppedSimSeconds: r2(raw.dropped - s0.dropped),
      state: raw.state,
      pageErrors: errors,
    };
    if (cpuProfile) out.cpuProfile = cpuProfile;
    console.log(JSON.stringify({ name: out.name, fps: out.fps, perFrameMs: out.perFrameMs, simSpeed: out.simSpeed, tickMs: out.tickMs, drawCalls: out.drawCallsPerFrame }));
    result.scenarios.push(out);
    return out;
  };

  const extra = EXTRA ? JSON.parse(readFileSync(EXTRA, 'utf8')) : null;
  const variants = extra ?? { 'riferimento (impostazioni attuali)': '', ...BREAKDOWN, ...VIEW_VARIANTS[RENDERER] };
  for (const [name, code] of Object.entries(variants)) {
    if (ONLY && !name.includes(ONLY)) continue;
    await runScenario(name, code);
  }
  if (!ONLY && !extra) {
    await runScenario('profilo CPU: riferimento', '', { profile: true });
    await runScenario('profilo CPU: solo fisica', BREAKDOWN['solo fisica (render disattivato)'], { profile: true });
  }
  result.finishedAt = new Date().toISOString();
  const outName = `profile-${USE_GPU ? 'gpu' : 'swiftshader'}${extra ? '-extra' : ''}.json`;
  writeFileSync(new URL(outName, OUT), JSON.stringify(result, null, 2) + '\n');
  console.log(`Risultati in validation/${outName}`);
} finally {
  await browser?.close();
  server.kill();
  process.exitCode ??= 0;
  setTimeout(() => process.exit(), 500).unref();
}

/** Aggrega il profilo CPU per categoria e per funzione (tempo «self», in ms). */
function aggregateProfile(prof) {
  const byId = new Map(prof.nodes.map((n) => [n.id, n]));
  const dt = new Map();
  for (let i = 0; i < prof.samples.length; i++) {
    const id = prof.samples[i];
    dt.set(id, (dt.get(id) ?? 0) + (prof.timeDeltas[i] ?? 0) / 1000);
  }
  const cat = (cf) => {
    const u = cf.url || '';
    const fn = cf.functionName || '';
    if (fn === '(idle)') return 'inattivo (attesa frame/GPU)';
    if (fn === '(program)' || fn === '(garbage collector)') return fn === '(garbage collector)' ? 'garbage collector' : 'browser (program)';
    if (u.startsWith('wasm://') || /\.wasm/.test(u)) return 'MuJoCo WASM (solver)';
    if (u.includes('lib-mujoco')) return 'MuJoCo binding JS';
    if (u.includes('lib-renderer')) return 'renderer (libreria)';
    if (u.includes('lib-xstate')) return 'XState';
    if (u.includes('lib-vue')) return 'Vue (HUD)';
    if (/index-.*\.js/.test(u)) return 'codice app (fisica/controllo/IK/vista/HUD)';
    return `JS ${u.split('/').pop() || '(nativo)'}`;
  };
  const byCat = {};
  const byFn = {};
  for (const [id, ms] of dt) {
    const n = byId.get(id);
    const c = cat(n.callFrame);
    byCat[c] = (byCat[c] ?? 0) + ms;
    const k = `${n.callFrame.functionName || '(anonima)'} @ ${(n.callFrame.url || '').split('/').pop().replace(/-[\w-]{8}\.js$/, '.js')}`;
    byFn[k] = (byFn[k] ?? 0) + ms;
  }
  const top = (o, n) =>
    Object.entries(o)
      .sort((a, b) => b[1] - a[1])
      .slice(0, n)
      .map(([k, v]) => [k, Math.round(v)]);
  return { byCategoryMs: top(byCat, 20), topFunctionsSelfMs: top(byFn, 30) };
}
