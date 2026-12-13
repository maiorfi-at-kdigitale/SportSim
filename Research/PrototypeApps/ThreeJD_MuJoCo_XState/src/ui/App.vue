<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, shallowRef } from 'vue';
import loadMujoco from '@mujoco/mujoco';
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url';
import modelXml from '../model/athlete.xml?raw';
import { AppRuntime, type RuntimeStatus } from '../app/runtime';
import { it as t } from '../i18n/it';

const host = ref<HTMLElement | null>(null);
const status = shallowRef<RuntimeStatus | null>(null);
const runtime = shallowRef<AppRuntime | null>(null);

onMounted(async () => {
  const rt = new AppRuntime((s) => (status.value = s));
  runtime.value = rt;
  // Esposto per gli smoke test automatici (sola lettura dello stato, nessun controllo nascosto).
  (window as unknown as { __runtime?: AppRuntime }).__runtime = rt;
  await rt.init(host.value!, () => loadMujoco({ locateFile: () => wasmUrl }), modelXml);
});
onBeforeUnmount(() => runtime.value?.dispose());

const s = computed(() => status.value);
const m = (v: number | undefined, digits = 2) => (v === undefined || !Number.isFinite(v) ? t.none : `${v.toFixed(digits)} m`);
const ms = (v: number | undefined) => (v === undefined || !Number.isFinite(v) ? t.none : `${Math.round(v)} ms`);
const running = computed(() => s.value?.state === 'running');
const canStart = computed(() => s.value?.state === 'ready' || s.value?.state === 'paused');
const canReset = computed(() => !!s.value && s.value.state !== 'loading' && !(s.value.state === 'error' && !runtime.value?.sim));
const apex = computed(() => s.value?.lastCycle);

function toggleRun() {
  if (running.value) runtime.value?.pause();
  else runtime.value?.start();
}
function onSpeed(e: Event) {
  runtime.value?.setSpeed(Number((e.target as HTMLInputElement).value));
}
function onSkeleton(e: Event) {
  runtime.value?.setSkeleton((e.target as HTMLInputElement).checked);
}
function exportJson() {
  const blob = new Blob([runtime.value?.exportTelemetry() ?? '{}'], { type: 'application/json' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = `telemetria-palleggio-${new Date().toISOString().replace(/[:.]/g, '-')}.json`;
  a.click();
  URL.revokeObjectURL(a.href);
}
</script>

<template>
  <div class="layout">
    <header class="top">
      <h1>{{ t.title }}</h1>
      <p class="subtitle">{{ t.subtitle }}</p>
    </header>

    <main class="stage">
      <div ref="host" class="canvas-host" data-testid="scene"></div>
      <div v-if="s?.loadingMessage" class="overlay" role="status" aria-live="polite">
        <span class="spinner" aria-hidden="true"></span>{{ s.loadingMessage }}
      </div>
      <div v-else-if="s?.error" class="overlay error" role="alert">
        <strong>{{ t.errorTitle }}:</strong> {{ s.error }}
      </div>
    </main>

    <aside class="panel" :aria-label="t.controls">
      <section aria-labelledby="ctl-title">
        <h2 id="ctl-title">{{ t.controls }}</h2>
        <div class="buttons">
          <button type="button" data-testid="btn-run" :disabled="!running && !canStart" @click="toggleRun">
            {{ running ? t.pause : s?.state === 'paused' ? t.resume : t.start }}
          </button>
          <button type="button" data-testid="btn-reset" :disabled="!canReset" @click="runtime?.reset()">{{ t.reset }}</button>
        </div>
        <fieldset>
          <legend>{{ t.speed }}</legend>
          <label><input type="radio" name="speed" value="0.25" :checked="s?.speed === 0.25" @change="onSpeed" /> 0,25×</label>
          <label><input type="radio" name="speed" value="1" :checked="s?.speed === 1" @change="onSpeed" /> 1×</label>
          <small>{{ t.speedHint }}</small>
        </fieldset>
        <label class="check">
          <input type="checkbox" data-testid="chk-skeleton" :checked="s?.skeleton" @change="onSkeleton" /> {{ t.skeleton }}
        </label>
        <button type="button" class="secondary" :disabled="!runtime?.sim" @click="exportJson">{{ t.export }}</button>
      </section>

      <section aria-labelledby="hud-title" class="hud">
        <h2 id="hud-title">{{ t.hud }}</h2>
        <dl aria-live="off">
          <dt>{{ t.state }}</dt>
          <dd data-testid="hud-state">{{ t.states[s?.state ?? 'loading'] }}</dd>
          <dt>{{ t.phase }}</dt>
          <dd data-testid="hud-phase">{{ s?.phase ? t.phases[s.phase] : t.none }}</dd>
          <dt>{{ t.simTime }}</dt>
          <dd>{{ s?.time !== undefined ? `${s.time.toFixed(2)} s` : t.none }}</dd>
          <dt>{{ t.target }}</dt>
          <dd class="target">{{ m(s?.targetZ) }}</dd>
          <dt>{{ t.ballZ }}</dt>
          <dd data-testid="hud-ball">{{ m(s?.ballZ) }}</dd>
          <dt>{{ t.headRef }}</dt>
          <dd class="head">{{ m(s?.headReferenceZ) }} <small>({{ t.headNow }} {{ m(s?.headZ) }})</small></dd>
          <dt>{{ t.lastApex }}</dt>
          <dd data-testid="hud-apex">
            {{ apex ? `${apex.apex.toFixed(2)} m (${apex.apexError >= 0 ? '+' : ''}${apex.apexError.toFixed(2)} m)` : t.none }}
          </dd>
          <dt>{{ t.lastContact }}</dt>
          <dd>{{ apex ? ms(apex.contactDuration * 1000) : t.none }}</dd>
          <dt>{{ t.contactNow }}</dt>
          <dd>{{ ms(s?.currentContactMs) }}</dd>
          <dt>{{ t.grip }}</dt>
          <dd>{{ s?.gripActive ? t.yes : t.no }}</dd>
          <dt>{{ t.assist }}</dt>
          <dd>{{ apex ? `${apex.assistImpulse.toFixed(3)} N·s` : t.none }}</dd>
          <dt>{{ t.cycles }}</dt>
          <dd data-testid="hud-cycles">{{ s?.cycles ?? 0 }}</dd>
          <dt>{{ t.stabilization }}</dt>
          <dd class="small">{{ s?.stabilization }}</dd>
        </dl>
        <p v-if="s?.fault" class="fault" role="alert">
          <strong>{{ t.fault }}:</strong> {{ t.faults[s.fault] ?? s.fault }}. {{ t.resetHint }}
        </p>
      </section>

      <section aria-labelledby="perf-title">
        <h2 id="perf-title">{{ t.perf }}</h2>
        <dl>
          <dt>{{ t.fps }}</dt>
          <dd data-testid="hud-fps">{{ s?.fps ? s.fps.toFixed(0) : t.none }}</dd>
          <dt>{{ t.tick }}</dt>
          <dd>{{ s && Number.isFinite(s.tickP50Ms) ? `${s.tickP50Ms.toFixed(3)} / ${s.tickP95Ms.toFixed(3)} ms` : t.none }}</dd>
        </dl>
      </section>
    </aside>
  </div>
</template>
