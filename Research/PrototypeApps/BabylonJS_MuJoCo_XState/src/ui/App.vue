<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, reactive, ref, shallowRef, watch } from 'vue';
import loadMujoco from '@mujoco/mujoco';
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url';
import modelXml from '../model/athlete.xml?raw';
import { AppRuntime, type AppMode, type MatchSettings, type RuntimeStatus } from '../app/runtime';
import MatchPanel from './MatchPanel.vue';
import { stateTree } from '../machine/simMachine';
import { it as t } from '../i18n/it';
import GraphicsPanel from './GraphicsPanel.vue';
import StateTreeNode from './StateTreeNode.vue';
import type { MotionIntent } from '../locomotion/planarMotion';
import { TECHNIQUE_MODES, type TechniqueMode } from '../sim/technique';
import { MAX_PLAYERS, MIN_PLAYERS } from '../sim/formation';
import { playerColor } from '../view/playerColors';
import { DEFAULT_GRAPHICS, GRAPHICS_SCHEMA, loadGraphics, saveGraphics, type GraphicsSettings } from '../view/graphicsSettings';

const host = ref<HTMLElement | null>(null);
const status = shallowRef<RuntimeStatus | null>(null);
const runtime = shallowRef<AppRuntime | null>(null);

onMounted(async () => {
  const mode: AppMode = new URLSearchParams(location.search).get('modo') === 'allenamento' ? 'training' : 'match';
  const rt = new AppRuntime((s) => (status.value = s), undefined, undefined, mode);
  runtime.value = rt;
  rt.setGraphics(loadGraphics());
  // Esposto per gli smoke test automatici (sola lettura dello stato, nessun controllo nascosto).
  Object.assign(window, { __runtime: rt, __graphicsSchema: GRAPHICS_SCHEMA, __graphicsDefaults: DEFAULT_GRAPHICS });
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

// Albero statico della macchina e insieme dei nodi attivi (tutti i prefissi delle foglie attive).
const tree = stateTree();
const prefixes = (paths: string[]) => {
  const set = new Set<string>();
  for (const p of paths) {
    const parts = p.split('.');
    for (let i = 1; i <= parts.length; i++) set.add(parts.slice(0, i).join('.'));
  }
  return set;
};
const activeNodes = computed(() => prefixes(s.value?.activePaths ?? [s.value?.state ?? 'loading']));
const historyNodes = computed(() => prefixes(s.value?.historyPaths ?? []));
const transitions = computed(() => [...(s.value?.recentTransitions ?? [])].reverse().slice(0, 8));
const stateLabel = (region: string, v: string | null) => {
  if (v === null) return t.none;
  if (region === 'locomotion') return t.locomotionPhases[v] ?? v;
  if (region === 'ball') return t.ballPhases[v] ?? v;
  if (region === 'arms') return t.phases[v.replace('handling.', '')] ?? v;
  return t.states[v] ?? v;
};
const requestedSpeed = computed(() => {
  const b = s.value?.body;
  if (!b) return t.none;
  const kind = b.runRequested ? (b.aligned ? t.requestedRun : `${t.requestedRun}, ${t.notAligned}`) : t.requestedWalk;
  return `${b.requestedSpeed.toFixed(2)} m/s (${(b.requestedSpeed * 3.6).toFixed(1)} km/h) · ${kind}`;
});
const sec = (v: number | undefined) => (v === undefined || !Number.isFinite(v) ? t.none : `${v.toFixed(2)} s`);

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
// --- Locomozione manuale: controlli minimi (direzione continua, riferimento, velocità, orientamento) ---
const manual = reactive({ directionDeg: 0, frame: 'local' as 'local' | 'world', speed: 0, heading: 'hold' as 'hold' | 'travel' | 'yaw', yawDeg: 0 });
const isManual = computed(() => s.value?.body?.mode === 'manual');
const rad = (d: number) => (d * Math.PI) / 180;
const degOf = (r: number | undefined) => (r === undefined || !Number.isFinite(r) ? t.none : `${((((r * 180) / Math.PI + 180) % 360 + 360) % 360 - 180).toFixed(0)}°`);
function manualIntent(): MotionIntent {
  const heading =
    manual.heading === 'yaw' ? { mode: 'yaw' as const, yaw: rad(manual.yawDeg) } : manual.heading === 'travel' ? { mode: 'travel' as const } : { mode: 'hold' as const };
  return manual.speed > 0
    ? { kind: 'move', direction: rad(manual.directionDeg), frame: manual.frame, speed: manual.speed, heading }
    : { kind: 'stop', heading };
}
watch(manual, () => {
  if (isManual.value) runtime.value?.setManualIntent(manualIntent());
});
function onLocoMode(e: Event) {
  const mode = (e.target as HTMLInputElement).value as 'auto' | 'manual';
  runtime.value?.setLocomotionMode(mode);
  if (mode === 'manual') {
    manual.speed = 0;
    runtime.value?.setManualIntent(manualIntent());
  }
}
function stopManual() {
  manual.speed = 0;
  runtime.value?.setManualIntent(manualIntent());
}
const xy = (p: { x: number; y: number } | null | undefined) => (p ? `x ${p.x.toFixed(2)} m · y ${p.y.toFixed(2)} m` : t.none);
const ballLife = computed(() => {
  const st = s.value;
  if (!st || st.ballGeneration === undefined) return t.none;
  const where = st.recovery ? t.ballPhases[`lost.${st.recovery}`] : t.inPlay;
  return `${t.generation} ${st.ballGeneration} · ${where}`;
});

// --- Scelta del fondamentale di ricezione ---
function onTechnique(e: Event) {
  runtime.value?.setTechniqueMode((e.target as HTMLSelectElement).value as TechniqueMode);
}
const techniqueNow = computed(() => {
  const c = s.value?.technique;
  if (!c) return t.none;
  const who = (s.value?.playerCount ?? 1) > 1 ? `${t.playerShort(c.player)} · ` : '';
  return `${who}${c.grounded ? t.groundedSet : t.techniqueNames[c.technique]} (${t.receptionClasses[c.reception]})`;
});

const lastSpike = computed(() => {
  const k = s.value?.lastSpike;
  if (!k) return t.none;
  const deg = (r: number) => Math.round((r * 180) / Math.PI);
  return t.spikeSummary(Math.round(k.shot.speed * 3.6), -deg(k.shot.elevation), deg(k.shot.azimuth), k.standing);
});

// --- Partita ---
const isMatch = computed(() => s.value?.mode === 'match');
const applyMatch = (patch: Partial<Record<keyof MatchSettings, unknown>>) => runtime.value?.setMatch(patch);

/** Cambia le impostazioni grafiche dal pannello e le ricorda per la prossima visita. */
function onGraphics(patch: Partial<GraphicsSettings>) {
  if (runtime.value) saveGraphics(runtime.value.setGraphics(patch));
}
const perf = computed(() => s.value?.render ?? null);
const millis = (v: number) => `${v.toLocaleString('it-IT', { minimumFractionDigits: 1, maximumFractionDigits: 1 })} ms`;

// --- Squadra: numero di uomini, uomo selezionato, ruoli ---
const countInput = ref('1');
const countMessage = ref<{ kind: 'error' | 'info'; text: string } | null>(null);
watch(
  () => s.value?.playerCount,
  (n) => {
    if (n !== undefined) countInput.value = String(n);
  },
);
/** Applica il numero di uomini richiesto: i valori non numerici sono rifiutati, gli altri normalizzati. */
function applyCount(raw: string | number) {
  const text = String(raw).trim().replace(',', '.');
  const value = Number(text);
  if (text === '' || !Number.isFinite(value)) {
    countMessage.value = { kind: 'error', text: t.playerCountInvalid(MIN_PLAYERS, MAX_PLAYERS) };
    countInput.value = String(s.value?.playerCount ?? 1);
    return;
  }
  const n = runtime.value?.setPlayerCount(value) ?? 1;
  countInput.value = String(n);
  countMessage.value =
    n !== value ? { kind: 'info', text: t.playerCountAdjusted(n) } : { kind: 'info', text: t.playerCountApplied(n) };
}
function stepCount(delta: number) {
  applyCount((s.value?.playerCount ?? 1) + delta);
}
function onSelectPlayer(e: Event) {
  runtime.value?.selectPlayer(Number((e.target as HTMLSelectElement).value));
}
const team = computed(() => s.value?.players ?? []);
const roleText = (p: NonNullable<RuntimeStatus['players']>[number]) => {
  const roles: string[] = [];
  if (p.holder) roles.push(t.roles.holder);
  else if (p.interceptor) roles.push(t.roles.interceptor);
  if (p.destination && (s.value?.playerCount ?? 1) > 1) roles.push(t.roles.destination);
  if (p.thrower && !p.holder) roles.push(t.roles.thrower);
  if (!roles.length) roles.push(t.roles.formation);
  return roles.join(' · ');
};
const pid = (id: number | null | undefined) => (id === null || id === undefined ? t.none : t.playerLabel(id));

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
          <label><input type="radio" name="speed" value="0.5" :checked="s?.speed === 0.5" @change="onSpeed" /> 0,5×</label>
          <label><input type="radio" name="speed" value="0.75" :checked="s?.speed === 0.75" @change="onSpeed" /> 0,75×</label>
          <label><input type="radio" name="speed" value="1" :checked="s?.speed === 1" @change="onSpeed" /> 1×</label>
          <small>{{ t.speedHint }}</small>
        </fieldset>
        <label v-if="!isMatch" class="select">
          <span>{{ t.technique }}</span>
          <select data-testid="technique-mode" :value="s?.techniqueMode ?? 'auto'" :disabled="!runtime?.sim" aria-describedby="technique-hint" @change="onTechnique">
            <option v-for="mode in TECHNIQUE_MODES" :key="mode" :value="mode">{{ t.techniqueModes[mode] }}</option>
          </select>
          <small id="technique-hint">{{ t.techniqueHint }}</small>
        </label>
        <label class="check">
          <input type="checkbox" data-testid="chk-skeleton" :checked="s?.skeleton" @change="onSkeleton" /> {{ t.skeleton }}
        </label>
        <button type="button" class="secondary" :disabled="!runtime?.sim" @click="exportJson">{{ t.export }}</button>
      </section>

      <MatchPanel
        v-if="s"
        :mode="s.mode"
        :match="s.match"
        :disabled="!runtime?.sim"
        @mode="runtime?.setMode($event)"
        @change="applyMatch"
      />

      <section aria-labelledby="team-title" class="team">
        <h2 id="team-title">{{ t.team }}</h2>
        <div v-if="!isMatch" class="count">
          <label for="player-count">{{ t.playerCount }}</label>
          <div class="count-row">
            <button type="button" class="secondary" data-testid="btn-fewer" :aria-label="t.fewer" :disabled="!runtime?.sim || (s?.playerCount ?? 1) <= MIN_PLAYERS" @click="stepCount(-1)">−</button>
            <input
              id="player-count"
              v-model="countInput"
              data-testid="player-count"
              type="number"
              inputmode="numeric"
              :min="MIN_PLAYERS"
              :max="MAX_PLAYERS"
              step="1"
              :disabled="!runtime?.sim"
              aria-describedby="player-count-hint player-count-msg"
              @change="applyCount(countInput)"
              @keydown.enter.prevent="applyCount(countInput)"
            />
            <button type="button" class="secondary" data-testid="btn-more" :aria-label="t.more" :disabled="!runtime?.sim || (s?.playerCount ?? 1) >= MAX_PLAYERS" @click="stepCount(1)">+</button>
          </div>
          <small id="player-count-hint">{{ t.playerCountHint(MIN_PLAYERS, MAX_PLAYERS) }}</small>
          <p id="player-count-msg" :class="['count-msg', countMessage?.kind]" data-testid="player-count-msg" :role="countMessage?.kind === 'error' ? 'alert' : 'status'" aria-live="polite">
            {{ countMessage?.text ?? '' }}
          </p>
        </div>
        <label class="select">
          <span>{{ t.selectedPlayer }}</span>
          <select data-testid="selected-player" :value="s?.selectedPlayer ?? 1" :disabled="!runtime?.sim" aria-describedby="selected-hint" @change="onSelectPlayer">
            <option v-for="p in team" :key="p.id" :value="p.id">{{ t.playerLabel(p.id) }} ({{ t.hands[p.hand] }})</option>
          </select>
          <small id="selected-hint">{{ t.selectedPlayerHint }}</small>
        </label>
        <p v-if="!isMatch && (s?.playerCount ?? 1) > 1" class="hint">{{ t.teamLegend }}</p>
      </section>

      <section v-if="!isMatch && (s?.playerCount ?? 1) > 1" aria-labelledby="team-hud-title" class="hud team-hud">
        <h2 id="team-hud-title">{{ t.teamHud }}</h2>
        <dl aria-live="off">
          <dt>{{ t.formationRadius }}</dt>
          <dd data-testid="hud-radius">{{ m(s?.formationRadius) }}</dd>
          <dt>{{ t.lastPass }}</dt>
          <dd data-testid="hud-last-pass">{{ s?.thrower ? `${pid(s.thrower)} → ${pid(s.destination)}` : t.none }}</dd>
          <dt>{{ t.receiver }}</dt>
          <dd data-testid="hud-receiver">{{ pid(s?.interceptor) }}</dd>
          <dt>{{ t.passesStats }}</dt>
          <dd data-testid="hud-passes">{{ `${s?.passes ?? 0} / ${s?.passesToOthers ?? 0} / ${s?.receivedByDestination ?? 0}` }}</dd>
        </dl>
        <table data-testid="team-table">
          <caption class="sr-only">{{ t.teamTable }}</caption>
          <thead>
            <tr>
              <th scope="col">{{ t.colPlayer }}</th>
              <th scope="col">{{ t.colHand }}</th>
              <th scope="col">{{ t.colRole }}</th>
              <th scope="col">{{ t.colArms }}</th>
              <th scope="col">{{ t.colSlot }}</th>
            </tr>
          </thead>
          <tbody>
            <tr v-for="p in team" :key="p.id" :class="{ selected: p.selected }" :data-testid="`team-row-${p.id}`">
              <th scope="row">
                <span class="chip" :style="{ background: playerColor(p.id) }" aria-hidden="true"></span>{{ p.id }}<span v-if="p.selected" class="sr-only"> ({{ t.roles.selected }})</span>
              </th>
              <td :data-testid="`team-hand-${p.id}`">{{ t.hands[p.hand] }}</td>
              <td :data-testid="`team-role-${p.id}`">{{ roleText(p) }}</td>
              <td>{{ p.phase ? t.phases[p.phase] : t.none }}</td>
              <td>{{ m(p.slotDistance) }}</td>
            </tr>
          </tbody>
        </table>
      </section>

      <GraphicsPanel v-if="s" :settings="s.graphics" :disabled="!runtime?.sim" :reduced="s.quality > 0" @change="onGraphics" />

      <section aria-labelledby="loco-title" class="loco">
        <h2 id="loco-title">{{ t.loco }}</h2>
        <fieldset>
          <legend>{{ t.locoMode }}</legend>
          <label v-for="mode in ['auto', 'manual']" :key="mode">
            <input type="radio" name="loco-mode" :value="mode" :data-testid="`loco-${mode}`" :checked="(s?.body?.mode ?? 'auto') === mode" :disabled="!runtime?.sim" @change="onLocoMode" />
            {{ t.locoModes[mode] }}
          </label>
        </fieldset>
        <div v-if="isManual" class="manual" data-testid="loco-manual-controls">
          <p class="hint">{{ t.locoManualHint }}</p>
          <label class="range">
            <span>{{ t.direction }}: <output data-testid="loco-direction-value">{{ manual.directionDeg }}°</output></span>
            <input v-model.number="manual.directionDeg" type="range" min="0" max="359" step="1" data-testid="loco-direction" :aria-valuetext="`${manual.directionDeg} gradi`" />
            <small>{{ t.directionHint }}</small>
          </label>
          <fieldset>
            <legend>{{ t.frame }}</legend>
            <label v-for="f in ['local', 'world']" :key="f"><input v-model="manual.frame" type="radio" name="loco-frame" :value="f" :data-testid="`loco-frame-${f}`" /> {{ t.frames[f] }}</label>
          </fieldset>
          <label class="range">
            <span>{{ t.speedMs }}: <output>{{ manual.speed.toFixed(1) }} m/s</output></span>
            <input v-model.number="manual.speed" type="range" min="0" max="2" step="0.1" data-testid="loco-speed" :aria-valuetext="`${manual.speed.toFixed(1)} metri al secondo`" />
          </label>
          <fieldset>
            <legend>{{ t.heading }}</legend>
            <label v-for="h in ['hold', 'travel', 'yaw']" :key="h"><input v-model="manual.heading" type="radio" name="loco-heading" :value="h" :data-testid="`loco-heading-${h}`" /> {{ t.headings[h] }}</label>
          </fieldset>
          <label v-if="manual.heading === 'yaw'" class="range">
            <span>{{ t.yawTarget }}: <output>{{ manual.yawDeg }}°</output></span>
            <input v-model.number="manual.yawDeg" type="range" min="-180" max="180" step="1" data-testid="loco-yaw" :aria-valuetext="`${manual.yawDeg} gradi`" />
          </label>
          <button type="button" class="secondary" data-testid="loco-stop" @click="stopManual">{{ t.stop }}</button>
        </div>
        <button v-if="!isMatch" type="button" class="secondary" data-testid="btn-force-unreachable" :disabled="s?.state !== 'running' && s?.state !== 'paused'" :aria-describedby="'force-hint'" @click="runtime?.forceUnreachable()">
          {{ t.forceUnreachable }}<span v-if="s?.forcedThrowsPending"> ({{ t.forcePending }})</span>
        </button>
        <small v-if="!isMatch" id="force-hint">{{ t.forceUnreachableHint }}</small>
        <label class="check">
          <input type="checkbox" data-testid="chk-follow" :checked="s?.followCamera" @change="runtime?.setFollowCamera(($event.target as HTMLInputElement).checked)" /> {{ t.followCamera }}
        </label>
        <p class="hint">{{ t.sceneLegend }}</p>
      </section>

      <section aria-labelledby="loco-hud-title" class="hud">
        <h2 id="loco-hud-title">{{ (s?.playerCount ?? 1) > 1 ? t.locoHudOf(s?.selectedPlayer ?? 1) : t.locoHud }}</h2>
        <dl aria-live="off">
          <dt>{{ t.handedness }}</dt>
          <dd data-testid="hud-hand">{{ s?.hand ? t.hands[s.hand] : t.none }}</dd>
          <dt>{{ t.locoMode }}</dt>
          <dd data-testid="hud-loco-mode">{{ s?.body ? t.locoModeShort[s.body.mode] : t.none }}</dd>
          <dt>{{ t.bodyPos }}</dt>
          <dd data-testid="hud-body-pos">{{ xy(s?.body) }}</dd>
          <dt>{{ t.bodyYaw }}</dt>
          <dd data-testid="hud-body-yaw">{{ degOf(s?.body?.yaw) }}</dd>
          <dt>{{ t.gait }}</dt>
          <dd data-testid="hud-gait">{{ s?.body ? t.gaits[s.body.gait] : t.none }}</dd>
          <dt>{{ t.requestedSpeed }}</dt>
          <dd data-testid="hud-requested-speed">{{ requestedSpeed }}</dd>
          <dt>{{ t.bodySpeed }}</dt>
          <dd data-testid="hud-body-speed">{{ s?.body ? `${s.body.speed.toFixed(2)} m/s` : t.none }}</dd>
          <dt>{{ t.posture }}</dt>
          <dd>{{ s?.body ? t.postures[s.body.posture] : t.none }}</dd>
          <dt>{{ t.intercept }}</dt>
          <dd data-testid="hud-intercept">{{ s?.intercept ? t.interceptStates[s.intercept] : t.none }}</dd>
          <dt>{{ t.catchPoint }}</dt>
          <dd>{{ xy(s?.catchPoint) }}</dd>
          <dt>{{ t.ballLife }}</dt>
          <dd data-testid="hud-ball-life">{{ ballLife }}</dd>
          <dt>{{ t.lossesRespawns }}</dt>
          <dd data-testid="hud-losses">{{ s?.losses !== undefined ? `${s.losses} / ${s.respawns}` : t.none }}</dd>
          <dt>{{ t.groundBalls }}</dt>
          <dd data-testid="hud-ground-balls">{{ s?.groundBalls ?? t.none }}</dd>
          <dt>{{ t.drift }}</dt>
          <dd>{{ s?.lastDrift ? `${Math.hypot(s.lastDrift.x, s.lastDrift.y).toFixed(2)} m/s` : t.none }}</dd>
        </dl>
      </section>

      <section aria-labelledby="hud-title" class="hud">
        <h2 id="hud-title">{{ t.hud }}</h2>
        <dl aria-live="off">
          <dt>{{ t.state }}</dt>
          <dd data-testid="hud-state">{{ t.states[s?.state ?? 'loading'] }}</dd>
          <dt>{{ t.locomotion }}</dt>
          <dd data-testid="hud-locomotion">{{ s?.locomotion ? t.locomotionPhases[s.locomotion] : t.none }}</dd>
          <dt>{{ t.feet }}</dt>
          <dd>{{ s?.state === 'running' || s?.state === 'paused' ? t.feetStates[s?.feet ?? 'none'] : t.none }}</dd>
          <dt>{{ t.phase }}</dt>
          <dd data-testid="hud-phase">{{ s?.phase ? t.phases[s.phase] : t.none }}</dd>
          <dt>{{ t.techniqueNow }}</dt>
          <dd data-testid="hud-technique">{{ techniqueNow }}</dd>
          <dt>{{ t.techniqueCounts }}</dt>
          <dd data-testid="hud-technique-counts">{{ `${s?.techniqueCounts?.palleggio ?? 0} / ${s?.techniqueCounts?.bagher ?? 0} / ${s?.techniqueCounts?.schiacciata ?? 0}` }}</dd>
          <dt>{{ t.lastSpike }}</dt>
          <dd data-testid="hud-last-spike">{{ lastSpike }}</dd>
          <dt>{{ t.ballPhase }}</dt>
          <dd data-testid="hud-ball-phase">
            {{ s?.ballPhase ? t.ballPhases[s.ballPhase] : s?.recovery ? t.ballPhases[`lost.${s.recovery}`] : s?.phase ? t.ballPhases.held : t.none }}
          </dd>
          <dt>{{ t.timeToCatch }}</dt>
          <dd>{{ s?.ballPhase ? sec(s?.timeToCatch) : t.none }}</dd>
          <dt>{{ t.simTime }}</dt>
          <dd>{{ s?.time !== undefined ? `${s.time.toFixed(2)} s` : t.none }}</dd>
          <dt>{{ t.target }}</dt>
          <dd class="target" data-testid="hud-target">{{ m(s?.targetZ) }}</dd>
          <dt>{{ t.targetNominal }}</dt>
          <dd>{{ m(s?.nominalTargetZ) }}</dd>
          <dt>{{ t.ballZ }}</dt>
          <dd data-testid="hud-ball">{{ m(s?.ballZ) }}</dd>
          <dt>{{ t.headRef }}</dt>
          <dd class="head">{{ m(s?.headReferenceZ) }} <small>({{ t.headNow }} {{ m(s?.headZ) }})</small></dd>
          <dt>{{ t.lastApex }}</dt>
          <dd data-testid="hud-apex">
            {{ apex ? `${apex.apex.toFixed(2)} m / ${apex.target.toFixed(2)} m (${apex.apexError >= 0 ? '+' : ''}${apex.apexError.toFixed(2)} m)` : t.none }}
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
          <dt>{{ t.gaze }}</dt>
          <dd data-testid="hud-gaze">{{ s?.gaze ? t.gazeStates[s.gaze] : t.none }}</dd>
          <dt>{{ t.selfContacts }}</dt>
          <dd>{{ s?.selfContacts !== undefined ? `${s.selfContacts} (${((s.selfPenetration ?? 0) * 1000).toFixed(1)} mm)` : t.none }}</dd>
          <dt>{{ t.stabilization }}</dt>
          <dd class="small">{{ s?.stabilization }}</dd>
        </dl>
        <p v-if="s?.fault" class="fault" role="alert">
          <strong>{{ t.fault }}:</strong> {{ t.faults[s.fault] ?? s.fault }}. {{ t.resetHint }}
        </p>
      </section>

      <section aria-labelledby="machine-title" class="machine">
        <h2 id="machine-title">{{ t.machine }}</h2>
        <p class="hint">{{ t.machineHint }}</p>
        <ul class="state-tree" data-testid="state-tree">
          <StateTreeNode v-for="c in tree.children" :key="c.path" :node="c" :active="activeNodes" :remembered="historyNodes" />
        </ul>
        <h3>{{ t.transitions }}</h3>
        <ol class="transitions" data-testid="transitions" aria-live="off">
          <li v-for="(tr, i) in transitions" :key="`${tr.tick}-${tr.region}-${i}`">
            <span class="time">{{ tr.time.toFixed(3) }} s</span>
            <span v-if="tr.player" class="who" :title="t.playerLabel(tr.player)">{{ t.playerShort(tr.player) }}</span>
            <span class="region">{{ t.regions[tr.region] ?? tr.region }}</span>
            {{ stateLabel(tr.region, tr.from) }} → <strong>{{ stateLabel(tr.region, tr.to) }}</strong>
          </li>
          <li v-if="!transitions.length">{{ t.none }}</li>
        </ol>
      </section>

      <section aria-labelledby="perf-title">
        <h2 id="perf-title">{{ t.perf }}</h2>
        <dl>
          <dt>{{ t.fps }}</dt>
          <dd data-testid="hud-fps">{{ s?.fps ? s.fps.toFixed(0) : t.none }}{{ s?.quality ? ` (${t.reducedQuality})` : '' }}</dd>
          <dt>{{ t.tick }}</dt>
          <dd>{{ s && Number.isFinite(s.tickP50Ms) ? `${s.tickP50Ms.toFixed(3)} / ${s.tickP95Ms.toFixed(3)} ms` : t.none }}</dd>
          <template v-if="perf">
            <dt>{{ t.resolution }}</dt>
            <dd data-testid="hud-resolution">{{ `${perf.width} × ${perf.height}` }}</dd>
            <dt>{{ t.drawCalls }}</dt>
            <dd data-testid="hud-draw-calls">{{ `${perf.drawCalls} / ${perf.triangles.toLocaleString('it-IT')}` }}</dd>
            <dt>{{ t.renderCpu }}</dt>
            <dd>{{ millis(perf.cpuMs) }}</dd>
            <template v-if="s?.graphics.gpuTimer">
              <dt>{{ t.renderGpu }}</dt>
              <dd data-testid="hud-gpu">{{ perf.gpuMs !== null ? millis(perf.gpuMs) : perf.gpuTimerSupported ? t.none : t.gpuUnsupported }}</dd>
            </template>
          </template>
        </dl>
      </section>
    </aside>
  </div>
</template>
