<script setup lang="ts">
import { computed, reactive, watch } from 'vue';
import type { AppMode, MatchSettings } from '../app/runtime';
import { it as t } from '../i18n/it';
import { NET_HEIGHT_CM, NET_TENSION, SIDE_PLAYERS } from '../sim/court';
import type { MatchStatus } from '../sim/matchSimulation';

const props = defineProps<{ mode: AppMode; match?: MatchStatus; disabled: boolean }>();
const emit = defineEmits<{ mode: [mode: AppMode]; change: [patch: Partial<Record<keyof MatchSettings, unknown>>] }>();

const lastPoint = computed(() => {
  const p = props.match?.lastPoint;
  return p ? t.match.point(p.side, t.match.reasons[p.reason]) : t.none;
});

// Bozze locali: l'HUD si aggiorna più volte al secondo e non deve sovrascrivere ciò che si sta digitando.
const draft = reactive({ sideA: '', sideB: '', netHeightCm: '' });
const current = () => [props.match?.players[0], props.match?.players[1], props.match?.netHeightCm] as const;
const sync = () => {
  const [a, b, h] = current();
  Object.assign(draft, { sideA: String(a ?? ''), sideB: String(b ?? ''), netHeightCm: String(h ?? '') });
};
watch(() => current().join(), sync, { immediate: true });

/** Il campo mostra sempre il valore accettato, anche se quello digitato era vuoto o fuori limite. */
function apply(key: keyof typeof draft) {
  emit('change', { [key]: draft[key] });
  sync();
}
</script>

<template>
  <section aria-labelledby="match-title" class="match">
    <h2 id="match-title">{{ t.match.title }}</h2>
    <fieldset aria-describedby="match-mode-hint">
      <legend>{{ t.match.mode }}</legend>
      <label v-for="m in (['match', 'training'] as const)" :key="m">
        <input type="radio" name="app-mode" :value="m" :data-testid="`mode-${m}`" :checked="mode === m" :disabled="disabled" @change="emit('mode', m)" />
        {{ t.match.modes[m] }}
      </label>
      <small id="match-mode-hint">{{ t.match.modeHint }}</small>
    </fieldset>
    <template v-if="mode === 'match' && match">
      <label v-for="key in (['sideA', 'sideB'] as const)" :key="key" class="field">
        <span>{{ t.match[key] }}</span>
        <input
          type="number"
          inputmode="numeric"
          :data-testid="`match-${key}`"
          :min="SIDE_PLAYERS.min"
          :max="SIDE_PLAYERS.max"
          step="1"
          :value="draft[key]"
          :disabled="disabled"
          aria-describedby="match-side-hint"
          @input="draft[key] = ($event.target as HTMLInputElement).value"
          @change="apply(key)"
        />
      </label>
      <small id="match-side-hint">{{ t.match.sideHint(SIDE_PLAYERS.min, SIDE_PLAYERS.max) }}</small>
      <label class="field">
        <span>{{ t.match.netHeight }}</span>
        <input
          type="number"
          inputmode="numeric"
          data-testid="match-net-height"
          :min="NET_HEIGHT_CM.min"
          :max="NET_HEIGHT_CM.max"
          step="1"
          :value="draft.netHeightCm"
          :disabled="disabled"
          aria-describedby="match-height-hint"
          @input="draft.netHeightCm = ($event.target as HTMLInputElement).value"
          @change="apply('netHeightCm')"
        />
      </label>
      <small id="match-height-hint">{{ t.match.netHeightHint(NET_HEIGHT_CM.min, NET_HEIGHT_CM.max) }}</small>
      <label class="field">
        <span>{{ t.match.tension }}: <output>{{ t.match.tensionValue(match.netTension) }}</output></span>
        <input
          type="range"
          data-testid="match-net-tension"
          :min="NET_TENSION.min"
          :max="NET_TENSION.max"
          step="50"
          :value="match.netTension"
          :disabled="disabled"
          :aria-valuetext="t.match.tensionValue(match.netTension)"
          aria-describedby="match-tension-hint"
          @input="emit('change', { netTension: ($event.target as HTMLInputElement).value })"
        />
      </label>
      <small id="match-tension-hint">{{ t.match.tensionHint }}</small>
      <dl aria-live="off">
        <dt>{{ t.match.score }}</dt>
        <dd data-testid="hud-score">{{ match.score[0] }} – {{ match.score[1] }}</dd>
        <dt>{{ t.match.rally }}</dt>
        <dd data-testid="hud-rally">{{ match.rally }}</dd>
        <dt>{{ t.match.possession }}</dt>
        <dd data-testid="hud-possession">{{ match.possession === null ? t.none : t.match.possessionValue(match.possession, match.touches) }}</dd>
        <dt>{{ t.match.setSpeed }}</dt>
        <dd data-testid="hud-set-speed">{{ match.call ? t.match.setSpeedValue(match.call.speed) : t.none }}</dd>
        <dt>{{ t.match.setPosition }}</dt>
        <dd data-testid="hud-set-position">{{ match.call ? t.match.setPositionValue(match.call.lane, match.call.row, match.call.side) : t.none }}</dd>
        <dt>{{ t.match.lastPoint }}</dt>
        <dd data-testid="hud-last-point">{{ lastPoint }}</dd>
        <dt>{{ t.match.spikes }}</dt>
        <dd data-testid="hud-match-stats">{{ match.sets }} / {{ match.spikes }} / {{ match.netTouches }}</dd>
      </dl>
      <small>{{ t.match.callHint }}</small>
    </template>
  </section>
</template>
