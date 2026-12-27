<script setup lang="ts">
import { computed, ref } from 'vue';
import { it as t } from '../i18n/it';
import {
  GRAPHICS_GROUPS,
  GRAPHICS_KEYS,
  PRESET_NAMES,
  graphicsField,
  isRelevant,
  matchingPreset,
  presetSettings,
  type GraphicsKey,
  type GraphicsPreset,
  type GraphicsSettings,
} from '../view/graphicsSettings';

/** Controlli generati dallo schema delle impostazioni grafiche: un parametro nuovo compare qui da solo. */
const props = defineProps<{ settings: GraphicsSettings; disabled: boolean; /** Riduzione automatica in corso. */ reduced: boolean }>();
const emit = defineEmits<{ change: [patch: Partial<GraphicsSettings>] }>();

const groups = GRAPHICS_GROUPS.map((id) => ({
  id,
  fields: GRAPHICS_KEYS.filter((key) => graphicsField(key).group === id).map((key) => ({ key, field: graphicsField(key), text: t.graphics.fields[key] })),
}));
const preset = computed(() => matchingPreset(props.settings));
const message = ref('');

const change = (key: GraphicsKey, value: unknown) => {
  message.value = '';
  emit('change', { [key]: value });
};
const input = (e: Event) => e.target as HTMLInputElement;
function onSelect(key: GraphicsKey, options: readonly (string | number)[], e: Event) {
  change(key, options[(e.target as HTMLSelectElement).selectedIndex]);
}
function applyPreset(name: GraphicsPreset) {
  emit('change', presetSettings(name));
  message.value = t.graphics.presetApplied(t.graphics.presets[name]);
}
function onPreset(e: Event) {
  const name = (e.target as HTMLSelectElement).value;
  if (name) applyPreset(name as GraphicsPreset);
}
async function copy() {
  try {
    await navigator.clipboard.writeText(JSON.stringify(props.settings, null, 2));
    message.value = t.graphics.copied;
  } catch {
    message.value = t.graphics.copyFailed;
  }
}

const enabled = (key: GraphicsKey) => !props.disabled && isRelevant(key, props.settings);
/** Tante cifre decimali quante ne ha il passo del cursore. */
const format = (value: number, step: number, unit = '') => {
  const digits = step >= 1 ? 0 : Math.ceil(-Math.log10(step) - 1e-9);
  const number = value.toLocaleString('it-IT', { minimumFractionDigits: digits, maximumFractionDigits: digits });
  return unit ? `${number} ${unit}` : number;
};
</script>

<template>
  <section aria-labelledby="gfx-title" class="graphics" data-testid="graphics-panel">
    <h2 id="gfx-title">{{ t.graphics.title }}</h2>
    <p class="hint">{{ t.graphics.hint }}</p>
    <label class="select">
      <span>{{ t.graphics.preset }}</span>
      <select data-testid="gfx-preset" :value="preset ?? ''" :disabled="disabled" @change="onPreset">
        <option value="" disabled>{{ t.graphics.custom }}</option>
        <option v-for="name in PRESET_NAMES" :key="name" :value="name">{{ t.graphics.presets[name] }}</option>
      </select>
    </label>
    <div class="buttons">
      <button type="button" class="secondary" data-testid="gfx-reset" :disabled="disabled || preset === 'standard'" @click="applyPreset('standard')">{{ t.graphics.reset }}</button>
      <button type="button" class="secondary" data-testid="gfx-copy" @click="copy">{{ t.graphics.copy }}</button>
    </div>
    <p class="message" role="status" data-testid="gfx-message">{{ message }}</p>
    <p v-if="reduced" class="reduced" role="status" data-testid="gfx-reduced">{{ t.graphics.reduced }}</p>

    <details v-for="(g, i) in groups" :key="g.id" :open="i === 0" :data-testid="`gfx-group-${g.id}`">
      <summary>{{ t.graphics.groups[g.id] }}</summary>
      <div v-for="{ key, field, text } in g.fields" :key="key" class="field">
        <label v-if="field.kind === 'toggle'" class="check">
          <input
            type="checkbox"
            :data-testid="`gfx-${key}`"
            :checked="settings[key] === true"
            :disabled="!enabled(key)"
            :aria-describedby="text.hint ? `gfx-${key}-hint` : undefined"
            @change="change(key, input($event).checked)"
          />
          {{ text.label }}
        </label>
        <template v-else>
          <label :for="`gfx-${key}`">
            {{ text.label }}<template v-if="field.kind === 'range'">: <output :for="`gfx-${key}`">{{ format(settings[key] as number, field.step, field.unit) }}</output></template>
          </label>
          <input
            v-if="field.kind === 'range'"
            :id="`gfx-${key}`"
            type="range"
            :data-testid="`gfx-${key}`"
            :min="field.min"
            :max="field.max"
            :step="field.step"
            :value="settings[key]"
            :disabled="!enabled(key)"
            :aria-valuetext="format(settings[key] as number, field.step, field.unit)"
            :aria-describedby="text.hint ? `gfx-${key}-hint` : undefined"
            @input="change(key, Number(input($event).value))"
          />
          <select
            v-else-if="field.kind === 'select'"
            :id="`gfx-${key}`"
            :data-testid="`gfx-${key}`"
            :disabled="!enabled(key)"
            :aria-describedby="text.hint ? `gfx-${key}-hint` : undefined"
            @change="onSelect(key, field.options, $event)"
          >
            <option v-for="o in field.options" :key="o" :value="o" :selected="settings[key] === o">{{ text.options?.[o] ?? o }}</option>
          </select>
          <input
            v-else
            :id="`gfx-${key}`"
            type="color"
            :data-testid="`gfx-${key}`"
            :value="settings[key]"
            :disabled="!enabled(key)"
            :aria-describedby="text.hint ? `gfx-${key}-hint` : undefined"
            @input="change(key, input($event).value)"
          />
        </template>
        <small v-if="text.hint" :id="`gfx-${key}-hint`">{{ text.hint }}</small>
      </div>
    </details>
  </section>
</template>
