<script setup lang="ts">
import { computed } from 'vue';
import type { StateTreeNode } from '../machine/simMachine';
import { it as t } from '../i18n/it';

const props = defineProps<{ node: StateTreeNode; active: ReadonlySet<string>; remembered: ReadonlySet<string> }>();
// Un nodo è attivo se è (o contiene) una foglia attiva; in pausa i nodi conservati nella history
// profonda sono evidenziati a parte.
const isActive = computed(() => props.active.has(props.node.path));
const isRemembered = computed(() => !isActive.value && props.remembered.has(props.node.path));
const isLeaf = computed(() => props.node.children.length === 0);
</script>

<template>
  <li :class="{ active: isActive, remembered: isRemembered }" :aria-current="isActive && isLeaf ? 'true' : undefined">
    <span class="node">
      <span class="marker" aria-hidden="true">{{ isActive ? '●' : isRemembered ? '◐' : '○' }}</span>
      {{ t.nodes[node.path] ?? t.nodes[node.key] ?? node.key }}
      <small v-if="node.type === 'parallel'" class="parallel">{{ t.parallel }}</small>
      <span v-if="isActive" class="sr-only">{{ t.activeState }}</span>
      <span v-else-if="isRemembered" class="sr-only">{{ t.historyState }}</span>
    </span>
    <ul v-if="!isLeaf">
      <StateTreeNode v-for="c in node.children" :key="c.path" :node="c" :active="active" :remembered="remembered" />
    </ul>
  </li>
</template>
