<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue';
import { storeToRefs } from 'pinia';
import { useSim } from '../stores/sim';
import {
  FAULT_LABELS,
  SCENARIOS,
  TERRAINS,
  type FaultKind,
  type Terrain,
} from '../types';

const sim = useSim();
const { snapshot, health } = storeToRefs(sim);

const vx = ref(0);
const vy = ref(0);
const yaw = ref(0);
const terrain = ref<Terrain>('flat');
const scenario = ref<string>('walk-straight');
const faults = ref<FaultKind[]>([]);

const available = computed<FaultKind[]>(
  () => health.value?.faults ?? ['can_drop', 'can_bus_off', 'imu_dropout', 'battery_sag'],
);
const clipped = computed(() => snapshot.value?.cmd ?? { vx: 0, vy: 0, yaw: 0 });
const paused = computed(() => snapshot.value?.paused ?? true);
const fell = computed(() => snapshot.value?.gait.fall_time != null);
const activeFaults = computed(() => snapshot.value?.faults ?? []);

let timer: number | null = null;

function queueVelocity() {
  if (timer !== null) {
    return;
  }
  timer = window.setTimeout(() => {
    timer = null;
    void sim.setVelocity(vx.value, vy.value, yaw.value);
  }, 50);
}

watch([vx, vy, yaw], queueVelocity);

watch(
  () => snapshot.value?.terrain,
  (value) => {
    if (value) {
      terrain.value = value;
    }
  },
  { immediate: true },
);

function stop() {
  vx.value = 0;
  vy.value = 0;
  yaw.value = 0;
  void sim.setVelocity(0, 0, 0);
}

function reset() {
  vx.value = 0;
  vy.value = 0;
  yaw.value = 0;
  void sim.scenario('reset');
}

function togglePause() {
  void sim.scenario(paused.value ? 'resume' : 'pause');
}

function start() {
  void sim.scenario('start', scenario.value);
}

function changeTerrain(event: Event) {
  const value = (event.target as HTMLSelectElement).value as Terrain;
  terrain.value = value;
  void sim.setTerrain(value);
}

function toggleFault(kind: FaultKind) {
  const enabled = !faults.value.includes(kind);
  faults.value = enabled
    ? [...faults.value, kind]
    : faults.value.filter((entry) => entry !== kind);
  void sim.fault(kind, enabled);
}

const keys = new Set<string>();

function typing(target: EventTarget | null): boolean {
  const element = target as HTMLElement | null;
  return (
    element !== null &&
    (element.tagName === 'INPUT' || element.tagName === 'SELECT' || element.tagName === 'TEXTAREA')
  );
}

function applyKeys() {
  vx.value = (keys.has('w') ? 0.5 : 0) + (keys.has('s') ? -0.3 : 0);
  vy.value = (keys.has('a') ? 0.3 : 0) + (keys.has('d') ? -0.3 : 0);
  yaw.value = (keys.has('q') ? 0.8 : 0) + (keys.has('e') ? -0.8 : 0);
}

function onKeyDown(event: KeyboardEvent) {
  if (typing(event.target)) {
    return;
  }
  const key = event.key.toLowerCase();
  if (key === ' ') {
    event.preventDefault();
    stop();
    return;
  }
  if (['w', 'a', 's', 'd', 'q', 'e'].includes(key)) {
    event.preventDefault();
    keys.add(key);
    applyKeys();
  }
}

function onKeyUp(event: KeyboardEvent) {
  const key = event.key.toLowerCase();
  if (keys.delete(key)) {
    applyKeys();
  }
}

function onBlur() {
  keys.clear();
  applyKeys();
}

onMounted(() => {
  window.addEventListener('keydown', onKeyDown);
  window.addEventListener('keyup', onKeyUp);
  window.addEventListener('blur', onBlur);
});

onBeforeUnmount(() => {
  window.removeEventListener('keydown', onKeyDown);
  window.removeEventListener('keyup', onKeyUp);
  window.removeEventListener('blur', onBlur);
  if (timer !== null) {
    window.clearTimeout(timer);
  }
});
</script>

<template>
  <section class="pad panel">
    <div class="group">
      <header>
        <span>velocity command</span>
        <span class="hint mono">WASD · Q/E · space</span>
      </header>

      <label class="axis">
        <span class="axis-name">vx</span>
        <input v-model.number="vx" type="range" min="-1" max="1" step="0.05" />
        <span class="axis-value mono">{{ vx.toFixed(2) }}</span>
      </label>
      <label class="axis">
        <span class="axis-name">vy</span>
        <input v-model.number="vy" type="range" min="-0.6" max="0.6" step="0.05" />
        <span class="axis-value mono">{{ vy.toFixed(2) }}</span>
      </label>
      <label class="axis">
        <span class="axis-name">yaw</span>
        <input v-model.number="yaw" type="range" min="-1.5" max="1.5" step="0.05" />
        <span class="axis-value mono">{{ yaw.toFixed(2) }}</span>
      </label>

      <div class="clipped mono">
        published {{ clipped.vx.toFixed(2) }} / {{ clipped.vy.toFixed(2) }} /
        {{ clipped.yaw.toFixed(2) }}
      </div>
    </div>

    <div class="group">
      <header><span>scenario</span></header>
      <div class="row">
        <select v-model="scenario">
          <option v-for="name in SCENARIOS" :key="name" :value="name">{{ name }}</option>
        </select>
        <button class="btn primary" @click="start">start</button>
      </div>
      <div class="row">
        <select :value="terrain" @change="changeTerrain">
          <option v-for="name in TERRAINS" :key="name" :value="name">{{ name }}</option>
        </select>
        <button class="btn" @click="togglePause">{{ paused ? 'resume' : 'pause' }}</button>
      </div>
      <div class="row">
        <button class="btn" @click="stop">stop</button>
        <button class="btn danger" @click="reset">reset</button>
      </div>
      <div v-if="fell" class="alarm mono">fell at {{ snapshot?.gait.fall_time?.toFixed(2) }} s</div>
    </div>

    <div class="group">
      <header>
        <span>fault injection</span>
        <span v-if="activeFaults.length" class="hint mono">{{ activeFaults.length }} active</span>
      </header>
      <label v-for="kind in available" :key="kind" class="fault">
        <input
          type="checkbox"
          :checked="faults.includes(kind)"
          @change="toggleFault(kind)"
        />
        <span>{{ FAULT_LABELS[kind] }}</span>
        <span v-if="activeFaults.includes(kind)" class="dot warn" />
      </label>
      <div class="hint">faults are recorded in every snapshot</div>
    </div>
  </section>
</template>

<style scoped>
.pad {
  display: grid;
  grid-template-columns: minmax(260px, 1.2fr) minmax(220px, 0.9fr) minmax(190px, 0.7fr);
  gap: 18px;
  padding: 12px 16px;
}

.group {
  display: flex;
  flex-direction: column;
  gap: 8px;
  min-width: 0;
}

header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  font-size: 10px;
  letter-spacing: 0.14em;
  text-transform: uppercase;
  color: var(--muted);
}

.hint {
  color: var(--faint);
  font-size: 10.5px;
  letter-spacing: 0.02em;
  text-transform: none;
}

.axis {
  display: grid;
  grid-template-columns: 30px 1fr 46px;
  align-items: center;
  gap: 9px;
}

.axis-name {
  color: var(--muted);
  font-family: var(--mono);
  font-size: 11px;
}

.axis-value {
  text-align: right;
  font-size: 11.5px;
  color: var(--text);
}

.clipped {
  color: var(--faint);
  font-size: 10.5px;
}

.row {
  display: flex;
  gap: 7px;
}

.row select {
  flex: 1;
  min-width: 0;
}

.row .btn {
  flex: 1;
  padding: 6px 8px;
}

.fault {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 12px;
  color: var(--muted);
  cursor: pointer;
}

.fault input {
  accent-color: var(--amber);
}

.alarm {
  color: var(--red);
  font-size: 11px;
}

@media (max-width: 1080px) {
  .pad {
    grid-template-columns: 1fr;
  }
}
</style>
