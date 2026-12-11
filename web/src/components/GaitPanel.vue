<script setup lang="ts">
import { computed, onMounted, ref, watch } from 'vue';
import { storeToRefs } from 'pinia';
import { useSim } from '../stores/sim';

const sim = useSim();
const { snapshot, contacts } = storeToRefs(sim);
const strip = ref<HTMLCanvasElement | null>(null);

const gait = computed(() => snapshot.value?.gait);
const odom = computed(() => snapshot.value?.odom);
const velocity = computed(() => snapshot.value?.base.lin_vel ?? [0, 0, 0]);

const metrics = computed(() => [
  { label: 'steps', value: gait.value ? String(gait.value.steps) : '0', unit: '' },
  { label: 'cadence', value: gait.value ? gait.value.cadence_hz.toFixed(2) : '0.00', unit: 'Hz' },
  { label: 'stride', value: gait.value ? gait.value.stride_m.toFixed(3) : '0.000', unit: 'm' },
  { label: 'distance', value: gait.value ? gait.value.distance_m.toFixed(2) : '0.00', unit: 'm' },
  { label: 'odom drift', value: odom.value ? odom.value.drift_m.toFixed(2) : '0.00', unit: 'm' },
  { label: 'height', value: snapshot.value ? snapshot.value.base.pose.position[2].toFixed(3) : '0.000', unit: 'm' },
]);

const projected = computed(() => {
  const points = sim.trail;
  if (points.length < 2) {
    return { path: '', points: [] as Array<[number, number]> };
  }
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  for (const [x, y] of points) {
    minX = Math.min(minX, x);
    maxX = Math.max(maxX, x);
    minY = Math.min(minY, y);
    maxY = Math.max(maxY, y);
  }
  const spanX = Math.max(maxX - minX, 0.4);
  const spanY = Math.max(maxY - minY, 0.4);
  const scale = Math.min(150 / spanX, 96 / spanY);
  const offsetX = 80 - ((minX + maxX) / 2) * scale;
  const offsetY = 55 + ((minY + maxY) / 2) * scale;
  const mapped = points.map(([x, y]): [number, number] => [
    offsetX + x * scale,
    offsetY - y * scale,
  ]);
  const path = mapped
    .map(([x, y], index) => `${index === 0 ? 'M' : 'L'}${x.toFixed(1)} ${y.toFixed(1)}`)
    .join(' ');
  return { path, points: mapped };
});

const trailPath = computed(() => projected.value.path);

const trailEnd = computed(() => {
  const points = projected.value.points;
  if (points.length === 0) {
    return null;
  }
  const [x, y] = points[points.length - 1];
  return { x, y };
});

function drawStrip() {
  const canvas = strip.value;
  if (!canvas) {
    return;
  }
  const context = canvas.getContext('2d');
  if (!context) {
    return;
  }
  const ratio = window.devicePixelRatio || 1;
  const width = canvas.clientWidth || 320;
  const height = 48;
  if (canvas.width !== Math.round(width * ratio)) {
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
  }
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  context.clearRect(0, 0, width, height);

  const rows = contacts.value;
  const samples = Math.max(rows[0]?.length ?? 0, 1);
  const cell = width / samples;
  rows.forEach((row, index) => {
    const y = index * 21 + 3;
    for (let sample = 0; sample < row.length; sample += 1) {
      context.fillStyle = row[sample] ? '#34d399' : '#232e3d';
      context.fillRect(sample * cell, y, Math.max(cell - 1, 1), 13);
    }
  });

  context.fillStyle = '#5c6a7d';
  context.font = '10px ui-monospace, monospace';
  context.fillText('L', 2, 13);
  context.fillText('R', 2, 34);
}

onMounted(drawStrip);
watch(() => snapshot.value?.seq, drawStrip);

const command = computed(() => snapshot.value?.cmd ?? { vx: 0, vy: 0, yaw: 0 });
const actual = computed(() => ({
  vx: velocity.value[0],
  vy: velocity.value[1],
  yaw: snapshot.value?.base.ang_vel[2] ?? 0,
}));

function bar(value: number, scale: number): string {
  return `${Math.min(Math.abs(value) / scale, 1) * 100}%`;
}
</script>

<template>
  <section class="gait panel">
    <div class="panel-title">
      <span>gait</span>
      <span class="mono">{{ snapshot?.policy.inference_hz.toFixed(0) ?? '0' }} Hz policy</span>
    </div>

    <div class="body">
      <canvas ref="strip" class="strip" />

      <div class="metrics">
        <div v-for="metric in metrics" :key="metric.label" class="metric">
          <span class="label">{{ metric.label }}</span>
          <span class="value mono">{{ metric.value }}<em>{{ metric.unit }}</em></span>
        </div>
      </div>

      <div class="split">
        <div class="tracking">
          <div class="row">
            <span class="label">vx</span>
            <span class="bar"><i class="cmd" :style="{ width: bar(command.vx, 1) }" /></span>
            <span class="bar"><i class="real" :style="{ width: bar(actual.vx, 1) }" /></span>
            <span class="num mono">{{ actual.vx.toFixed(2) }}</span>
          </div>
          <div class="row">
            <span class="label">vy</span>
            <span class="bar"><i class="cmd" :style="{ width: bar(command.vy, 0.6) }" /></span>
            <span class="bar"><i class="real" :style="{ width: bar(actual.vy, 0.6) }" /></span>
            <span class="num mono">{{ actual.vy.toFixed(2) }}</span>
          </div>
          <div class="row">
            <span class="label">yaw</span>
            <span class="bar"><i class="cmd" :style="{ width: bar(command.yaw, 1.5) }" /></span>
            <span class="bar"><i class="real" :style="{ width: bar(actual.yaw, 1.5) }" /></span>
            <span class="num mono">{{ actual.yaw.toFixed(2) }}</span>
          </div>
          <div class="legend">
            <span><i class="swatch cmd" /> command</span>
            <span><i class="swatch real" /> actual</span>
          </div>
        </div>

        <svg class="map" viewBox="0 0 160 110" role="img" aria-label="top-down trajectory">
          <rect x="0" y="0" width="160" height="110" rx="6" fill="#0a0f16" stroke="#1a2431" />
          <line x1="10" y1="55" x2="150" y2="55" stroke="#141d28" />
          <line x1="80" y1="10" x2="80" y2="100" stroke="#141d28" />
          <path :d="trailPath" fill="none" stroke="#22d3ee" stroke-width="1.6" stroke-linejoin="round" />
          <circle v-if="trailEnd" :cx="trailEnd.x" :cy="trailEnd.y" r="3" fill="#f97316" />
        </svg>
      </div>
    </div>
  </section>
</template>

<style scoped>
.body {
  padding: 10px 12px 12px;
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.strip {
  width: 100%;
  height: 48px;
  display: block;
}

.metrics {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 6px;
}

.metric {
  display: flex;
  flex-direction: column;
  gap: 2px;
  padding: 6px 8px;
  border: 1px solid var(--line-soft);
  border-radius: 7px;
  background: #0b111a;
}

.label {
  color: var(--faint);
  font-size: 10px;
  letter-spacing: 0.06em;
  text-transform: uppercase;
}

.value {
  font-size: 14px;
  color: var(--text);
}

.value em {
  color: var(--faint);
  font-style: normal;
  font-size: 10px;
  margin-left: 3px;
}

.split {
  display: grid;
  grid-template-columns: 1fr 160px;
  gap: 10px;
  align-items: stretch;
}

.tracking {
  display: flex;
  flex-direction: column;
  gap: 6px;
  justify-content: center;
}

.row {
  display: grid;
  grid-template-columns: 26px 1fr 1fr 40px;
  align-items: center;
  gap: 6px;
}

.bar {
  display: block;
  height: 6px;
  border-radius: 999px;
  background: #1a2331;
  overflow: hidden;
}

.bar i {
  display: block;
  height: 100%;
  border-radius: 999px;
}

i.cmd {
  background: #64748b;
}

i.real {
  background: var(--cyan);
}

.num {
  text-align: right;
  font-size: 11px;
  color: var(--muted);
}

.legend {
  display: flex;
  gap: 12px;
  color: var(--faint);
  font-size: 10px;
}

.legend span {
  display: inline-flex;
  align-items: center;
  gap: 5px;
}

.swatch {
  display: inline-block;
  width: 10px;
  height: 4px;
  border-radius: 2px;
}

.map {
  width: 160px;
  height: 110px;
}

@media (max-width: 1240px) {
  .split {
    grid-template-columns: 1fr;
  }

  .map {
    width: 100%;
  }
}
</style>
