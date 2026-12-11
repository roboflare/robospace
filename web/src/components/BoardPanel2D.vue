<script setup lang="ts">
import { computed } from 'vue';
import { storeToRefs } from 'pinia';
import { useSim } from '../stores/sim';

const sim = useSim();
const { snapshot } = storeToRefs(sim);

const power = computed(() => snapshot.value?.power);
const channels = computed(() => snapshot.value?.can.channels ?? []);
const branches = computed(() => power.value?.branch_current ?? [0, 0, 0, 0]);

// Branch currents span four orders of magnitude (sub-mA at idle, ~5 A under
// load). A square-root scale keeps both ends readable: mid-range currents stay
// distinguishable, and the floor keeps idle branches visible.
const BRANCH_FULL_SCALE_A = 6;

function branchHeight(value: number): number {
  const ratio = Math.sqrt(Math.max(value, 0) / BRANCH_FULL_SCALE_A);
  return Math.max(2, Math.min(ratio, 1) * 32);
}

function branchLabel(value: number): string {
  return value.toFixed(2);
}
</script>

<template>
  <section class="board panel">
    <div class="panel-title">
      <span>power tree</span>
      <span class="mono">{{ power ? power.total_power_w.toFixed(1) : '0.0' }} W</span>
    </div>

    <svg viewBox="0 0 380 298" class="diagram" role="img" aria-label="power and CAN topology">
      <defs>
        <linearGradient id="rail" x1="0" y1="0" x2="1" y2="0">
          <stop offset="0%" stop-color="#f97316" stop-opacity="0.85" />
          <stop offset="100%" stop-color="#f97316" stop-opacity="0.25" />
        </linearGradient>
      </defs>

      <!-- battery -->
      <g>
        <rect x="8" y="40" width="78" height="74" rx="8" class="node" />
        <text x="47" y="58" class="title" text-anchor="middle">BATT</text>
        <text x="47" y="76" class="value" text-anchor="middle">
          {{ power ? power.battery_voltage.toFixed(1) : '0.0' }} V
        </text>
        <text x="47" y="90" class="sub" text-anchor="middle">
          {{ power ? power.battery_current.toFixed(1) : '0.0' }} A
        </text>
        <rect x="18" y="100" width="58" height="6" rx="3" class="bar-bg" />
        <rect
          x="18"
          y="100"
          height="6"
          rx="3"
          class="bar-soc"
          :width="58 * (power?.battery_soc ?? 0)"
        />
      </g>

      <!-- 48V bus -->
      <path d="M86 78 H122" class="wire" />
      <text x="104" y="72" class="sub" text-anchor="middle">48V</text>

      <!-- tri-one board -->
      <g>
        <rect x="122" y="26" width="112" height="112" rx="8" class="node" />
        <text x="178" y="44" class="title" text-anchor="middle">TRI-ONE</text>
        <text x="178" y="60" class="value" text-anchor="middle">
          {{ power ? power.rail5v_current.toFixed(2) : '0.00' }} A · 5V
        </text>
        <text x="178" y="74" class="sub" text-anchor="middle">4 × XT30</text>

        <g v-for="(current, index) in branches" :key="index">
          <text :x="138 + index * 24" y="84" class="tiny" text-anchor="middle">
            {{ branchLabel(current) }}
          </text>
          <rect
            :x="130 + index * 24"
            :y="120 - branchHeight(current)"
            width="16"
            :height="branchHeight(current)"
            rx="3"
            class="branch"
          >
            <title>branch {{ index }}: {{ current.toFixed(3) }} A</title>
          </rect>
          <text :x="138 + index * 24" y="132" class="tiny" text-anchor="middle">{{ index }}</text>
        </g>
      </g>

      <!-- 5V rail to the RDK -->
      <path d="M234 44 H270" class="wire" />
      <text x="252" y="38" class="sub" text-anchor="middle">5V</text>

      <!-- RDK X5 -->
      <g>
        <rect x="270" y="26" width="102" height="60" rx="8" class="node" />
        <text x="321" y="44" class="title" text-anchor="middle">RDK X5</text>
        <text x="321" y="60" class="value" text-anchor="middle">
          {{ power ? power.rdk_temp_c.toFixed(1) : '0.0' }} °C
        </text>
        <text x="321" y="74" class="sub" text-anchor="middle">
          {{ power?.rdk_throttled ? 'throttled' : 'nominal' }}
        </text>
      </g>

      <!-- CAN channels -->
      <path d="M8 154 H372" class="divider" />
      <text x="8" y="150" class="tiny">CAN BUS</text>

      <g v-for="(channel, index) in channels" :key="index">
        <rect x="8" :y="166 + index * 32" width="364" height="28" rx="6" class="node" />
        <text x="16" :y="184 + index * 32" class="sub">CAN{{ index }}</text>
        <rect x="66" :y="176 + index * 32" width="170" height="8" rx="4" class="bar-bg" />
        <rect
          x="66"
          :y="176 + index * 32"
          height="8"
          rx="4"
          class="bar-load"
          :width="170 * channel.load"
        />
        <text x="244" :y="184 + index * 32" class="tiny">
          {{ (channel.load * 100).toFixed(0) }}%
        </text>
        <text x="272" :y="184 + index * 32" class="tiny">
          {{ channel.frames_per_s }} f/s
        </text>
        <text x="318" :y="184 + index * 32" class="tiny">{{ channel.errors }} err</text>
        <circle
          cx="358"
          :cy="180 + index * 32"
          r="3.5"
          :class="channel.bus_off ? 'led bad' : channel.errors > 0 ? 'led warn' : 'led ok'"
        />
      </g>
    </svg>
  </section>
</template>

<style scoped>
.diagram {
  width: 100%;
  height: auto;
  display: block;
  padding: 4px 6px 8px;
}

.node {
  fill: #0c131d;
  stroke: #243040;
  stroke-width: 1;
}

.title {
  fill: #cbd5e1;
  font-size: 9.5px;
  letter-spacing: 0.12em;
}

.value {
  fill: #e7edf6;
  font-family: var(--mono);
  font-size: 10.5px;
}

.sub {
  fill: #64748b;
  font-size: 8.5px;
  font-family: var(--mono);
}

.tiny {
  fill: #4b5a6d;
  font-size: 7.5px;
  font-family: var(--mono);
}

.wire {
  stroke: url(#rail);
  stroke-width: 2;
  fill: none;
}

.divider {
  stroke: #1d2836;
  stroke-width: 1;
}

.bar-bg {
  fill: #18222f;
}

.bar-soc {
  fill: #34d399;
}

.bar-load {
  fill: #22d3ee;
}

.branch {
  fill: #f97316;
  opacity: 0.75;
}

.led.ok {
  fill: #34d399;
}

.led.warn {
  fill: #fbbf24;
}

.led.bad {
  fill: #f87171;
}
</style>
