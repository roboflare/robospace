<script setup lang="ts">
import { computed, onMounted, ref } from 'vue';
import { storeToRefs } from 'pinia';
import BoardPanel2D from './components/BoardPanel2D.vue';
import ControlPad from './components/ControlPad.vue';
import GaitPanel from './components/GaitPanel.vue';
import SceneTree from './components/SceneTree.vue';
import TelemetryCharts from './components/TelemetryCharts.vue';
import Viewport3D from './components/Viewport3D.vue';
import { useSim } from './stores/sim';

const sim = useSim();
const { snapshot, health, status, statusDetail, error } = storeToRefs(sim);
const tab = ref<'board' | 'joints'>('board');

const badgeClass = computed(() => {
  switch (snapshot.value?.policy.source) {
    case 'official_fallback':
      return 'badge fallback';
    case 'stand':
      return 'badge stand';
    default:
      return 'badge user';
  }
});

const badgeLabel = computed(() => {
  switch (snapshot.value?.policy.source) {
    case 'official_fallback':
      return 'OFFICIAL FALLBACK';
    case 'stand':
      return 'STAND CONTROLLER';
    default:
      return 'USER POLICY';
  }
});

const statusLabel = computed(() => {
  if (snapshot.value?.error) {
    return 'stopped';
  }
  if (snapshot.value?.gait.fall_time != null) {
    return 'fallen';
  }
  switch (status.value) {
    case 'live':
      return 'live';
    case 'connecting':
      return 'connecting';
    case 'reconnecting':
      return 'reconnecting';
    case 'mismatch':
      return 'schema mismatch';
    case 'offline':
      return 'offline';
    default:
      return 'idle';
  }
});

const statusDot = computed(() => {
  if (snapshot.value?.error || snapshot.value?.gait.fall_time != null) {
    return 'dot bad';
  }
  if (status.value === 'live') {
    return 'dot live';
  }
  if (status.value === 'mismatch' || status.value === 'offline') {
    return 'dot bad';
  }
  return 'dot warn';
});

const sha = computed(() => {
  const value = snapshot.value?.policy.sha256;
  return value ? value.slice(0, 10) : '—';
});

onMounted(() => {
  void sim.start();
});
</script>

<template>
  <div class="app">
    <header class="topbar">
      <div class="brand">
        <span class="mark">RS</span>
        <div class="brand-text">
          <strong>robospace</strong>
          <span>RPO hardware-in-the-loop</span>
        </div>
      </div>

      <div class="chips">
        <span class="chip mono">{{ health?.backend ?? 'backend' }}</span>
        <span class="chip mono">schema {{ sim.schema }}</span>
        <span class="chip mono">{{ snapshot?.scenario ?? 'no scenario' }}</span>
        <span class="chip mono">{{ snapshot?.terrain ?? 'flat' }}</span>
        <span class="chip mono">
          {{ snapshot?.policy.obs_dim ?? 0 }} → {{ snapshot?.policy.action_dim ?? 0 }}
        </span>
      </div>

      <div class="right">
        <span :class="badgeClass" :title="snapshot?.policy.fallback_reason ?? 'policy actually driving the joints'">
          {{ badgeLabel }}
          <em class="mono">{{ snapshot?.policy.spec || 'stand' }} · {{ sha }}</em>
        </span>
        <span class="status">
          <span :class="statusDot" />
          <span class="mono">{{ statusLabel }}</span>
          <span v-if="status === 'live'" class="mono dim">{{ sim.rateHz.toFixed(0) }} Hz</span>
        </span>
      </div>
    </header>

    <main class="layout">
      <Viewport3D class="viewport" />

      <aside class="side">
        <GaitPanel />
        <TelemetryCharts />

        <section class="panel tabbed">
          <div class="tabs">
            <button :class="{ active: tab === 'board' }" @click="tab = 'board'">power &amp; can</button>
            <button :class="{ active: tab === 'joints' }" @click="tab = 'joints'">joints</button>
          </div>
          <BoardPanel2D v-if="tab === 'board'" />
          <SceneTree v-else />
        </section>
      </aside>
    </main>

    <ControlPad />

    <div v-if="snapshot?.error" class="failure">
      <strong>engine stopped</strong>
      <span>{{ snapshot.error }}</span>
    </div>

    <div v-if="error" class="toast" @click="sim.error = ''">
      <strong>error</strong>
      <span>{{ error }}</span>
      <span class="dismiss">dismiss</span>
    </div>

    <div v-if="statusDetail && status !== 'live'" class="notice mono">{{ statusDetail }}</div>
  </div>
</template>

<style scoped>
.app {
  height: 100%;
  display: grid;
  grid-template-rows: auto minmax(0, 1fr) auto;
  gap: 8px;
  padding: 8px;
}

.topbar {
  display: flex;
  align-items: center;
  gap: 18px;
  padding: 8px 14px;
  border: 1px solid var(--line);
  border-radius: 10px;
  background: linear-gradient(180deg, #101724, #0b1018);
}

.brand {
  display: flex;
  align-items: center;
  gap: 10px;
  min-width: 0;
}

.mark {
  display: grid;
  place-items: center;
  width: 30px;
  height: 30px;
  border-radius: 8px;
  background: linear-gradient(140deg, #f97316, #b45309);
  color: #0b1018;
  font-family: var(--mono);
  font-size: 12px;
  font-weight: 700;
  letter-spacing: -0.04em;
}

.brand-text {
  display: flex;
  flex-direction: column;
  line-height: 1.15;
}

.brand-text strong {
  font-size: 14px;
  letter-spacing: 0.02em;
}

.brand-text span {
  color: var(--faint);
  font-size: 10px;
  letter-spacing: 0.06em;
  text-transform: uppercase;
}

.chips {
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
  flex: 1;
  min-width: 0;
}

.right {
  display: flex;
  align-items: center;
  gap: 12px;
}

.badge em {
  font-style: normal;
  opacity: 0.75;
  font-size: 10px;
}

.status {
  display: flex;
  align-items: center;
  gap: 7px;
  color: var(--muted);
  font-size: 11px;
}

.dim {
  color: var(--faint);
}

.layout {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 402px;
  gap: 8px;
  min-height: 0;
}

.viewport {
  min-height: 0;
}

.side {
  display: flex;
  flex-direction: column;
  gap: 8px;
  min-height: 0;
  overflow: auto;
  padding-right: 2px;
}

.tabbed {
  display: flex;
  flex-direction: column;
  min-height: 0;
}

.tabs {
  display: flex;
  gap: 2px;
  padding: 6px 6px 0;
  border-bottom: 1px solid var(--line-soft);
}

.tabs button {
  border: 1px solid transparent;
  border-bottom: none;
  background: transparent;
  color: var(--faint);
  padding: 6px 12px;
  border-radius: 6px 6px 0 0;
  font-size: 11px;
  letter-spacing: 0.04em;
  text-transform: uppercase;
  cursor: pointer;
}

.tabs button.active {
  color: var(--text);
  background: #0d141e;
  border-color: var(--line);
}

.failure {
  position: fixed;
  left: 50%;
  top: 62px;
  transform: translateX(-50%);
  display: flex;
  align-items: center;
  gap: 10px;
  max-width: min(760px, 92vw);
  padding: 8px 14px;
  border: 1px solid rgb(248 113 113 / 50%);
  border-radius: 8px;
  background: #1d1114;
  color: #fecaca;
  font-size: 12px;
  z-index: 20;
}

.failure strong {
  font-size: 10px;
  letter-spacing: 0.1em;
  text-transform: uppercase;
  color: #f87171;
  white-space: nowrap;
}

.toast {
  position: fixed;
  left: 50%;
  bottom: 132px;
  transform: translateX(-50%);
  display: flex;
  align-items: center;
  gap: 10px;
  max-width: min(720px, 90vw);
  padding: 9px 14px;
  border: 1px solid rgb(248 113 113 / 45%);
  border-radius: 8px;
  background: #1b1113;
  color: #fecaca;
  font-size: 12px;
  cursor: pointer;
  z-index: 20;
}

.toast strong {
  font-size: 10px;
  letter-spacing: 0.1em;
  text-transform: uppercase;
  color: #f87171;
}

.dismiss {
  color: var(--faint);
  font-size: 10px;
  margin-left: auto;
}

.notice {
  position: fixed;
  right: 14px;
  bottom: 132px;
  padding: 6px 10px;
  border: 1px solid var(--line);
  border-radius: 6px;
  background: #0d141e;
  color: var(--muted);
  font-size: 11px;
  z-index: 20;
}

@media (max-width: 1080px) {
  .app {
    height: auto;
    min-height: 100%;
  }

  .layout {
    grid-template-columns: 1fr;
  }

  .viewport {
    height: 48vh;
  }

  .topbar {
    flex-wrap: wrap;
  }
}
</style>
