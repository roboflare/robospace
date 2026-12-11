<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref, watch } from 'vue';
import { storeToRefs } from 'pinia';
import { RobotScene } from '../three/scene';
import { useSim } from '../stores/sim';

const container = ref<HTMLDivElement | null>(null);
const sim = useSim();
const { snapshot, scene, terrainScene } = storeToRefs(sim);

let view: RobotScene | null = null;
let loaded = false;

async function mount() {
  if (!container.value || view) {
    return;
  }
  view = new RobotScene(container.value);
  if (scene.value && !loaded) {
    await view.load(scene.value);
    loaded = true;
  }
  if (terrainScene.value) {
    await view.setTerrain(terrainScene.value);
  }
  if (snapshot.value) {
    view.update(snapshot.value);
  }
}

onMounted(mount);

watch(scene, async (graph) => {
  if (view && graph && !loaded) {
    await view.load(graph);
    loaded = true;
  }
});

watch(terrainScene, async (desc) => {
  if (view && desc) {
    await view.setTerrain(desc);
  }
});

watch(snapshot, (value) => {
  if (view && value) {
    view.update(value);
  }
});

onBeforeUnmount(() => {
  view?.dispose();
  view = null;
});
</script>

<template>
  <div class="viewport panel">
    <div ref="container" class="canvas"></div>

    <div class="overlay">
      <span class="chip mono">{{ snapshot?.terrain ?? '—' }}</span>
      <span class="chip mono">{{ snapshot?.scenario ?? 'idle' }}</span>
      <span class="chip mono">
        x {{ snapshot ? snapshot.base.pose.position[0].toFixed(2) : '0.00' }} · y
        {{ snapshot ? snapshot.base.pose.position[1].toFixed(2) : '0.00' }} · z
        {{ snapshot ? snapshot.base.pose.position[2].toFixed(2) : '0.00' }}
      </span>
      <span class="chip mono">{{ sim.speed.toFixed(2) }} m/s</span>
    </div>

    <div class="corner">
      <span class="dot" :class="sim.live ? 'live' : 'warn'" />
      <span class="mono">{{ sim.rateHz.toFixed(0) }} Hz</span>
    </div>

    <div v-if="!scene" class="hint">waiting for /api/scene…</div>
  </div>
</template>

<style scoped>
.viewport {
  position: relative;
  overflow: hidden;
  min-height: 0;
}

.canvas {
  position: absolute;
  inset: 0;
}

.overlay {
  position: absolute;
  left: 10px;
  top: 10px;
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
  pointer-events: none;
}

.corner {
  position: absolute;
  right: 10px;
  top: 10px;
  display: flex;
  align-items: center;
  gap: 7px;
  padding: 4px 9px;
  border: 1px solid var(--line);
  border-radius: 999px;
  background: rgb(8 11 17 / 70%);
  color: var(--muted);
  font-size: 11px;
  backdrop-filter: blur(4px);
}

.hint {
  position: absolute;
  inset: 0;
  display: grid;
  place-items: center;
  color: var(--muted);
  font-family: var(--mono);
  font-size: 12px;
}
</style>
