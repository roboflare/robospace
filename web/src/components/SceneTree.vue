<script setup lang="ts">
import { computed } from 'vue';
import { storeToRefs } from 'pinia';
import { useSim } from '../stores/sim';

const sim = useSim();
const { scene, snapshot } = storeToRefs(sim);

const joints = computed(() => {
  const graph = scene.value;
  if (!graph) {
    return [];
  }
  return graph.joints
    .filter((joint) => joint.index !== null)
    .sort((left, right) => (left.index ?? 0) - (right.index ?? 0))
    .map((joint) => {
      const index = joint.index ?? 0;
      const angle = snapshot.value?.joints.position[index] ?? 0;
      const target = snapshot.value?.joints.target[index] ?? 0;
      const torque = snapshot.value?.joints.torque[index] ?? 0;
      const limit = joint.limits;
      const ratio = limit ? (angle - limit[0]) / (limit[1] - limit[0]) : 0.5;
      return {
        index,
        name: joint.name.replace(/_joint$/, ''),
        motor: joint.motor_id,
        channel: joint.can_channel,
        angle,
        target,
        torque,
        ratio: Math.min(Math.max(ratio, 0), 1),
        limit,
      };
    });
});

const links = computed(() => scene.value?.links.length ?? 0);
const meshes = computed(() => scene.value?.meshes.length ?? 0);
</script>

<template>
  <section class="tree panel">
    <div class="panel-title">
      <span>joints</span>
      <span class="mono">{{ links }} links · {{ meshes }} meshes</span>
    </div>

    <div class="head">
      <span>#</span>
      <span>joint</span>
      <span>angle</span>
      <span>target</span>
      <span>τ</span>
      <span>range</span>
    </div>

    <div class="rows">
      <div v-for="joint in joints" :key="joint.index" class="row">
        <span class="idx mono">{{ joint.index }}</span>
        <span class="name" :title="`motor ${joint.motor} · can ${joint.channel}`">
          {{ joint.name }}
        </span>
        <span class="num mono">{{ joint.angle.toFixed(3) }}</span>
        <span class="num mono dim">{{ joint.target.toFixed(3) }}</span>
        <span class="num mono dim">{{ joint.torque.toFixed(1) }}</span>
        <span class="track">
          <i :style="{ left: `${joint.ratio * 100}%` }" />
        </span>
      </div>
    </div>
  </section>
</template>

<style scoped>
.head,
.row {
  display: grid;
  grid-template-columns: 22px minmax(0, 1.5fr) 54px 54px 44px 56px;
  align-items: center;
  gap: 6px;
  padding: 3px 12px;
}

.head {
  color: var(--faint);
  font-size: 9.5px;
  letter-spacing: 0.08em;
  text-transform: uppercase;
  border-bottom: 1px solid var(--line-soft);
  padding-top: 6px;
  padding-bottom: 6px;
}

.rows {
  overflow: auto;
  max-height: 320px;
}

.row:nth-child(odd) {
  background: rgb(255 255 255 / 1.5%);
}

.idx {
  color: var(--faint);
  font-size: 10px;
}

.name {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  font-size: 11.5px;
  color: #c7d2e0;
}

.num {
  text-align: right;
  font-size: 10.5px;
}

.dim {
  color: var(--muted);
}

.track {
  position: relative;
  display: block;
  height: 4px;
  border-radius: 999px;
  background: #18222f;
}

.track i {
  position: absolute;
  top: -3px;
  width: 4px;
  height: 10px;
  margin-left: -2px;
  border-radius: 2px;
  background: var(--cyan);
}
</style>
