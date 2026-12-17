<script setup lang="ts">
import { computed, nextTick, onMounted, onUnmounted, ref, watch } from "vue";
import { applyLocale, guestKey, locale, localeNames, t, type Locale, type StatusKey } from "./i18n";
import type { ModuleView, Scene, SlotView, Snapshot } from "./types";
import { mountCircuit, mountMotion } from "./view3d";

const scene = ref<Scene | null>(null);
const snap = ref<Snapshot | null>(null);
const circuitMode = ref<"2d" | "3d">("2d");
const motionMode = ref<"2d" | "3d">("3d");
const status = ref<StatusKey>("connecting");
const notice = ref("");
const circuitCanvas = ref<HTMLCanvasElement | null>(null);
const motionCanvas = ref<HTMLCanvasElement | null>(null);

let socket: WebSocket | null = null;
let reconnect = 0;
let circuitView: { update(scene: Scene, snap: Snapshot): void; dispose(): void } | null = null;
let motionView: { update(scene: Scene, snap: Snapshot): void; dispose(): void } | null = null;
let frame = 0;

const guest = computed(() => t(guestKey(snap.value?.guest ?? "off")));

async function loadScene() {
  const response = await fetch("/api/scene");
  scene.value = (await response.json()) as Scene;
}

function connect() {
  window.clearTimeout(reconnect);
  const previous = socket;
  if (previous) {
    previous.onclose = null;
    previous.close();
  }
  const protocol = location.protocol === "https:" ? "wss" : "ws";
  const next = new WebSocket(`${protocol}://${location.host}/api/stream`);
  socket = next;
  next.onopen = () => {
    if (socket === next) status.value = "connected";
  };
  next.onmessage = (event) => {
    if (socket !== next) return;
    snap.value = JSON.parse(event.data as string) as Snapshot;
    draw();
  };
  next.onclose = () => {
    if (socket !== next) return;
    status.value = "reconnecting";
    reconnect = window.setTimeout(connect, 1000);
  };
}

function draw() {
  if (!scene.value || !snap.value) return;
  if (circuitMode.value === "3d" && circuitView) circuitView.update(scene.value, snap.value);
  if (motionMode.value === "3d" && motionView) motionView.update(scene.value, snap.value);
}

const viewBox = computed(() => {
  const modules = scene.value?.modules ?? [];
  if (modules.length === 0) return "0 0 200 120";
  const left = Math.min(...modules.map((item) => item.origin_mm[0] - item.size_mm[0] / 2)) - 64;
  const top = Math.min(...modules.map((item) => item.origin_mm[1] - item.size_mm[1] / 2)) - 36;
  const right = Math.max(...modules.map((item) => item.origin_mm[0] + item.size_mm[0] / 2)) + 72;
  const bottom = Math.max(...modules.map((item) => item.origin_mm[1] + item.size_mm[1] / 2)) + 36;
  return `${left} ${top} ${right - left} ${bottom - top}`;
});

function svgY(y: number): number {
  const modules = scene.value?.modules ?? [];
  if (modules.length === 0) return y;
  const top = Math.min(...modules.map((item) => item.origin_mm[1] - item.size_mm[1] / 2));
  const bottom = Math.max(...modules.map((item) => item.origin_mm[1] + item.size_mm[1] / 2));
  return top + bottom - y;
}

function voltage(module: string, port: string): string {
  const node = snap.value?.nodes.find((item) => item.module === module && item.id.includes(port));
  if (!node || node.voltage_v == null) return "";
  return `${node.voltage_v.toFixed(2)} V`;
}

function current(id: string): string {
  const wire = snap.value?.wires.find((item) => item.id === id);
  if (!wire || wire.current_a == null) return "";
  return `${wire.current_a.toFixed(2)} A`;
}

const stick = computed(() => {
  const links = snap.value?.links ?? [];
  return links.map((link) => ({
    name: link.name,
    x1: 160 + link.from[0] * 70 + link.from[1] * 240,
    y1: 360 - link.from[2] * 170,
    x2: 160 + link.to[0] * 70 + link.to[1] * 240,
    y2: 360 - link.to[2] * 170,
  }));
});

function slotAnchor(board: ModuleView, slot: SlotView) {
  const dx = slot.x_mm - board.origin_mm[0];
  const dy = slot.y_mm - board.origin_mm[1];
  const length = Math.hypot(dx, dy) || 1;
  return {
    x: slot.x_mm + (dx / length) * 11,
    y: slot.y_mm + (dy / length) * 7,
    anchor: dx > 6 ? "start" : dx < -6 ? "end" : "middle",
  };
}

function chooseLocale(event: Event) {
  const value = (event.target as HTMLSelectElement).value;
  if (value === "en" || value === "zh") applyLocale(value as Locale);
}

async function board(action: "up" | "down") {
  const response = await fetch("/api/board", {
    method: "POST",
    headers: { "content-type": "application/json" },
    body: JSON.stringify({ action }),
  });
  const text = await response.text();
  notice.value = response.ok ? "" : text;
}

function loop() {
  draw();
  frame = requestAnimationFrame(loop);
}

watch([circuitMode, motionMode], async () => {
  await nextTick();
  attach();
});

function attach() {
  circuitView?.dispose();
  motionView?.dispose();
  circuitView = null;
  motionView = null;
  if (circuitMode.value === "3d" && circuitCanvas.value) {
    circuitView = mountCircuit(circuitCanvas.value);
  }
  if (motionMode.value === "3d" && motionCanvas.value) {
    motionView = mountMotion(motionCanvas.value);
  }
  draw();
}

onMounted(async () => {
  await loadScene();
  connect();
  attach();
  frame = requestAnimationFrame(loop);
});

onUnmounted(() => {
  cancelAnimationFrame(frame);
  window.clearTimeout(reconnect);
  if (socket) {
    socket.onclose = null;
    socket.close();
    socket = null;
  }
  circuitView?.dispose();
  motionView?.dispose();
});
</script>

<template>
  <header>
    <h1>robospace</h1>
    <span class="meta">{{ scene?.robot ?? "ROBOTO ORIGIN" }} · {{ snap?.plant ?? "…" }}</span>
    <span class="meta">{{ t("circuit") }} {{ snap?.circuit_backend ?? "…" }}</span>
    <span class="meta">CAN {{ snap?.can_path ?? scene?.can_path }}</span>
    <span class="meta">{{ t("guestBoard") }} {{ guest }}</span>
    <span class="meta">{{ t(status) }} · t={{ snap?.t.toFixed(2) ?? "0.00" }} s</span>
    <label class="lang">
      <span class="meta">{{ t("language") }}</span>
      <select :value="locale" :aria-label="t('language')" @change="chooseLocale">
        <option v-for="item in localeNames" :key="item.id" :value="item.id">{{ item.label }}</option>
      </select>
    </label>
    <button @click="board('up')">{{ t("startBoard") }}</button>
    <button @click="board('down')">{{ t("stopBoard") }}</button>
  </header>
  <main>
    <section>
      <div class="toolbar">
        <strong>{{ t("circuit") }}</strong>
        <span>
          <button :class="{ active: circuitMode === '2d' }" @click="circuitMode = '2d'">2D</button>
          <button :class="{ active: circuitMode === '3d' }" @click="circuitMode = '3d'">3D</button>
        </span>
      </div>
      <div class="stage">
        <svg v-if="circuitMode === '2d'" :viewBox="viewBox">
          <g v-for="board in scene?.modules ?? []" :key="board.id">
            <rect
              :x="board.origin_mm[0] - board.size_mm[0] / 2"
              :y="svgY(board.origin_mm[1] + board.size_mm[1] / 2)"
              :width="board.size_mm[0]"
              :height="board.size_mm[1]"
              fill="#243044"
              stroke="#8fb4d9"
            />
            <text :x="board.origin_mm[0]" :y="svgY(board.origin_mm[1])" fill="#e7ecf3" font-size="3.6" text-anchor="middle">
              {{ board.name }}
            </text>
            <g v-for="slot in board.slots" :key="slot.port_id">
              <rect
                :x="slot.x_mm - slot.size_mm[0] / 2"
                :y="svgY(slot.y_mm + slot.size_mm[1] / 2)"
                :width="slot.size_mm[0]"
                :height="slot.size_mm[1]"
                :fill="slot.side === 'bottom' ? '#6e5b2e' : '#f0c14a'"
              />
              <text
                :x="slotAnchor(board, slot).x"
                :y="svgY(slotAnchor(board, slot).y)"
                :text-anchor="slotAnchor(board, slot).anchor"
                fill="#c5d4c8"
                font-size="2.4"
              >
                {{ slot.label }} {{ voltage(board.id, slot.port_id) }}
              </text>
            </g>
          </g>
          <g v-for="wire in scene?.wires ?? []" :key="wire.id">
            <line
              :x1="wire.from_mm[0]"
              :y1="svgY(wire.from_mm[1])"
              :x2="wire.to_mm[0]"
              :y2="svgY(wire.to_mm[1])"
              :stroke="wire.kind === 'data' ? '#7eb6ff' : '#f0c14a'"
              stroke-width="1.2"
            />
            <text
              :x="(wire.from_mm[0] + wire.to_mm[0]) / 2"
              :y="svgY((wire.from_mm[1] + wire.to_mm[1]) / 2) - 2"
              fill="#e7ecf3"
              font-size="2.4"
            >
              {{ wire.label }} {{ current(wire.id) }}
            </text>
          </g>
        </svg>
        <canvas v-else ref="circuitCanvas" />
        <div v-if="scene && scene.board_models !== 'loaded'" class="banner">
          {{ t("boardModels") }}
        </div>
      </div>
      <pre class="serial">{{ notice || snap?.serial_tail || t("serialEmpty") }}</pre>
    </section>
    <section>
      <div class="toolbar">
        <strong>{{ t("motion") }}</strong>
        <span>
          <button :class="{ active: motionMode === '2d' }" @click="motionMode = '2d'">2D</button>
          <button :class="{ active: motionMode === '3d' }" @click="motionMode = '3d'">3D</button>
        </span>
      </div>
      <div class="stage">
        <svg v-if="motionMode === '2d'" viewBox="0 0 320 420">
          <line
            v-for="(bone, index) in stick"
            :key="bone.name + index"
            :x1="bone.x1"
            :y1="bone.y1"
            :x2="bone.x2"
            :y2="bone.y2"
            stroke="#d5dbe6"
            stroke-width="3"
            stroke-linecap="round"
          />
        </svg>
        <canvas v-else ref="motionCanvas" />
        <div v-if="scene?.mesh_status !== 'loaded'" class="banner">
          {{ t("skeleton") }}
        </div>
      </div>
    </section>
  </main>
</template>
