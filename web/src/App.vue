<script setup lang="ts">
import { computed, nextTick, onMounted, onUnmounted, ref, watch } from "vue";
import { applyLocale, guestKey, locale, localeNames, t, type Locale } from "./i18n";
import { mountSerial, type SerialTerm } from "./serialTerm";
import type { DepthFrame, Scene, SceneWire, SlotView, Snapshot } from "./types";
import { mountCircuit, mountMotion } from "./view3d";

const scene = ref<Scene | null>(null);
const snap = ref<Snapshot | null>(null);
const circuitMode = ref<"2d" | "3d">("2d");
const motionMode = ref<"2d" | "3d">("3d");
const notice = ref("");
const circuitCanvas = ref<HTMLCanvasElement | null>(null);
const circuitSvg = ref<SVGSVGElement | null>(null);
const motionCanvas = ref<HTMLCanvasElement | null>(null);
const depthCanvas = ref<HTMLCanvasElement | null>(null);
const depthStatus = ref("");
const serialPane = ref<HTMLElement | null>(null);
const serialTermHost = ref<HTMLElement | null>(null);
const view = ref<{ x: number; y: number; w: number; h: number } | null>(null);
let drag: { x: number; y: number; vx: number; vy: number } | null = null;

let socket: WebSocket | null = null;
let reconnect = 0;
let circuitView: { update(scene: Scene, snap: Snapshot): void; dispose(): void } | null = null;
let motionView: { update(scene: Scene, snap: Snapshot): void; dispose(): void } | null = null;
let serialTerm: SerialTerm | null = null;
let frame = 0;
let padWasPresent = false;
let serialSizeTimer = 0;
let serialSizeSent = "";
let serialSizePending = "";
let sessionToken = "";
let holdPaused: boolean | null = null;

async function loadSession() {
  const response = await fetch("/api/session");
  const body = (await response.json()) as { token: string };
  sessionToken = body.token;
}

function authHeaders(): Record<string, string> {
  return {
    "content-type": "application/json",
    "x-robospace-token": sessionToken,
  };
}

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
  next.onmessage = (event) => {
    if (socket !== next) return;
    applySnapshot(JSON.parse(event.data as string) as Snapshot);
  };
  next.onclose = () => {
    if (socket !== next) return;
    reconnect = window.setTimeout(connect, 1000);
  };
}

function applySnapshot(nextSnap: Snapshot, fromBoard = false) {
  if (!fromBoard && holdPaused !== null && nextSnap.paused !== holdPaused) return;
  if (!fromBoard && holdPaused !== null && nextSnap.paused === holdPaused) holdPaused = null;
  if (snap.value) {
    if (!fromBoard && nextSnap.t < snap.value.t) return;
    if (nextSnap.serial_seq === snap.value.serial_seq && !nextSnap.serial_tail) {
      nextSnap.serial_tail = snap.value.serial_tail;
    }
  }
  snap.value = nextSnap;
}

async function refreshSnapshot() {
  const response = await fetch("/api/snapshot");
  if (!response.ok) return;
  const nextSnap = (await response.json()) as Snapshot;
  holdPaused = nextSnap.paused;
  applySnapshot(nextSnap, true);
}

function draw() {
  if (!scene.value || !snap.value) return;
  if (circuitMode.value === "3d" && circuitView) circuitView.update(scene.value, snap.value);
  if (motionMode.value === "3d" && motionView) motionView.update(scene.value, snap.value);
}

const fitted = computed(() => {
  const modules = scene.value?.modules ?? [];
  if (modules.length === 0) return { x: 0, y: 0, w: 200, h: 120 };
  const path = (scene.value?.wires ?? []).flatMap((wire) => wire.path_mm ?? []);
  const labels = [
    ...modules.flatMap((item) =>
      item.slots.flatMap((slot) => {
        const lines = Math.max(slot.label_lines?.length ?? 1, 1);
        const step = slot.label_step_mm ?? -2.6;
        return [
          [slot.label_x_mm, slot.label_y_mm],
          [slot.label_x_mm, slot.label_y_mm + step * (lines - 1)],
        ];
      }),
    ),
  ];
  const left =
    Math.min(
      ...modules.map((item) => item.origin_mm[0] - item.size_mm[0] / 2),
      ...path.map((point) => point[0]),
      ...labels.map((point) => point[0]),
    ) - 64;
  const top =
    Math.min(
      ...modules.map((item) => item.origin_mm[1] - item.size_mm[1] / 2),
      ...path.map((point) => point[1]),
      ...labels.map((point) => point[1]),
    ) - 36;
  const right =
    Math.max(
      ...modules.map((item) => item.origin_mm[0] + item.size_mm[0] / 2),
      ...path.map((point) => point[0]),
      ...labels.map((point) => point[0]),
    ) + 72;
  const bottom =
    Math.max(
      ...modules.map((item) => item.origin_mm[1] + item.size_mm[1] / 2),
      ...path.map((point) => point[1]),
      ...labels.map((point) => point[1]),
    ) + 36;
  return { x: left, y: top, w: right - left, h: bottom - top };
});

const viewBox = computed(() => {
  const box = view.value ?? fitted.value;
  return `${box.x} ${box.y} ${box.w} ${box.h}`;
});

watch(fitted, (box) => {
  view.value = { ...box };
});

function clientToView(svg: SVGSVGElement, clientX: number, clientY: number) {
  const rect = svg.getBoundingClientRect();
  const box = view.value ?? fitted.value;
  return {
    x: box.x + ((clientX - rect.left) / Math.max(rect.width, 1)) * box.w,
    y: box.y + ((clientY - rect.top) / Math.max(rect.height, 1)) * box.h,
  };
}

function onWheel(event: WheelEvent) {
  const svg = circuitSvg.value;
  const box = view.value ?? fitted.value;
  if (!svg) return;
  const point = clientToView(svg, event.clientX, event.clientY);
  const factor = event.deltaY > 0 ? 1.12 : 1 / 1.12;
  const width = Math.min(fitted.value.w * 4, Math.max(fitted.value.w / 8, box.w * factor));
  const height = width * (box.h / box.w);
  const sx = (point.x - box.x) / box.w;
  const sy = (point.y - box.y) / box.h;
  view.value = { x: point.x - sx * width, y: point.y - sy * height, w: width, h: height };
}

function onPointerDown(event: PointerEvent) {
  const box = view.value ?? fitted.value;
  drag = { x: event.clientX, y: event.clientY, vx: box.x, vy: box.y };
  (event.currentTarget as SVGSVGElement).setPointerCapture(event.pointerId);
}

function onPointerMove(event: PointerEvent) {
  const svg = circuitSvg.value;
  const box = view.value ?? fitted.value;
  if (!drag || !svg) return;
  const rect = svg.getBoundingClientRect();
  view.value = {
    x: drag.vx - ((event.clientX - drag.x) / Math.max(rect.width, 1)) * box.w,
    y: drag.vy - ((event.clientY - drag.y) / Math.max(rect.height, 1)) * box.h,
    w: box.w,
    h: box.h,
  };
}

function onPointerUp() {
  drag = null;
}

function boardFill(id: string): string {
  return id === "battery" ? "#243044" : "#141612";
}

function boardStroke(id: string): string {
  return id === "battery" ? "#8fb4d9" : "#3c4038";
}

function svgY(y: number): number {
  const modules = scene.value?.modules ?? [];
  if (modules.length === 0) return y;
  const top = Math.min(...modules.map((item) => item.origin_mm[1] - item.size_mm[1] / 2));
  const bottom = Math.max(...modules.map((item) => item.origin_mm[1] + item.size_mm[1] / 2));
  return top + bottom - y;
}

function formatVoltage(value: number | null | undefined): string {
  if (value == null) return "";
  return `${value.toFixed(2)} V`;
}

function formatNumber(value: number | null | undefined, digits: number): string {
  if (value == null) return "";
  return value.toFixed(digits);
}

function voltage(module: string, slot: SlotView): string {
  if (!slot.rail) return "";
  const node = snap.value?.nodes.find((item) => item.module === module && item.rail === slot.rail);
  return formatVoltage(node?.voltage_v);
}

function imuUsbStatus(): string {
  const status = snap.value?.imu?.status ?? "connected";
  return status === "unpowered" ? t("imuUnpowered") : t("imuConnected");
}

function cameraUsbStatus(): string {
  const status = snap.value?.camera?.status ?? "disconnected";
  if (status === "unpowered") return t("cameraUnpowered");
  if (status === "unavailable") return t("cameraUnavailable");
  if (status === "disconnected") return t("cameraDisconnected");
  return t("cameraOnline");
}

function cameraPanelStatus(): string {
  return cameraUsbStatus();
}

function slotLines(module: string, slot: SlotView): string[] {
  const lines = slot.label_lines?.length ? [...slot.label_lines] : [slot.label];
  const volts = voltage(module, slot);
  if (volts) {
    const last = lines.length - 1;
    lines[last] = `${lines[last].trimEnd()} ${volts}`;
  }
  if (snap.value?.imu && slot.port_id === snap.value.imu.usb) {
    const last = lines.length - 1;
    lines[last] = `${lines[last].trimEnd()} ${imuUsbStatus()}`;
  }
  if (snap.value?.camera && slot.port_id === snap.value.camera.usb) {
    const last = lines.length - 1;
    lines[last] = `${lines[last].trimEnd()} ${cameraUsbStatus()}`;
  }
  return lines;
}

function slotLineDy(slot: SlotView): number {
  return -(slot.label_step_mm ?? -2.6);
}

const motorRows = computed(() =>
  (scene.value?.motors ?? []).map((motor) => {
    const joint = snap.value?.joints.find((item) => item.name === motor.name);
    return {
      ...motor,
      position: formatNumber(joint?.position, 3) || t("emptyValue"),
      velocity: formatNumber(joint?.velocity, 3) || t("emptyValue"),
      torque: formatNumber(joint?.torque, 3) || t("emptyValue"),
      owner: joint?.owner || t("emptyValue"),
      winding:
        joint?.current_a == null
          ? t("emptyValue")
          : `${formatNumber(joint.current_a, 2)} A`,
    };
  }),
);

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

function projectMotion(point: [number, number, number]): { x: number; y: number } {
  return {
    x: 160 + point[0] * 70 + point[1] * 240,
    y: 360 - point[2] * 170,
  };
}

const headMark = computed(() => {
  const bodies = snap.value?.bodies ?? [];
  const torso = bodies.find((body) => body.name === "torso_link" || body.name === "torso");
  const head = bodies.find((body) => body.name === "head_link");
  if (!torso || !head) return null;
  return { from: projectMotion(torso.position), to: projectMotion(head.position) };
});

const cameraMark = computed(() => {
  const camera = snap.value?.camera;
  if (!camera) return null;
  const origin = projectMotion(camera.position);
  const tip: [number, number, number] = [
    camera.position[0] + (camera.rotation[0] ?? 0) * 0.08,
    camera.position[1] + (camera.rotation[3] ?? 0) * 0.08,
    camera.position[2] + (camera.rotation[6] ?? 0) * 0.08,
  ];
  return { origin, tip: projectMotion(tip) };
});

const imuMark = computed(() => {
  const imu = snap.value?.imu;
  if (!imu) return null;
  const origin = projectMotion(imu.position);
  const axis = (column: number) => {
    const tip: [number, number, number] = [
      imu.position[0] + (imu.rotation[column] ?? 0) * 0.06,
      imu.position[1] + (imu.rotation[3 + column] ?? 0) * 0.06,
      imu.position[2] + (imu.rotation[6 + column] ?? 0) * 0.06,
    ];
    return projectMotion(tip);
  };
  return { origin, x: axis(0), y: axis(1), z: axis(2) };
});

function formatVec(values: number[] | undefined, digits: number): string {
  if (!values || values.length === 0) return t("emptyValue");
  return values.map((value) => value.toFixed(digits)).join("  ");
}

function wirePath(wire: SceneWire): string {
  const path = wire.path_mm?.length ? wire.path_mm : [wire.from_mm, wire.to_mm];
  return path.map((point) => `${point[0]},${svgY(point[1])}`).join(" ");
}

function wireStroke(id: string, kind: string): string {
  if (kind === "data") return "#7eb6ff";
  const wire = snap.value?.wires.find((item) => item.id === id);
  if (wire && wire.current_a === 0) return "#888888";
  return "#f0c14a";
}

function chooseLocale(event: Event) {
  const value = (event.target as HTMLSelectElement).value;
  if (value === "en" || value === "zh") applyLocale(value as Locale);
}

const guestOn = computed(() => (snap.value?.guest ?? "off") !== "off");
const guestLabel = computed(() => t(guestKey(snap.value?.guest ?? "off")));
const paused = computed(() => snap.value?.paused === true);

const serialLive = computed(
  () => !notice.value && (snap.value?.guest ?? "off") !== "off",
);

const serialPlaceholder = computed(
  () => notice.value || (!serialLive.value ? t("serialEmpty") : ""),
);

function syncSerial() {
  serialTerm?.apply(snap.value?.serial_tail ?? "", serialLive.value);
}

watch(
  [serialLive, () => snap.value?.serial_tail, notice],
  () => {
    syncSerial();
  },
  { flush: "post" },
);

watch(
  () => snap.value?.guest,
  async (phase) => {
    if (phase === "ubuntu" || phase === "motion") {
      await nextTick();
      serialTerm?.focus();
      const size = serialTerm?.fit();
      if (size) queueSerialSize(size.cols, size.rows);
    }
  },
);

watch(serialLive, (live) => {
  if (!live) {
    serialSizeSent = "";
    serialSizePending = "";
    window.clearTimeout(serialSizeTimer);
    return;
  }
  const size = serialTerm?.fit();
  if (size) queueSerialSize(size.cols, size.rows);
});

async function sendSerial(data: string) {
  if (!serialLive.value || !data) return;
  await fetch("/api/board", {
    method: "POST",
    headers: authHeaders(),
    body: JSON.stringify({ action: "serial", command: data }),
  });
}

function queueSerialSize(cols: number, rows: number) {
  if (!serialLive.value || cols < 2 || rows < 2) return;
  const key = `${cols}x${rows}`;
  if (key === serialSizeSent) return;
  serialSizePending = key;
  window.clearTimeout(serialSizeTimer);
  serialSizeTimer = window.setTimeout(() => {
    void sendSerialSize(cols, rows, key);
  }, 200);
}

async function sendSerialSize(cols: number, rows: number, key: string) {
  if (!serialLive.value || serialSizePending !== key) return;
  const response = await fetch("/api/board", {
    method: "POST",
    headers: authHeaders(),
    body: JSON.stringify({ action: "resize", rows, cols }),
  });
  if (response.ok) {
    serialSizeSent = key;
    return;
  }
  if (serialLive.value && serialSizePending === key) {
    serialSizeTimer = window.setTimeout(() => {
      void sendSerialSize(cols, rows, key);
    }, 2000);
  }
}

async function board(action: "up" | "down" | "pause" | "resume") {
  const response = await fetch("/api/board", {
    method: "POST",
    headers: authHeaders(),
    body: JSON.stringify({ action }),
  });
  const text = await response.text();
  notice.value = response.ok ? "" : text;
  if (response.ok && snap.value && (action === "pause" || action === "resume")) {
    snap.value = { ...snap.value, paused: action === "pause" };
  }
  if (response.ok) await refreshSnapshot();
}

async function toggleBoard() {
  await board(guestOn.value ? "down" : "up");
}

async function togglePause() {
  await board(paused.value ? "resume" : "pause");
}

function pressed(pad: Gamepad, index: number): number {
  return pad.buttons[index]?.pressed || (pad.buttons[index]?.value ?? 0) > 0.5 ? 1 : 0;
}

function axisValue(pad: Gamepad, index: number): number {
  const value = pad.axes[index] ?? 0;
  return Math.round(Math.max(-1, Math.min(1, value)) * 32767);
}

function triggerValue(pad: Gamepad, index: number): number {
  const value = pad.buttons[index]?.value ?? 0;
  return Math.round(Math.max(0, Math.min(1, value)) * 65534 - 32767);
}

function padFrame(pad: Gamepad) {
  return {
    buttons: [
      pressed(pad, 0),
      pressed(pad, 1),
      pressed(pad, 2),
      pressed(pad, 3),
      pressed(pad, 4),
      pressed(pad, 5),
      pressed(pad, 8),
      pressed(pad, 9),
      pressed(pad, 16),
      pressed(pad, 10),
      pressed(pad, 11),
    ],
    axes: [
      axisValue(pad, 0),
      axisValue(pad, 1),
      triggerValue(pad, 6),
      axisValue(pad, 2),
      axisValue(pad, 3),
      triggerValue(pad, 7),
    ],
  };
}

function idleFrame() {
  return {
    buttons: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    axes: [0, 0, -32767, 0, 0, -32767],
  };
}

async function pollGamepad() {
  try {
    const pads = navigator.getGamepads?.() ?? [];
    const pad = [...pads].find((item) => item && item.connected);
    if (pad) {
      padWasPresent = true;
      await fetch("/api/joy", {
        method: "POST",
        headers: authHeaders(),
        body: JSON.stringify(padFrame(pad)),
      });
      return;
    }
    if (padWasPresent) {
      padWasPresent = false;
      await fetch("/api/joy", {
        method: "POST",
        headers: authHeaders(),
        body: JSON.stringify(idleFrame()),
      });
    }
  } catch {
    return;
  }
}

const gamepadStatus = computed(() => {
  const joy = snap.value?.joy;
  if (joy?.connected && joy.source === "page") return t("gamepadPage");
  if (joy?.connected && joy.source === "host") return t("gamepadHost");
  return t("gamepadMissing");
});

let lastJoyPoll = 0;
let lastDepthPoll = 0;
let depthBusy = false;

async function pollDepth() {
  if (depthBusy) return;
  depthBusy = true;
  try {
    const response = await fetch("/api/depth");
    if (!response.ok) return;
    const frame = (await response.json()) as DepthFrame;
    depthStatus.value = frame.status;
    const canvas = depthCanvas.value;
    if (!canvas) return;
    canvas.dataset.depthStatus = frame.status;
    const width = frame.width || 480;
    const height = frame.height || 270;
    canvas.width = width;
    canvas.height = height;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;
    if (!frame.millimetres.length) {
      ctx.fillStyle = "#0b0e13";
      ctx.fillRect(0, 0, width, height);
      return;
    }
    const image = ctx.createImageData(width, height);
    for (let index = 0; index < frame.millimetres.length; index += 1) {
      const mm = frame.millimetres[index] ?? 0;
      const shade = mm === 0 ? 0 : Math.max(16, 255 - Math.min(255, Math.floor(mm / 16)));
      image.data[index * 4] = shade;
      image.data[index * 4 + 1] = shade;
      image.data[index * 4 + 2] = shade;
      image.data[index * 4 + 3] = 255;
    }
    ctx.putImageData(image, 0, 0);
  } catch {
    return;
  } finally {
    depthBusy = false;
  }
}

function loop() {
  draw();
  const now = performance.now();
  if (now - lastJoyPoll >= 20) {
    lastJoyPoll = now;
    void pollGamepad();
  }
  if (now - lastDepthPoll >= 120) {
    lastDepthPoll = now;
    void pollDepth();
  }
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
  await loadSession();
  await loadScene();
  const initial = await fetch("/api/snapshot");
  snap.value = (await initial.json()) as Snapshot;
  connect();
  attach();
  await nextTick();
  if (serialTermHost.value) {
    serialTerm = mountSerial(
      serialTermHost.value,
      (data) => {
        void sendSerial(data);
      },
      () => serialLive.value,
      (size) => {
        queueSerialSize(size.cols, size.rows);
      },
    );
    syncSerial();
  }
  frame = requestAnimationFrame(loop);
  document.addEventListener("visibilitychange", onVisible);
});

function onVisible() {
  if (document.visibilityState === "visible") void pollGamepad();
}

onUnmounted(() => {
  cancelAnimationFrame(frame);
  document.removeEventListener("visibilitychange", onVisible);
  window.clearTimeout(reconnect);
  window.clearTimeout(serialSizeTimer);
  if (socket) {
    socket.onclose = null;
    socket.close();
    socket = null;
  }
  circuitView?.dispose();
  motionView?.dispose();
  serialTerm?.dispose();
  serialTerm = null;
});
</script>

<template>
  <header>
    <div class="brand">
      <img src="/roboflare-mark.svg" alt="" width="28" height="28" />
      <h1>RoboSpace</h1>
    </div>
    <label class="lang">
      <select :value="locale" aria-label="English / 中文" @change="chooseLocale">
        <option v-for="item in localeNames" :key="item.id" :value="item.id">{{ item.label }}</option>
      </select>
    </label>
    <span class="controls">
      <button :class="{ active: guestOn }" @click="toggleBoard">
        {{ guestOn ? t("stopBoard") : t("startBoard") }}
      </button>
      <button :class="{ active: paused }" @click="togglePause">
        {{ paused ? t("resumeBoard") : t("pauseBoard") }}
      </button>
    </span>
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
        <svg
          v-if="circuitMode === '2d'"
          ref="circuitSvg"
          class="board"
          :viewBox="viewBox"
          @wheel.prevent="onWheel"
          @pointerdown="onPointerDown"
          @pointermove="onPointerMove"
          @pointerup="onPointerUp"
          @pointercancel="onPointerUp"
          @dblclick="view = { ...fitted }"
        >
          <g v-memo="[scene]">
            <g v-for="board in scene?.modules ?? []" :key="board.id">
              <rect
                :x="board.origin_mm[0] - board.size_mm[0] / 2"
                :y="svgY(board.origin_mm[1] + board.size_mm[1] / 2)"
                :width="board.size_mm[0]"
                :height="board.size_mm[1]"
                :fill="boardFill(board.id)"
                :stroke="boardStroke(board.id)"
                stroke-width="0.6"
                rx="1.2"
              />
              <text
                :x="board.origin_mm[0]"
                :y="svgY(board.origin_mm[1])"
                fill="#d5d8d0"
                font-size="3.2"
                text-anchor="middle"
              >
                {{ board.name }}
              </text>
              <rect
                v-for="slot in board.slots"
                :key="slot.port_id"
                :x="slot.x_mm - slot.size_mm[0] / 2"
                :y="svgY(slot.y_mm + slot.size_mm[1] / 2)"
                :width="slot.size_mm[0]"
                :height="slot.size_mm[1]"
                :fill="slot.side === 'bottom' ? '#8a7340' : '#d7c07a'"
                stroke="#f3e6b8"
                stroke-width="0.25"
                rx="0.4"
              />
            </g>
          </g>
          <g v-for="board in scene?.modules ?? []" :key="`label-${board.id}`">
            <text
              v-for="slot in board.slots"
              :key="slot.port_id"
              :x="slot.label_x_mm"
              :y="svgY(slot.label_y_mm)"
              :text-anchor="slot.label_anchor"
              fill="#e4eadc"
              font-size="2.3"
            >
              <tspan
                v-for="(line, index) in slotLines(board.id, slot)"
                :key="`${slot.port_id}-${index}`"
                :x="slot.label_x_mm"
                :dy="index === 0 ? 0 : slotLineDy(slot)"
              >
                {{ line }}
              </tspan>
            </text>
          </g>
          <g v-for="wire in scene?.wires ?? []" :key="`wire-${wire.id}`">
            <polyline
              :data-wire="wire.id"
              :points="wirePath(wire)"
              fill="none"
              :stroke="wireStroke(wire.id, wire.kind)"
              stroke-width="1.2"
            />
          </g>
        </svg>
        <canvas v-else ref="circuitCanvas" />
        <div v-if="scene && scene.board_models !== 'loaded'" class="banner">
          {{ t("boardModels") }}
        </div>
      </div>
      <div class="ssh" data-ssh>
        {{ t("ssh") }} {{ snap?.ssh ?? t("emptyValue") }}
        · {{ t("guestBoard") }} {{ guestLabel }}
      </div>
      <div
        ref="serialPane"
        class="serial"
        :class="{ live: serialLive }"
        :aria-label="t('serialConsole')"
        @click="serialTerm?.focus()"
      >
        <div ref="serialTermHost" class="serial-term" />
        <div v-if="serialPlaceholder" class="serial-placeholder">{{ serialPlaceholder }}</div>
      </div>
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
          <g v-if="headMark" data-head>
            <polyline
              :points="`${headMark.from.x},${headMark.from.y} ${headMark.to.x},${headMark.to.y}`"
              fill="none"
              stroke="#d5dbe6"
              stroke-width="3"
              stroke-linecap="round"
            />
          </g>
          <g v-if="cameraMark" data-camera>
            <rect
              :x="cameraMark.origin.x - 5"
              :y="cameraMark.origin.y - 3"
              width="10"
              height="6"
              fill="#7eb6ff"
            />
            <polyline
              :points="`${cameraMark.origin.x},${cameraMark.origin.y} ${cameraMark.tip.x},${cameraMark.tip.y}`"
              fill="none"
              stroke="#7eb6ff"
              stroke-width="2"
            />
            <text :x="cameraMark.origin.x + 7" :y="cameraMark.origin.y + 12" fill="#7eb6ff" font-size="11">
              {{ t("camera") }}
            </text>
          </g>
          <g v-if="imuMark" data-imu>
            <circle :cx="imuMark.origin.x" :cy="imuMark.origin.y" r="4.5" fill="#f0c14a" />
            <polyline
              :points="`${imuMark.origin.x},${imuMark.origin.y} ${imuMark.x.x},${imuMark.x.y}`"
              fill="none"
              stroke="#ff5a5a"
              stroke-width="2"
            />
            <polyline
              :points="`${imuMark.origin.x},${imuMark.origin.y} ${imuMark.y.x},${imuMark.y.y}`"
              fill="none"
              stroke="#4ad07a"
              stroke-width="2"
            />
            <polyline
              :points="`${imuMark.origin.x},${imuMark.origin.y} ${imuMark.z.x},${imuMark.z.y}`"
              fill="none"
              stroke="#4aa3df"
              stroke-width="2"
            />
            <text :x="imuMark.origin.x + 7" :y="imuMark.origin.y - 6" fill="#f0c14a" font-size="11">
              {{ t("imu") }}
            </text>
          </g>
        </svg>
        <canvas v-else ref="motionCanvas" />
        <div v-if="scene?.mesh_status !== 'loaded'" class="banner">
          {{ t("skeleton") }}
        </div>
      </div>
      <div class="gamepad">
        <strong>{{ t("gamepad") }}</strong>
        <p>{{ gamepadStatus }}</p>
        <p>{{ t("gamepadHelp") }}</p>
      </div>
      <div class="depth" data-depth-panel>
        <strong>{{ t("depth") }}</strong>
        <p>{{ cameraPanelStatus() }} {{ depthStatus }}</p>
        <canvas ref="depthCanvas" data-depth />
        <p v-if="depthStatus && depthStatus !== 'online'">{{ t("depthEmpty") }}</p>
      </div>
      <div class="imu" data-imu-panel>
        <strong>{{ t("imu") }}</strong>
        <p>{{ t("imuGyro") }} {{ formatVec(snap?.imu?.gyro, 3) }}</p>
        <p>{{ t("imuAccel") }} {{ formatVec(snap?.imu?.accel, 3) }}</p>
        <p>{{ t("imuQuat") }} {{ formatVec(snap?.imu?.quat, 3) }}</p>
      </div>
      <div class="motors">
        <strong>{{ t("motors") }}</strong>
        <table>
          <thead>
            <tr>
              <th>{{ t("joint") }}</th>
              <th>{{ t("canBus") }}</th>
              <th>{{ t("canId") }}</th>
              <th>{{ t("masterId") }}</th>
              <th>{{ t("position") }}</th>
              <th>{{ t("velocity") }}</th>
              <th>{{ t("torque") }}</th>
              <th>{{ t("owner") }}</th>
              <th>{{ t("winding") }}</th>
            </tr>
          </thead>
          <tbody>
            <tr v-for="motor in motorRows" :key="motor.name">
              <td>{{ motor.name }}</td>
              <td>{{ motor.can }}</td>
              <td>{{ motor.can_id }}</td>
              <td>{{ motor.master_id }}</td>
              <td>{{ motor.position }}</td>
              <td>{{ motor.velocity }}</td>
              <td>{{ motor.torque }}</td>
              <td>{{ motor.owner }}</td>
              <td>{{ motor.winding }}</td>
            </tr>
          </tbody>
        </table>
      </div>
    </section>
  </main>
</template>
