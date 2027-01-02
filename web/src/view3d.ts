import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";
import { guestKey, t } from "./i18n";
import { fitBoard, readBoard } from "./step";
import type { BodyPose, MeshView, ModuleView, Scene, Snapshot } from "./types";

interface View {
  update(scene: Scene, snap: Snapshot): void;
  dispose(): void;
}

function renderer(canvas: HTMLCanvasElement, color: number): THREE.WebGLRenderer {
  const gl = new THREE.WebGLRenderer({ canvas, antialias: true });
  gl.setPixelRatio(window.devicePixelRatio);
  gl.setClearColor(color);
  return gl;
}

function addBoardBox(root: THREE.Group, board: ModuleView) {
  const size = board.size_mm.map((mm) => mm / 1000) as [number, number, number];
  const color = board.id === "battery" ? 0x6b5a3d : 0x141612;
  const mesh = new THREE.Mesh(
    new THREE.BoxGeometry(size[0], size[1], size[2]),
    new THREE.MeshStandardMaterial({ color, roughness: 0.72, metalness: 0.08 }),
  );
  mesh.position.set(board.origin_m[0], board.origin_m[1], size[2] / 2);
  mesh.name = `box:${board.id}`;
  root.add(mesh);
}

function dropCoveredPins(root: THREE.Group, board: ModuleView) {
  board.slots.forEach((slot) => {
    if (!slot.in_step) return;
    const pin = root.getObjectByName(`${board.id}:${slot.port_id}`);
    if (!pin) return;
    root.remove(pin);
    const mesh = pin as THREE.Mesh;
    mesh.geometry?.dispose();
    const material = mesh.material;
    if (Array.isArray(material)) material.forEach((item) => item.dispose());
    else material?.dispose();
  });
}

function loadBoardModel(
  root: THREE.Group,
  board: ModuleView,
  url: string,
  canvas: HTMLCanvasElement,
  ticket: number,
  current: () => number,
) {
  void fetch(url)
    .then((response) => (response.ok ? response.arrayBuffer() : Promise.reject(response.status)))
    .then((buffer) => readBoard(buffer))
    .then((group) => {
      if (!group || current() !== ticket) return;
      fitBoard(group, board);
      group.name = `model:${board.id}`;
      const box = root.getObjectByName(`box:${board.id}`);
      if (box) root.remove(box);
      root.add(group);
      dropCoveredPins(root, board);
      const fitted = new THREE.Box3().setFromObject(group).getSize(new THREE.Vector3());
      canvas.dataset[`${board.id}Size`] = [fitted.x, fitted.y, fitted.z]
        .map((value) => value.toFixed(4))
        .join(",");
      const names = root.children
        .flatMap((child) => (child.name.startsWith("model:") ? [child.name.slice(6)] : []))
        .sort();
      canvas.dataset.boardModels = names.join(",");
    })
    .catch(() => undefined);
}

function guestSprite(text: string): THREE.Sprite {
  const canvas = document.createElement("canvas");
  const font = "44px sans-serif";
  const measure = canvas.getContext("2d");
  if (measure) measure.font = font;
  const textWidth = measure?.measureText(text).width ?? 480;
  canvas.width = Math.max(512, Math.ceil(textWidth) + 48);
  canvas.height = 128;
  const ctx = canvas.getContext("2d");
  if (ctx) {
    ctx.fillStyle = "rgba(12, 16, 24, 0.88)";
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = "#e7ecf3";
    ctx.font = font;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(text, canvas.width / 2, canvas.height / 2);
  }
  const material = new THREE.SpriteMaterial({
    map: new THREE.CanvasTexture(canvas),
    transparent: true,
  });
  const sprite = new THREE.Sprite(material);
  sprite.scale.set(0.1 * (canvas.width / 512), 0.026, 1);
  sprite.name = "guest-label";
  return sprite;
}

function portSprite(text: string, name: string): THREE.Sprite {
  const sprite = guestSprite(text);
  sprite.name = name;
  sprite.scale.set(0.08 * Math.max(text.length, 6) / 8, 0.02, 1);
  return sprite;
}

function fit(renderer: THREE.WebGLRenderer, camera: THREE.PerspectiveCamera) {
  const canvas = renderer.domElement;
  const width = canvas.clientWidth || 640;
  const height = canvas.clientHeight || 480;
  const ratio = renderer.getPixelRatio();
  const bufferWidth = Math.floor(width * ratio);
  const bufferHeight = Math.floor(height * ratio);
  if (canvas.width === bufferWidth && canvas.height === bufferHeight) return;
  renderer.setSize(width, height, false);
  camera.aspect = width / height;
  camera.updateProjectionMatrix();
}

export function mountCircuit(canvas: HTMLCanvasElement): View {
  const gl = renderer(canvas, 0x10141c);
  const scene3 = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(42, 1, 0.01, 100);
  camera.up.set(0, 0, 1);
  camera.position.set(0.4, -0.2, 0.45);
  const controls = new OrbitControls(camera, canvas);
  controls.target.set(0.15, 0, 0.02);
  const sky = new THREE.HemisphereLight(0xf3f0e8, 0x2a2e28, 0.95);
  sky.position.set(0, 0, 1);
  const key = new THREE.DirectionalLight(0xfff6ea, 1.15);
  key.position.set(0.6, -0.8, 1.4);
  const fill = new THREE.DirectionalLight(0xd5e2f2, 0.42);
  fill.position.set(-0.9, 0.55, 0.7);
  scene3.add(sky, key, fill);
  const root = new THREE.Group();
  scene3.add(root);
  let built = "";
  let guestText = "";
  let imuUsbText = "";
  let cameraUsbText = "";
  let generation = 0;

  const update = (scene: Scene, snap: Snapshot) => {
    fit(gl, camera);
    const key = scene.modules.map((item) => `${item.id}:${item.model_url ?? ""}`).join(",");
    if (key !== built) {
      root.clear();
      built = key;
      generation += 1;
      const ticket = generation;
      delete canvas.dataset.boardModels;
      scene.modules.forEach((board) => {
        addBoardBox(root, board);
        if (board.model_url) {
          loadBoardModel(root, board, board.model_url, canvas, ticket, () => generation);
        }
        board.slots.forEach((slot) => {
          const depth = 0.003;
          const pin = new THREE.Mesh(
            new THREE.BoxGeometry(
              Math.max(slot.size_mm[0], 1.5) / 1000,
              Math.max(slot.size_mm[1], 1.5) / 1000,
              depth,
            ),
            new THREE.MeshStandardMaterial({
              color: slot.side === "bottom" ? 0x8a7340 : 0xd7c07a,
              metalness: 0.55,
              roughness: 0.35,
            }),
          );
          const face = slot.z_mm / 1000;
          pin.position.set(
            board.origin_m[0] + (slot.x_mm - board.origin_mm[0]) / 1000,
            board.origin_m[1] + (slot.y_mm - board.origin_mm[1]) / 1000,
            face + (slot.side === "bottom" ? -depth / 2 : depth / 2),
          );
          pin.name = `${board.id}:${slot.port_id}`;
          root.add(pin);
        });
      });
      scene.wires.forEach((wire) => {
        const path = wire.path_m?.length ? wire.path_m : [wire.from_m, wire.to_m];
        const geometry = new THREE.BufferGeometry().setFromPoints(
          path.map((point) => new THREE.Vector3(...point)),
        );
        const line = new THREE.Line(
          geometry,
          new THREE.LineBasicMaterial({ color: wire.kind === "data" ? 0x7eb6ff : 0xf0c14a }),
        );
        line.name = `wire:${wire.id}`;
        line.userData.kind = wire.kind;
        root.add(line);
      });
      const path = scene.wires.flatMap((wire) => wire.path_m ?? []);
      const left = Math.min(
        ...scene.modules.map((board) => board.origin_m[0] - board.size_mm[0] / 2000),
        ...path.map((point) => point[0]),
      );
      const right = Math.max(
        ...scene.modules.map((board) => board.origin_m[0] + board.size_mm[0] / 2000),
        ...path.map((point) => point[0]),
      );
      const depth = Math.max(
        ...scene.modules.map((board) => board.size_mm[1] / 1000),
        ...path.map((point) => Math.abs(point[1]) * 2),
      );
      const cx = (left + right) / 2;
      const aspect = Math.max(camera.aspect, 0.4);
      const half = Math.tan((camera.fov * Math.PI) / 360);
      const dist = Math.max((right - left) / (2 * half * aspect), depth / (2 * half)) * 1.35;
      controls.target.set(cx, 0, 0.02);
      camera.position.set(cx, -dist * 0.18, dist * 1.12);
      camera.lookAt(cx, 0, 0.02);
    }
    const compute = scene.modules.find((board) => board.id === "rdk_x5") ?? scene.modules[0];
    if (compute) placeGuestLabel(root, compute, snap, () => guestText, (text) => {
      guestText = text;
    });
    placeImuUsbLabel(root, scene, snap, () => imuUsbText, (text) => {
      imuUsbText = text;
    }, canvas);
    placeCameraUsbLabel(root, scene, snap, () => cameraUsbText, (text) => {
      cameraUsbText = text;
    }, canvas);
    snap.wires.forEach((wire) => {
      const line = root.getObjectByName(`wire:${wire.id}`) as THREE.Line | undefined;
      if (!line || line.userData.kind === "data") return;
      const material = line.material as THREE.LineBasicMaterial;
      const current = wire.current_a ?? 0;
      material.color.set(current === 0 ? 0x888888 : 0xf0c14a);
    });
    controls.update();
    gl.render(scene3, camera);
  };

  return {
    update,
    dispose() {
      gl.dispose();
    },
  };
}

function placeGuestLabel(
  root: THREE.Group,
  board: ModuleView,
  snap: Snapshot,
  current: () => string,
  setCurrent: (text: string) => void,
) {
  const text = `RDK X5 · ${t(guestKey(snap.guest))}`;
  if (text === current() && root.getObjectByName("guest-label")) return;
  setCurrent(text);
  const previous = root.getObjectByName("guest-label");
  if (previous) root.remove(previous);
  const sprite = guestSprite(text);
  sprite.position.set(board.origin_m[0], board.origin_m[1], board.size_mm[2] / 1000 + 0.025);
  root.add(sprite);
}

function imuUsbCaption(snap: Snapshot): string {
  const status = snap.imu?.status === "unpowered" ? t("imuUnpowered") : t("imuConnected");
  const port = snap.imu?.usb ?? "usb3_2";
  return `${port.replace("_", " ").toUpperCase()} ${status}`;
}

function cameraUsbCaption(snap: Snapshot): string {
  const status = snap.camera?.status ?? "disconnected";
  const label =
    status === "unpowered"
      ? t("cameraUnpowered")
      : status === "unavailable"
        ? t("cameraUnavailable")
        : status === "disconnected"
          ? t("cameraDisconnected")
          : t("cameraOnline");
  const port = snap.camera?.usb ?? "usb3_3";
  return `${port.replace("_", " ").toUpperCase()} ${label}`;
}

function placeCameraUsbLabel(
  root: THREE.Group,
  scene: Scene,
  snap: Snapshot,
  current: () => string,
  setCurrent: (text: string) => void,
  canvas: HTMLCanvasElement,
) {
  const usb = snap.camera?.usb ?? "usb3_3";
  const board = scene.modules.find((item) => item.slots.some((slot) => slot.port_id === usb));
  const slot = board?.slots.find((item) => item.port_id === usb);
  const text = cameraUsbCaption(snap);
  canvas.dataset.cameraUsb = snap.camera?.status ?? "disconnected";
  if (!board || !slot) return;
  if (text === current() && root.getObjectByName("camera-usb-label")) return;
  setCurrent(text);
  const previous = root.getObjectByName("camera-usb-label");
  if (previous) root.remove(previous);
  const sprite = portSprite(text, "camera-usb-label");
  const material = sprite.material;
  material.depthTest = false;
  sprite.renderOrder = 4;
  sprite.position.set(
    board.origin_m[0] + (slot.x_mm - board.origin_mm[0]) / 1000 + 0.09,
    board.origin_m[1] + (slot.y_mm - board.origin_mm[1]) / 1000 + 0.018,
    slot.z_mm / 1000 + 0.004,
  );
  root.add(sprite);
}

function placeImuUsbLabel(
  root: THREE.Group,
  scene: Scene,
  snap: Snapshot,
  current: () => string,
  setCurrent: (text: string) => void,
  canvas: HTMLCanvasElement,
) {
  const usb = snap.imu?.usb ?? "usb3_2";
  const board = scene.modules.find((item) => item.slots.some((slot) => slot.port_id === usb));
  const slot = board?.slots.find((item) => item.port_id === usb);
  const text = imuUsbCaption(snap);
  canvas.dataset.imuUsb = snap.imu?.status ?? "connected";
  if (!board || !slot) return;
  if (text === current() && root.getObjectByName("imu-usb-label")) return;
  setCurrent(text);
  const previous = root.getObjectByName("imu-usb-label");
  if (previous) root.remove(previous);
  const sprite = portSprite(text, "imu-usb-label");
  const material = sprite.material;
  material.depthTest = false;
  sprite.renderOrder = 4;
  sprite.position.set(
    board.origin_m[0] + (slot.x_mm - board.origin_mm[0]) / 1000 + 0.09,
    board.origin_m[1] + (slot.y_mm - board.origin_mm[1]) / 1000,
    slot.z_mm / 1000 + 0.004,
  );
  root.add(sprite);
}

function up(point: [number, number, number]): THREE.Vector3 {
  return new THREE.Vector3(point[0], point[2], -point[1]);
}

function mul3(left: number[][], right: number[][]): number[][] {
  return [0, 1, 2].map((row) =>
    [0, 1, 2].map(
      (col) =>
        left[row][0] * right[0][col] + left[row][1] * right[1][col] + left[row][2] * right[2][col],
    ),
  );
}

// MJCF is Z-up. Three.js is Y-up: (x, y, z) -> (x, z, -y).
function bodyMatrix(pose: BodyPose): THREE.Matrix4 {
  const r = pose.rotation;
  const rotation = [
    [r[0] ?? 1, r[1] ?? 0, r[2] ?? 0],
    [r[3] ?? 0, r[4] ?? 1, r[5] ?? 0],
    [r[6] ?? 0, r[7] ?? 0, r[8] ?? 1],
  ];
  const change = [
    [1, 0, 0],
    [0, 0, 1],
    [0, -1, 0],
  ];
  const changeT = [
    [1, 0, 0],
    [0, 0, -1],
    [0, 1, 0],
  ];
  const turned = mul3(change, mul3(rotation, changeT));
  const position = up(pose.position);
  const matrix = new THREE.Matrix4();
  matrix.set(
    turned[0][0],
    turned[0][1],
    turned[0][2],
    position.x,
    turned[1][0],
    turned[1][1],
    turned[1][2],
    position.y,
    turned[2][0],
    turned[2][1],
    turned[2][2],
    position.z,
    0,
    0,
    0,
    1,
  );
  return matrix;
}

export function mountMotion(canvas: HTMLCanvasElement): View {
  const gl = renderer(canvas, 0x141820);
  const scene3 = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 50);
  camera.position.set(1.35, 1.05, 1.55);
  const controls = new OrbitControls(camera, canvas);
  controls.target.set(0, 0.72, 0);
  scene3.add(new THREE.AmbientLight(0xffffff, 0.7));
  const sun = new THREE.DirectionalLight(0xffffff, 1.1);
  sun.position.set(2, -1, 3);
  scene3.add(sun);
  const ground = new THREE.Mesh(
    new THREE.CircleGeometry(1.2, 40),
    new THREE.MeshStandardMaterial({ color: 0x2a313c }),
  );
  ground.rotation.x = -Math.PI / 2;
  scene3.add(ground);
  const sticks = new THREE.Group();
  const meshes = new THREE.Group();
  const leds = new THREE.Group();
  const imu = new THREE.Group();
  imu.name = "imu-mark";
  const cameraMark = new THREE.Group();
  cameraMark.name = "camera-mark";
  scene3.add(sticks, meshes, leds, imu, cameraMark);
  const loader = new STLLoader();
  let meshKey = "";
  let meshReady = false;
  let framed = false;

  const frameMeshes = () => {
    fit(gl, camera);
    meshes.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(meshes);
    if (box.isEmpty()) return;
    const sphere = box.getBoundingSphere(new THREE.Sphere());
    const vertical = (camera.fov * Math.PI) / 180;
    const horizontal = 2 * Math.atan(Math.tan(vertical / 2) * camera.aspect);
    const distance = (sphere.radius / Math.sin(Math.min(vertical, horizontal) / 2)) * 1.7;
    const offset = new THREE.Vector3(0.55, 0.22, 0.8).normalize().multiplyScalar(distance);
    controls.target.copy(sphere.center);
    camera.position.copy(sphere.center).add(offset);
    framed = true;
  };

  const loadMeshes = (scene: Scene) => {
    const key = scene.meshes.map((item) => item.url).join("\n");
    if (key === meshKey) return;
    meshKey = key;
    meshReady = false;
    framed = false;
    meshes.clear();
    let pending = scene.meshes.length;
    scene.meshes.forEach((item) => {
      const done = () => {
        pending -= 1;
        if (pending === 0 && meshes.children.length > 0) meshReady = true;
      };
      if ((item.kind ?? "stl") === "step") {
        void fetch(item.url)
          .then((response) => (response.ok ? response.arrayBuffer() : Promise.reject(response.status)))
          .then((buffer) => readBoard(buffer))
          .then((group) => {
            if (!group || key !== meshKey) return;
            placeOverlay(group, item);
            meshes.add(group);
            done();
          })
          .catch(done);
        return;
      }
      loader.load(
        item.url,
        (geometry) => {
          if (key !== meshKey) {
            geometry.dispose();
            return;
          }
          geometry.rotateX(-Math.PI / 2);
          geometry.computeVertexNormals();
          const scale = item.scale ?? 1;
          if (scale !== 1) geometry.scale(scale, scale, scale);
          const part = new THREE.Mesh(
            geometry,
            new THREE.MeshStandardMaterial({ color: 0xc5c9ce, metalness: 0.15, roughness: 0.55 }),
          );
          part.name = item.body;
          part.matrixAutoUpdate = false;
          meshes.add(part);
          done();
        },
        undefined,
        done,
      );
    });
  };

  const ledName = (err: number) => {
    if (err >= 8) return "red-blink";
    if (err === 1) return "green";
    return "red";
  };

  const drawLeds = (scene: Scene, snap: Snapshot) => {
    const motors = scene.motors;
    while (leds.children.length < motors.length) {
      const lamp = new THREE.Mesh(
        new THREE.SphereGeometry(0.012, 10, 10),
        new THREE.MeshBasicMaterial({ color: 0xff3b30, depthTest: false }),
      );
      lamp.renderOrder = 2;
      leds.add(lamp);
    }
    const blinkOn = Math.floor(snap.t * 4) % 2 === 0;
    const states: string[] = [];
    motors.forEach((motor, index) => {
      const lamp = leds.children[index] as THREE.Mesh;
      const joint = snap.joints.find((item) => item.name === motor.name);
      const err = joint?.err ?? 0;
      const state = ledName(err);
      states.push(state);
      const pose = snap.bodies.find((body) => body.joint === motor.name);
      if (pose) {
        lamp.position.copy(up(pose.position));
        lamp.visible = state !== "red-blink" || blinkOn;
      } else {
        lamp.visible = false;
      }
      const material = lamp.material as THREE.MeshBasicMaterial;
      material.color.set(state === "green" ? 0x34c759 : 0xff3b30);
    });
    canvas.dataset.motorLeds = states.join(",");
  };

  const drawSticks = (snap: Snapshot) => {
    sticks.clear();
    snap.links.forEach((link) => {
      const start = up(link.from);
      const end = up(link.to);
      const geometry = new THREE.BufferGeometry().setFromPoints([start, end]);
      const owner = snap.joints.find((joint) => link.name.includes(joint.name.replace("_joint", "")))?.owner;
      const color = owner === "board" ? 0x7dcea0 : 0xd5dbe6;
      sticks.add(new THREE.Line(geometry, new THREE.LineBasicMaterial({ color })));
      const joint = new THREE.Mesh(
        new THREE.SphereGeometry(0.015, 10, 10),
        new THREE.MeshStandardMaterial({ color: 0x4aa3df }),
      );
      joint.position.copy(start);
      sticks.add(joint);
    });
  };

  const update = (scene: Scene, snap: Snapshot) => {
    const useMeshes = scene.mesh_status === "loaded" && scene.meshes.length > 0;
    if (useMeshes) {
      loadMeshes(scene);
      sticks.clear();
      snap.bodies.forEach((pose) => {
        const part = meshes.getObjectByName(pose.name);
        if (!part) return;
        part.matrix.copy(bodyMatrix(pose));
        part.matrixWorldNeedsUpdate = true;
      });
      if (!framed && meshReady) frameMeshes();
    } else {
      meshKey = "";
      meshReady = false;
      framed = false;
      meshes.clear();
      drawSticks(snap);
    }
    if (useMeshes && !meshReady) drawSticks(snap);
    drawLeds(scene, snap);
    drawImu(imu, snap, canvas);
    drawCamera(cameraMark, snap, canvas);
    canvas.dataset.head = snap.bodies.some((body) => body.name === "head_link") ? "1" : "0";
    fit(gl, camera);
    controls.update();
    gl.render(scene3, camera);
  };

  return {
    update,
    dispose() {
      meshes.traverse((object) => {
        const mesh = object as THREE.Mesh;
        mesh.geometry?.dispose();
        const material = mesh.material;
        if (Array.isArray(material)) material.forEach((item) => item.dispose());
        else material?.dispose();
      });
      leds.traverse((object) => {
        const mesh = object as THREE.Mesh;
        mesh.geometry?.dispose();
        const material = mesh.material;
        if (Array.isArray(material)) material.forEach((item) => item.dispose());
        else material?.dispose();
      });
      imu.traverse((object) => {
        const mesh = object as THREE.Mesh;
        mesh.geometry?.dispose();
        const material = mesh.material;
        if (Array.isArray(material)) material.forEach((item) => item.dispose());
        else material?.dispose();
      });
      cameraMark.traverse((object) => {
        const mesh = object as THREE.Mesh;
        mesh.geometry?.dispose();
        const material = mesh.material;
        if (Array.isArray(material)) material.forEach((item) => item.dispose());
        else material?.dispose();
      });
      gl.dispose();
    },
  };
}

function placeOverlay(group: THREE.Group, item: MeshView) {
  group.name = item.body;
  const scale = item.scale ?? 1;
  group.traverse((object) => {
    const mesh = object as THREE.Mesh;
    if (!mesh.isMesh) return;
    mesh.geometry.rotateX(-Math.PI / 2);
    if (scale !== 1) mesh.geometry.scale(scale, scale, scale);
  });
  group.matrixAutoUpdate = false;
}

function drawCamera(group: THREE.Group, snap: Snapshot, canvas: HTMLCanvasElement) {
  const sample = snap.camera;
  canvas.dataset.cameraMark = sample ? "1" : "0";
  if (!sample) {
    group.clear();
    return;
  }
  if (group.children.length === 0) {
    const size = sample.size_mm ?? [90, 25, 25];
    const box = new THREE.Mesh(
      new THREE.BoxGeometry(size[0] / 1000, size[2] / 1000, size[1] / 1000),
      new THREE.MeshStandardMaterial({ color: 0x2b4c7e, metalness: 0.2, roughness: 0.4 }),
    );
    box.name = "d435i-body";
    group.add(box);
    const frustum = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 0, -0.08)]),
      new THREE.LineBasicMaterial({ color: 0x7eb6ff }),
    );
    frustum.name = "d435i-frustum";
    group.add(frustum);
  }
  const pose = snap.bodies.find((body) => body.name === "d435i_link");
  const matrix = pose
    ? bodyMatrix(pose)
    : bodyMatrix({
        name: "d435i_link",
        position: sample.position,
        rotation: sample.rotation,
      });
  group.matrix.copy(matrix);
  group.matrixAutoUpdate = false;
  group.matrixWorldNeedsUpdate = true;
}

function drawImu(group: THREE.Group, snap: Snapshot, canvas: HTMLCanvasElement) {
  const sample = snap.imu;
  canvas.dataset.imuMark = sample ? "1" : "0";
  if (!sample) {
    group.clear();
    return;
  }
  if (group.children.length === 0) {
    const mark = new THREE.Mesh(
      new THREE.SphereGeometry(0.018, 12, 12),
      new THREE.MeshBasicMaterial({ color: 0xf0c14a, depthTest: false }),
    );
    mark.name = "imu-body";
    mark.renderOrder = 3;
    group.add(mark);
    const axes: Array<[number, number]> = [
      [0xff5a5a, 0],
      [0x4ad07a, 1],
      [0x4aa3df, 2],
    ];
    axes.forEach(([color, index]) => {
      const geometry = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(),
        new THREE.Vector3(),
      ]);
      const line = new THREE.Line(geometry, new THREE.LineBasicMaterial({ color, depthTest: false }));
      line.name = `imu-axis-${index}`;
      line.renderOrder = 3;
      group.add(line);
    });
  }
  const origin = up(sample.position);
  const body = group.getObjectByName("imu-body");
  if (body) body.position.copy(origin);
  for (let column = 0; column < 3; column += 1) {
    const line = group.getObjectByName(`imu-axis-${column}`) as THREE.Line | undefined;
    if (!line) continue;
    const tip = up([
      sample.position[0] + (sample.rotation[column] ?? 0) * 0.07,
      sample.position[1] + (sample.rotation[3 + column] ?? 0) * 0.07,
      sample.position[2] + (sample.rotation[6 + column] ?? 0) * 0.07,
    ]);
    const positions = line.geometry.getAttribute("position") as THREE.BufferAttribute;
    positions.setXYZ(0, origin.x, origin.y, origin.z);
    positions.setXYZ(1, tip.x, tip.y, tip.z);
    positions.needsUpdate = true;
  }
}
