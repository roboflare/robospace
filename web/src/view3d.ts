import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { guestLabel, type ModuleView, type Scene, type Snapshot } from "./types";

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

function guestSprite(text: string): THREE.Sprite {
  const canvas = document.createElement("canvas");
  canvas.width = 512;
  canvas.height = 128;
  const ctx = canvas.getContext("2d");
  if (ctx) {
    ctx.fillStyle = "rgba(12, 16, 24, 0.88)";
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = "#e7ecf3";
    ctx.font = "44px sans-serif";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(text, canvas.width / 2, canvas.height / 2);
  }
  const material = new THREE.SpriteMaterial({
    map: new THREE.CanvasTexture(canvas),
    transparent: true,
  });
  const sprite = new THREE.Sprite(material);
  sprite.scale.set(0.1, 0.026, 1);
  sprite.name = "guest-label";
  return sprite;
}

function fit(renderer: THREE.WebGLRenderer, camera: THREE.PerspectiveCamera) {
  const canvas = renderer.domElement;
  const width = canvas.clientWidth || 640;
  const height = canvas.clientHeight || 480;
  if (canvas.width !== width || canvas.height !== height) {
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
  }
}

export function mountCircuit(canvas: HTMLCanvasElement): View {
  const gl = renderer(canvas, 0x10141c);
  const scene3 = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(45, 1, 0.01, 100);
  camera.position.set(0.4, -0.45, 0.35);
  const controls = new OrbitControls(camera, canvas);
  controls.target.set(0.15, 0, 0.02);
  const light = new THREE.DirectionalLight(0xffffff, 1.2);
  light.position.set(1, -1, 2);
  scene3.add(light, new THREE.AmbientLight(0xffffff, 0.45));
  const root = new THREE.Group();
  scene3.add(root);
  let built = "";
  let guestText = "";

  const update = (scene: Scene, snap: Snapshot) => {
    const key = scene.modules.map((item) => item.id).join(",");
    if (key !== built) {
      root.clear();
      built = key;
      scene.modules.forEach((board) => {
        const size = board.size_mm.map((mm) => mm / 1000) as [number, number, number];
        const color =
          board.id === "rdk_x5" ? 0x3d6b4f : board.id === "battery" ? 0x6b5a3d : 0x3a4f73;
        const mesh = new THREE.Mesh(
          new THREE.BoxGeometry(size[0], size[1], size[2]),
          new THREE.MeshStandardMaterial({ color }),
        );
        mesh.position.set(board.origin_m[0], board.origin_m[1], size[2] / 2);
        root.add(mesh);
        board.slots.forEach((slot) => {
          const pin = new THREE.Mesh(
            new THREE.BoxGeometry(0.008, 0.008, 0.004),
            new THREE.MeshStandardMaterial({ color: 0xd7c07a }),
          );
          pin.position.set(
            board.origin_m[0] + (slot.x_mm - board.origin_mm[0]) / 1000,
            board.origin_m[1] + (slot.y_mm - board.origin_mm[1]) / 1000,
            size[2],
          );
          pin.name = `${board.id}:${slot.port_id}`;
          root.add(pin);
        });
      });
      scene.wires.forEach((wire) => {
        const geometry = new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(...wire.from_m),
          new THREE.Vector3(...wire.to_m),
        ]);
        const line = new THREE.Line(
          geometry,
          new THREE.LineBasicMaterial({ color: wire.kind === "data" ? 0x7eb6ff : 0xf0c14a }),
        );
        line.name = `wire:${wire.id}`;
        line.userData.kind = wire.kind;
        root.add(line);
      });
      const xs = scene.modules.map((board) => board.origin_m[0]);
      const cx = (Math.min(...xs) + Math.max(...xs)) / 2;
      const span = Math.max(0.24, Math.max(...xs) - Math.min(...xs) + 0.22);
      controls.target.set(cx, 0, 0.015);
      camera.position.set(cx, -span * 0.95, span * 0.62);
      camera.lookAt(cx, 0, 0.015);
    }
    const compute = scene.modules.find((board) => board.id === "rdk_x5") ?? scene.modules[0];
    if (compute) placeGuestLabel(root, compute, snap, () => guestText, (text) => {
      guestText = text;
    });
    snap.wires.forEach((wire) => {
      const line = root.getObjectByName(`wire:${wire.id}`) as THREE.Line | undefined;
      if (!line || line.userData.kind === "data") return;
      const material = line.material as THREE.LineBasicMaterial;
      const current = wire.current_a ?? 0;
      material.color.set(current === 0 ? 0x888888 : 0xf0c14a);
    });
    fit(gl, camera);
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
  const text = `RDK X5 · ${guestLabel(snap.guest)}`;
  if (text === current() && root.getObjectByName("guest-label")) return;
  setCurrent(text);
  const previous = root.getObjectByName("guest-label");
  if (previous) root.remove(previous);
  const sprite = guestSprite(text);
  sprite.position.set(board.origin_m[0], board.origin_m[1], board.size_mm[2] / 1000 + 0.025);
  root.add(sprite);
}

function up(point: [number, number, number]): THREE.Vector3 {
  return new THREE.Vector3(point[0], point[2], -point[1]);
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
  scene3.add(sticks);

  const update = (_scene: Scene, snap: Snapshot) => {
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
    fit(gl, camera);
    controls.update();
    gl.render(scene3, camera);
  };

  return { update, dispose: () => gl.dispose() };
}
