import * as THREE from "three";
import { mergeGeometries } from "three/examples/jsm/utils/BufferGeometryUtils.js";
import type { ModuleView } from "./types";

interface FaceColor {
  first: number;
  last: number;
  color?: number[] | null;
}

interface StepMesh {
  name?: string;
  color?: number[] | null;
  brep_faces?: FaceColor[];
  attributes: {
    position: { array: number[] };
    normal?: { array: number[] };
  };
  index: { array: number[] };
}

interface OutlineBox {
  min: [number, number, number];
  max: [number, number, number];
}

let worker: Worker | null = null;
const pending: Array<{
  bytes: ArrayBuffer;
  resolve: (meshes: StepMesh[]) => void;
  reject: (error: Error) => void;
}> = [];
let busy = false;

function pump() {
  const next = pending.shift();
  if (!next) {
    busy = false;
    return;
  }
  busy = true;
  worker ??= new Worker(new URL("./stepWorker.ts", import.meta.url), { type: "module" });
  const finish = (event: MessageEvent<{ meshes: StepMesh[]; error?: string }>) => {
    worker?.removeEventListener("message", finish);
    if (event.data.error) next.reject(new Error(event.data.error));
    else next.resolve(event.data.meshes);
    pump();
  };
  worker.addEventListener("message", finish);
  worker.postMessage(next.bytes, [next.bytes]);
}

function parseStep(bytes: ArrayBuffer): Promise<StepMesh[]> {
  return new Promise((resolve, reject) => {
    pending.push({ bytes, resolve, reject });
    if (!busy) pump();
  });
}

function meshBox(mesh: StepMesh): OutlineBox {
  const position = mesh.attributes.position.array;
  const min: [number, number, number] = [Infinity, Infinity, Infinity];
  const max: [number, number, number] = [-Infinity, -Infinity, -Infinity];
  for (let index = 0; index < position.length; index += 3) {
    for (let axis = 0; axis < 3; axis += 1) {
      const value = position[index + axis] ?? 0;
      min[axis] = Math.min(min[axis], value);
      max[axis] = Math.max(max[axis], value);
    }
  }
  return { min, max };
}

function pickOutline(meshes: StepMesh[]): OutlineBox | null {
  if (meshes.length === 0) return null;
  const named = meshes.find((mesh) => mesh.name === "BOARD_OUTLINE");
  if (named) return meshBox(named);
  let best = meshBox(meshes[0]);
  let area = (best.max[0] - best.min[0]) * (best.max[1] - best.min[1]);
  for (const mesh of meshes.slice(1)) {
    const box = meshBox(mesh);
    const next = (box.max[0] - box.min[0]) * (box.max[1] - box.min[1]);
    if (next > area) {
      best = box;
      area = next;
    }
  }
  return best;
}

function colorKey(material: THREE.MeshStandardMaterial): string {
  const color = material.color;
  return `${color.r.toFixed(3)},${color.g.toFixed(3)},${color.b.toFixed(3)}`;
}

function mergeSameColor(group: THREE.Group) {
  const buckets = new Map<string, THREE.Mesh[]>();
  const kept: THREE.Object3D[] = [];
  for (const child of [...group.children]) {
    const mesh = child as THREE.Mesh;
    const material = mesh.material as THREE.MeshStandardMaterial;
    if (!mesh.isMesh || material.vertexColors) {
      kept.push(child);
      continue;
    }
    const key = colorKey(material);
    const list = buckets.get(key) ?? [];
    list.push(mesh);
    buckets.set(key, list);
  }
  group.clear();
  for (const child of kept) group.add(child);
  for (const meshes of buckets.values()) {
    if (meshes.length === 1) {
      group.add(meshes[0]);
      continue;
    }
    const merged = mergeGeometries(
      meshes.map((mesh) => mesh.geometry),
      false,
    );
    if (!merged) {
      meshes.forEach((mesh) => group.add(mesh));
      continue;
    }
    const material = meshes[0].material;
    meshes.forEach((mesh) => mesh.geometry.dispose());
    group.add(new THREE.Mesh(merged, material));
  }
}

export async function readBoard(bytes: ArrayBuffer): Promise<THREE.Group | null> {
  const meshes = await parseStep(bytes);
  if (meshes.length === 0) return null;
  const outline = pickOutline(meshes);
  const group = new THREE.Group();
  for (const mesh of meshes) {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute(
      "position",
      new THREE.Float32BufferAttribute(mesh.attributes.position.array, 3),
    );
    if (mesh.attributes.normal) {
      geometry.setAttribute(
        "normal",
        new THREE.Float32BufferAttribute(mesh.attributes.normal.array, 3),
      );
    } else {
      geometry.computeVertexNormals();
    }
    geometry.setIndex(Array.from(mesh.index.array));
    const colored = paintFaces(geometry, mesh);
    const fallback = mesh.color ?? [0.72, 0.74, 0.7];
    const part = new THREE.Mesh(
      geometry,
      new THREE.MeshStandardMaterial({
        color: colored ? 0xffffff : new THREE.Color(fallback[0], fallback[1], fallback[2]),
        vertexColors: colored,
        metalness: 0.2,
        roughness: 0.55,
        side: THREE.DoubleSide,
      }),
    );
    part.name = mesh.name ?? "";
    group.add(part);
  }
  if (outline) group.userData.outline = outline;
  mergeSameColor(group);
  return group;
}

function paintFaces(geometry: THREE.BufferGeometry, mesh: StepMesh): boolean {
  const faces = mesh.brep_faces ?? [];
  if (!faces.some((face) => face.color && face.color.length >= 3)) return false;
  const index = geometry.getIndex();
  const position = geometry.getAttribute("position");
  if (!index) return false;
  const colors = new Float32Array(position.count * 3);
  const base = mesh.color ?? [0.72, 0.74, 0.7];
  for (let vertex = 0; vertex < position.count; vertex += 1) {
    colors[vertex * 3] = base[0];
    colors[vertex * 3 + 1] = base[1];
    colors[vertex * 3 + 2] = base[2];
  }
  for (const face of faces) {
    if (!face.color || face.color.length < 3) continue;
    for (let triangle = face.first; triangle <= face.last; triangle += 1) {
      for (let corner = 0; corner < 3; corner += 1) {
        const vertex = index.getX(triangle * 3 + corner);
        colors[vertex * 3] = face.color[0];
        colors[vertex * 3 + 1] = face.color[1];
        colors[vertex * 3 + 2] = face.color[2];
      }
    }
  }
  geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  return true;
}

export function fitBoard(group: THREE.Group, board: ModuleView) {
  const stored = group.userData.outline as OutlineBox | undefined;
  const box = stored
    ? new THREE.Box3(new THREE.Vector3(...stored.min), new THREE.Vector3(...stored.max))
    : new THREE.Box3().setFromObject(group);
  const size = box.getSize(new THREE.Vector3());
  const published = board.size_mm[0];
  const width = Math.max(size.x, 1e-6);
  const scale = width < 1 ? published / 1000 / width : published / width / 1000;
  group.scale.setScalar(scale);
  group.position.set(
    board.origin_m[0] - ((box.min.x + box.max.x) / 2) * scale,
    board.origin_m[1] - ((box.min.y + box.max.y) / 2) * scale,
    -box.min.z * scale,
  );
}
