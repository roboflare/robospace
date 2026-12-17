import * as THREE from "three";
import type { ModuleView } from "./types";

interface FaceColor {
  first: number;
  last: number;
  color?: number[] | null;
}

interface StepMesh {
  color?: number[] | null;
  brep_faces?: FaceColor[];
  attributes: {
    position: { array: number[] };
    normal?: { array: number[] };
  };
  index: { array: number[] };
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

export async function readBoard(bytes: ArrayBuffer): Promise<THREE.Group | null> {
  const meshes = await parseStep(bytes);
  if (meshes.length === 0) return null;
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
    group.add(
      new THREE.Mesh(
        geometry,
        new THREE.MeshStandardMaterial({
          color: colored ? 0xffffff : new THREE.Color(fallback[0], fallback[1], fallback[2]),
          vertexColors: colored,
          metalness: 0.2,
          roughness: 0.55,
          side: THREE.DoubleSide,
        }),
      ),
    );
  }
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
  const box = new THREE.Box3().setFromObject(group);
  const size = box.getSize(new THREE.Vector3());
  const published = board.id === "rdk_x5" ? 85 : 100;
  const longest = Math.max(size.x, size.y, 1e-6);
  const scale = longest < 1 ? published / 1000 / longest : published / longest / 1000;
  group.scale.setScalar(scale);
  group.position.set(
    board.origin_m[0] - ((box.min.x + box.max.x) / 2) * scale,
    board.origin_m[1] - ((box.min.y + box.max.y) / 2) * scale,
    -box.min.z * scale,
  );
}
