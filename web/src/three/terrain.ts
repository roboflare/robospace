// Terrain rendering.
//
// The server describes the ground (`plane`, `hfield` or `boxes`) and this module
// turns that description into geometry. Nothing here re-derives the physics
// description: if the MJCF changes, the server's parse changes with it.

import * as THREE from 'three';
import { fetchAsset } from '../api/client';
import type { TerrainScene } from '../types';

const GROUND = new THREE.MeshStandardMaterial({ color: 0x18202c, roughness: 0.96, metalness: 0.02 });
const HEIGHTFIELD = new THREE.MeshStandardMaterial({
  color: 0x2b3648,
  roughness: 0.9,
  metalness: 0.04,
  flatShading: false,
});
const STAIR = new THREE.MeshStandardMaterial({ color: 0x8a6a44, roughness: 0.75, metalness: 0.05 });

/** Samples per side of the height-field mesh. */
const FIELD_SEGMENTS = 160;

export async function buildTerrain(desc: TerrainScene): Promise<THREE.Group> {
  const group = new THREE.Group();
  group.name = `terrain:${desc.terrain}`;

  if (desc.kind === 'hfield' && desc.image) {
    group.add(await heightField(desc));
  } else if (desc.kind === 'boxes' && desc.boxes.length > 0) {
    group.add(groundPlane(desc));
    for (const box of desc.boxes) {
      const geometry = new THREE.BoxGeometry(box.size[0] * 2, box.size[1] * 2, box.size[2] * 2);
      const mesh = new THREE.Mesh(geometry, STAIR);
      mesh.position.set(box.position[0], box.position[1], box.position[2]);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      group.add(mesh);
    }
  } else {
    group.add(groundPlane(desc));
  }

  return group;
}

function groundPlane(desc: TerrainScene): THREE.Group {
  const group = new THREE.Group();
  const half = Math.max(desc.size[0], 1);
  // Everything here is built in the simulator's Z-up frame; the viewport
  // wraps it in a group that converts to three.js' Y-up world.
  const plane = new THREE.Mesh(new THREE.PlaneGeometry(half * 2, half * 2), GROUND);
  plane.receiveShadow = true;
  group.add(plane);

  const grid = new THREE.GridHelper(half * 2, Math.round(half * 2), 0x273245, 0x1b2431);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.002;
  group.add(grid);
  return group;
}

async function heightField(desc: TerrainScene): Promise<THREE.Group> {
  const group = new THREE.Group();
  const [radiusX, radiusY, radiusZ, base] = desc.size;
  const image = await loadImage(desc.image ?? '');
  const heights = sampleHeights(image, FIELD_SEGMENTS);
  // MuJoCo puts the bulk of the height field at `base` and lets the pits and
  // peaks deviate around it, which is where the robot actually stands; anchor
  // the mesh the same way so the drawn ground meets the feet.
  const anchor = mode(heights);

  const geometry = new THREE.PlaneGeometry(
    radiusX * 2,
    radiusY * 2,
    FIELD_SEGMENTS - 1,
    FIELD_SEGMENTS - 1,
  );
  const position = geometry.attributes.position;
  const side = FIELD_SEGMENTS;
  for (let row = 0; row < side; row += 1) {
    for (let column = 0; column < side; column += 1) {
      const index = row * side + column;
      // The plane lies in XY, so its local z axis is the elevation.
      position.setZ(index, base + (heights[index] - anchor) * radiusZ);
    }
  }
  position.needsUpdate = true;
  geometry.computeVertexNormals();

  const mesh = new THREE.Mesh(geometry, HEIGHTFIELD);
  mesh.position.set(desc.position[0], desc.position[1], desc.position[2]);
  mesh.receiveShadow = true;
  mesh.castShadow = true;
  group.add(mesh);

  return group;
}

/** Fetch the height map with credentials, then decode it as a texture. */
async function loadImage(url: string): Promise<THREE.Texture> {
  const bytes = await fetchAsset(url);
  const objectUrl = URL.createObjectURL(new Blob([bytes], { type: 'image/png' }));
  try {
    return await new THREE.TextureLoader().loadAsync(objectUrl);
  } finally {
    URL.revokeObjectURL(objectUrl);
  }
}

/** Most common sample, quantised so a noisy map still has a mode. */
function mode(values: Float32Array): number {
  const buckets = new Uint32Array(256);
  for (const value of values) {
    buckets[Math.min(255, Math.max(0, Math.round(value * 255)))] += 1;
  }
  let best = 0;
  for (let index = 1; index < buckets.length; index += 1) {
    if (buckets[index] > buckets[best]) {
      best = index;
    }
  }
  return best / 255;
}

/** Read the height map into normalised samples, row-major. */
function sampleHeights(texture: THREE.Texture, resolution: number): Float32Array {
  const image = texture.image as CanvasImageSource & { width: number; height: number };
  const canvas = document.createElement('canvas');
  canvas.width = resolution;
  canvas.height = resolution;
  const context = canvas.getContext('2d');
  if (!context) {
    return new Float32Array(resolution * resolution);
  }
  context.drawImage(image, 0, 0, resolution, resolution);
  const pixels = context.getImageData(0, 0, resolution, resolution).data;
  const heights = new Float32Array(resolution * resolution);
  for (let index = 0; index < heights.length; index += 1) {
    heights[index] = pixels[index * 4] / 255;
  }
  return heights;
}
