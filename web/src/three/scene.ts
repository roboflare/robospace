// three.js viewport.
//
// The hierarchy comes from `/api/scene`, never from parsing URDF in the browser:
// two parsers would eventually disagree about joint order and the 3D view would
// silently drift from the simulation.

import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import { fetchAsset } from '../api/client';
import { buildTerrain } from './terrain';
import type { SceneGraph, Snapshot, TerrainScene } from '../types';

const TRAIL_POINTS = 1200;

interface JointNode {
  node: THREE.Group;
  origin: THREE.Quaternion;
  axis: THREE.Vector3;
}

export class RobotScene {
  private readonly scene = new THREE.Scene();
  private readonly camera: THREE.PerspectiveCamera;
  private readonly renderer: THREE.WebGLRenderer;
  private readonly controls: OrbitControls;
  private readonly world = new THREE.Group();
  private readonly root = new THREE.Group();
  private readonly links = new Map<string, THREE.Group>();
  private readonly joints = new Map<number, JointNode>();
  private readonly feet: THREE.Mesh[] = [];
  private readonly scratch = new THREE.Quaternion();
  private readonly follow = new THREE.Vector3();
  private readonly disposables: Array<{ dispose(): void }> = [];
  private readonly trailGeometry = new THREE.BufferGeometry();
  private readonly trailPositions = new Float32Array(TRAIL_POINTS * 3);
  private trailCount = 0;
  private lastOdomDistance = -1;
  private readonly arrow: THREE.ArrowHelper;
  private terrain: THREE.Group | null = null;
  private target: Snapshot | null = null;
  private frame = 0;
  private handle = 0;
  private running = true;
  private readonly observer: ResizeObserver;

  constructor(private readonly container: HTMLElement) {
    this.scene.background = new THREE.Color(0x0a0e15);
    this.scene.fog = new THREE.Fog(0x0a0e15, 10, 34);

    this.camera = new THREE.PerspectiveCamera(42, 1, 0.04, 120);
    this.camera.position.set(2.5, 1.75, 2.5);

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    // three.js 0.187 dropped PCFSoftShadowMap; PCFShadowMap is its replacement.
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    this.renderer.domElement.style.display = 'block';
    this.renderer.domElement.style.width = '100%';
    this.renderer.domElement.style.height = '100%';
    this.container.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.minDistance = 0.6;
    this.controls.maxDistance = 14;
    this.controls.maxPolarAngle = Math.PI * 0.495;
    this.controls.target.set(0, 0.55, 0);

    this.scene.add(new THREE.HemisphereLight(0x9fb6d6, 0x0b1119, 1.15));
    const sun = new THREE.DirectionalLight(0xffffff, 2.1);
    sun.position.set(3.5, 6, 3);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    sun.shadow.camera.near = 0.5;
    sun.shadow.camera.far = 20;
    sun.shadow.camera.left = -4;
    sun.shadow.camera.right = 4;
    sun.shadow.camera.top = 4;
    sun.shadow.camera.bottom = -4;
    sun.shadow.bias = -0.0008;
    this.scene.add(sun);

    // MuJoCo is Z-up; three.js is Y-up. One group carries the conversion so
    // every coordinate below stays in the simulator's frame.
    this.world.rotation.x = -Math.PI / 2;
    this.world.add(this.root);
    this.scene.add(this.world);

    this.trailGeometry.setAttribute('position', new THREE.BufferAttribute(this.trailPositions, 3));
    this.trailGeometry.setDrawRange(0, 0);
    const trail = new THREE.Line(
      this.trailGeometry,
      new THREE.LineBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.75 }),
    );
    trail.frustumCulled = false;
    this.world.add(trail);

    this.arrow = new THREE.ArrowHelper(
      new THREE.Vector3(1, 0, 0),
      new THREE.Vector3(),
      0.4,
      0x34d399,
      0.12,
      0.08,
    );
    this.world.add(this.arrow);

    const footGeometry = new THREE.SphereGeometry(0.035, 14, 10);
    this.disposables.push(footGeometry);
    for (let index = 0; index < 2; index += 1) {
      const material = new THREE.MeshStandardMaterial({ color: 0x475569, emissive: 0x000000 });
      const mesh = new THREE.Mesh(footGeometry, material);
      mesh.visible = false;
      this.disposables.push(material);
      this.feet.push(mesh);
      this.world.add(mesh);
    }

    this.observer = new ResizeObserver(() => this.resize());
    this.observer.observe(this.container);
    this.resize();
    this.animate();
  }

  /** Build the robot from the scene graph and fetch its meshes. */
  async load(graph: SceneGraph): Promise<void> {
    for (const link of graph.links) {
      this.links.set(link.name, new THREE.Group());
    }

    const base = this.links.get(graph.base_link);
    if (base) {
      this.root.add(base);
    }

    for (const joint of graph.joints) {
      const parent = this.links.get(joint.parent_link);
      const child = this.links.get(joint.child_link);
      if (!parent || !child) {
        continue;
      }
      const [x, y, z, qx, qy, qz, qw] = joint.origin;
      const origin = new THREE.Quaternion(qx, qy, qz, qw);
      const node = new THREE.Group();
      node.position.set(x, y, z);
      node.quaternion.copy(origin);
      parent.add(node);
      node.add(child);

      if (joint.index !== null) {
        this.joints.set(joint.index, {
          node,
          origin,
          axis: new THREE.Vector3(...joint.axis).normalize(),
        });
      }
    }

    const bodyMaterial = new THREE.MeshStandardMaterial({
      color: 0xc3cddb,
      metalness: 0.45,
      roughness: 0.42,
    });
    const limbMaterial = new THREE.MeshStandardMaterial({
      color: 0x7d8ba1,
      metalness: 0.35,
      roughness: 0.5,
    });
    this.disposables.push(bodyMaterial, limbMaterial);

    const loader = new STLLoader();
    const geometries = new Map<number, THREE.BufferGeometry>();
    for (const link of graph.links) {
      if (link.mesh === null) {
        continue;
      }
      const mesh = graph.meshes[link.mesh];
      if (!mesh) {
        continue;
      }
      let geometry = geometries.get(link.mesh);
      if (!geometry) {
        const buffer = await fetchAsset(mesh.url);
        geometry = loader.parse(buffer);
        geometry.computeVertexNormals();
        geometries.set(link.mesh, geometry);
        this.disposables.push(geometry);
      }
      const object = new THREE.Mesh(geometry, link.mass > 1.5 ? bodyMaterial : limbMaterial);
      object.castShadow = true;
      object.receiveShadow = true;
      this.links.get(link.name)?.add(object);
    }
  }

  /** Replace the ground. */
  async setTerrain(desc: TerrainScene): Promise<void> {
    if (this.terrain) {
      this.world.remove(this.terrain);
      disposeTree(this.terrain);
      this.terrain = null;
    }
    this.terrain = await buildTerrain(desc);
    this.world.add(this.terrain);
  }

  /** Publish the newest state; the render loop interpolates nothing else. */
  update(snapshot: Snapshot): void {
    this.target = snapshot;
  }

  resetTrail(): void {
    this.trailCount = 0;
    this.trailGeometry.setDrawRange(0, 0);
  }

  dispose(): void {
    this.running = false;
    cancelAnimationFrame(this.handle);
    this.observer.disconnect();
    this.controls.dispose();
    if (this.terrain) {
      disposeTree(this.terrain);
    }
    for (const item of this.disposables) {
      item.dispose();
    }
    this.renderer.dispose();
    this.renderer.domElement.remove();
  }

  private resize(): void {
    const width = this.container.clientWidth;
    const height = this.container.clientHeight;
    if (width === 0 || height === 0) {
      return;
    }
    this.renderer.setSize(width, height, false);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
  }

  private animate = (): void => {
    if (!this.running) {
      return;
    }
    this.handle = requestAnimationFrame(this.animate);
    this.frame += 1;
    this.applyTarget();
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  };

  private applyTarget(): void {
    const snapshot = this.target;
    if (!snapshot) {
      return;
    }

    const { position, orientation } = snapshot.base.pose;
    this.root.position.set(position[0], position[1], position[2]);
    this.root.quaternion.set(orientation[0], orientation[1], orientation[2], orientation[3]);

    for (const [index, joint] of this.joints) {
      const angle = snapshot.joints.position[index] ?? 0;
      this.scratch.setFromAxisAngle(joint.axis, angle);
      joint.node.quaternion.copy(joint.origin).multiply(this.scratch);
    }

    for (let index = 0; index < 2; index += 1) {
      const foot = snapshot.gait.feet[index];
      const mesh = this.feet[index];
      if (!foot) {
        mesh.visible = false;
        continue;
      }
      mesh.visible = true;
      mesh.position.set(foot.position[0], foot.position[1], foot.position[2]);
      const material = mesh.material as THREE.MeshStandardMaterial;
      material.color.setHex(foot.contact ? 0x34d399 : 0x3b4657);
      material.emissive.setHex(foot.contact ? 0x0b4a2f : 0x000000);
    }

    const [odomX, odomY] = snapshot.odom.position;
    if (snapshot.odom.distance_m < this.lastOdomDistance) {
      this.resetTrail();
    }
    this.lastOdomDistance = snapshot.odom.distance_m;
    const last = Math.max(this.trailCount - 1, 0) * 3;
    const moved =
      this.trailCount === 0 ||
      Math.hypot(
        odomX - this.trailPositions[last],
        odomY - this.trailPositions[last + 1],
      ) > 0.02;
    if (moved && this.trailCount < TRAIL_POINTS) {
      this.trailPositions[this.trailCount * 3] = odomX;
      this.trailPositions[this.trailCount * 3 + 1] = odomY;
      this.trailPositions[this.trailCount * 3 + 2] = 0.012;
      this.trailCount += 1;
      this.trailGeometry.attributes.position.needsUpdate = true;
      this.trailGeometry.setDrawRange(0, this.trailCount);
    }

    const velocity = snapshot.base.lin_vel;
    const speed = Math.hypot(velocity[0], velocity[1]);
    this.arrow.visible = speed > 0.02;
    if (this.arrow.visible) {
      this.arrow.position.set(position[0], position[1] + 0.05, position[2]);
      this.arrow.setDirection(
        new THREE.Vector3(velocity[0], 0, velocity[1]).normalize(),
      );
      this.arrow.setLength(Math.min(0.25 + speed * 0.9, 1.4), 0.12, 0.07);
    }

    // Follow the robot by translating the camera together with the orbit
    // target; moving only the target would swing the camera around and, on the
    // elevated rough terrain, bury it in the ground.
    // Convert the Z-up base position into the Y-up scene frame.
    this.follow.set(position[0], position[2] + 0.1, -position[1]);
    const blend = this.frame < 5 ? 1 : 0.08;
    const delta = this.follow.clone().sub(this.controls.target).multiplyScalar(blend);
    this.controls.target.add(delta);
    this.camera.position.add(delta);
  }
}

function disposeTree(root: THREE.Object3D): void {
  root.traverse((object) => {
    const mesh = object as THREE.Mesh;
    if (mesh.geometry) {
      mesh.geometry.dispose();
    }
    const material = mesh.material as THREE.Material | THREE.Material[] | undefined;
    if (Array.isArray(material)) {
      material.forEach((entry) => entry.dispose());
    } else {
      material?.dispose();
    }
  });
}
