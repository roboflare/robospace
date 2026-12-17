export interface SlotView {
  port_id: string;
  label: string;
  x_mm: number;
  y_mm: number;
  z_mm: number;
}

export interface ModuleView {
  id: string;
  name: string;
  kind: string;
  origin_mm: [number, number];
  origin_m: [number, number, number];
  size_mm: [number, number, number];
  slots: SlotView[];
}

export interface SceneWire {
  id: string;
  kind: string;
  label: string;
  from_mm: [number, number];
  to_mm: [number, number];
  from_m: [number, number, number];
  to_m: [number, number, number];
}

export interface MeshView {
  body: string;
  url: string;
}

export interface Scene {
  robot: string;
  plant: string;
  can_path: string;
  mesh_status: string;
  modules: ModuleView[];
  wires: SceneWire[];
  joints: string[];
  meshes: MeshView[];
}

export interface JointState {
  name: string;
  position: number;
  velocity: number;
  torque: number;
  owner: string;
}

export interface LinkSegment {
  name: string;
  from: [number, number, number];
  to: [number, number, number];
}

export interface BodyPose {
  name: string;
  position: [number, number, number];
  rotation: number[];
}

export interface NodeState {
  id: string;
  module: string;
  rail: string;
  voltage_v: number | null;
}

export interface WireState {
  id: string;
  current_a: number | null;
}

export interface Snapshot {
  t: number;
  plant: string;
  circuit_backend: string;
  can_path: string;
  guest: "off" | "booting" | "ubuntu" | "motion";
  serial_tail: string;
  ssh: string;
  joints: JointState[];
  links: LinkSegment[];
  bodies: BodyPose[];
  nodes: NodeState[];
  wires: WireState[];
}

export function guestLabel(phase: Snapshot["guest"]): string {
  switch (phase) {
    case "off":
      return "关机";
    case "booting":
      return "Ubuntu 启动中";
    case "ubuntu":
      return "Ubuntu 运行中";
    case "motion":
      return "运动程序已连接";
  }
}
