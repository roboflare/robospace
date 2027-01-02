export interface SlotView {
  port_id: string;
  label: string;
  x_mm: number;
  y_mm: number;
  z_mm: number;
  size_mm: [number, number];
  side: string;
  in_step?: boolean;
  rail?: string | null;
  label_x_mm: number;
  label_y_mm: number;
  label_anchor: "start" | "middle" | "end" | string;
  label_lines?: string[];
  label_step_mm?: number;
  layout_suffix?: string;
}

export interface ModuleView {
  id: string;
  name: string;
  kind: string;
  origin_mm: [number, number];
  origin_m: [number, number, number];
  size_mm: [number, number, number];
  slots: SlotView[];
  model_url?: string | null;
}

export interface SceneWire {
  id: string;
  kind: string;
  label: string;
  from_mm: [number, number];
  to_mm: [number, number];
  from_m: [number, number, number];
  to_m: [number, number, number];
  path_mm: [number, number][];
  path_m: [number, number, number][];
  label_x_mm: number;
  label_y_mm: number;
  label_anchor: "start" | "middle" | "end" | string;
}

export interface MeshView {
  body: string;
  url: string;
  scale?: number;
  kind?: string;
}

export interface SceneMotor {
  name: string;
  can: string;
  can_id: number;
  master_id: number;
}

export interface Scene {
  robot: string;
  plant: string;
  can_path: string;
  mesh_status: string;
  board_models?: string;
  modules: ModuleView[];
  wires: SceneWire[];
  joints: string[];
  motors: SceneMotor[];
  meshes: MeshView[];
}

export interface JointState {
  name: string;
  position: number;
  velocity: number;
  torque: number;
  owner: string;
  current_a: number | null;
  err: number;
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
  joint?: string | null;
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

export interface JoyState {
  connected: boolean;
  source: string;
  buttons: number[];
  axes: number[];
}

export interface CameraState {
  usb: string;
  status: "online" | "unpowered" | "unavailable" | "disconnected" | string;
  position: [number, number, number];
  rotation: number[];
  width: number;
  height: number;
  size_mm?: [number, number, number];
}

export interface DepthFrame {
  status: string;
  width: number;
  height: number;
  seq: number;
  millimetres: number[];
}

export interface ImuState {
  usb: string;
  status: "connected" | "unpowered" | string;
  position: [number, number, number];
  rotation: number[];
  gyro: [number, number, number];
  accel: [number, number, number];
  quat: [number, number, number, number];
}

export interface Snapshot {
  t: number;
  plant: string;
  circuit_backend: string;
  can_path: string;
  guest: "off" | "booting" | "ubuntu" | "motion";
  paused?: boolean;
  serial_tail: string;
  serial_seq?: number;
  unmatched_can?: number;
  ssh: string;
  joints: JointState[];
  links: LinkSegment[];
  bodies: BodyPose[];
  nodes: NodeState[];
  wires: WireState[];
  joy?: JoyState;
  imu?: ImuState;
  camera?: CameraState;
}
