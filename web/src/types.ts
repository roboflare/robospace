/// Wire types, mirroring `robospace_core::protocol` field for field.
///
/// The server serialises Rust field names (`snake_case`) and never renames
/// anything for the browser, so a mismatch here is a schema bug, not a style
/// choice. `Snapshot.schema` is checked on every message.

export type Terrain = 'flat' | 'rough' | 'stairs';
export type PolicySource = 'user' | 'official_fallback' | 'stand';
export type FaultKind =
  | 'can_drop'
  | 'can_bus_off'
  | 'imu_dropout'
  | 'battery_sag'
  | 'motor_over_temp'
  | 'external_force';
export type ScenarioAction = 'start' | 'pause' | 'resume' | 'stop' | 'reset';

/** Version of the snapshot format this client understands. */
export const SCHEMA_VERSION = 4;

export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number];

export interface Pose {
  position: Vec3;
  orientation: Quat;
}

export interface BaseState {
  pose: Pose;
  lin_vel: Vec3;
  ang_vel: Vec3;
}

export interface JointState {
  position: number[];
  velocity: number[];
  torque: number[];
  target: number[];
}

export interface ImuSample {
  orientation: Quat;
  gyro: Vec3;
  accel: Vec3;
  temperature_c: number;
}

export interface PowerState {
  battery_voltage: number;
  battery_current: number;
  battery_soc: number;
  branch_current: number[];
  rail5v_voltage: number;
  rail5v_current: number;
  total_power_w: number;
  rdk_temp_c: number;
  rdk_throttled: boolean;
}

export interface CanChannel {
  load: number;
  frames_per_s: number;
  errors: number;
  bus_off: boolean;
}

export interface CanState {
  channels: CanChannel[];
}

export interface PolicyState {
  source: PolicySource;
  spec: string;
  model: string;
  sha256: string | null;
  fallback_reason: string | null;
  inference_hz: number;
  obs_dim: number;
  action_dim: number;
}

export interface CmdVel {
  vx: number;
  vy: number;
  yaw: number;
}

export interface FootState {
  contact: boolean;
  position: Vec3;
  force: number;
}

export interface GaitState {
  feet: FootState[];
  steps: number;
  cadence_hz: number;
  stride_m: number;
  distance_m: number;
  tracking_error: Vec3;
  fall_time: number | null;
}

export interface OdomState {
  position: [number, number];
  yaw: number;
  distance_m: number;
  drift_m: number;
}

export interface Snapshot {
  schema: number;
  seq: number;
  sim_time: number;
  wall_time: number;
  realtime_factor: number;
  running: boolean;
  paused: boolean;
  /** Why the run stopped on its own, if it did. */
  error: string | null;
  terrain: Terrain;
  scenario: string | null;
  base: BaseState;
  joints: JointState;
  imu: ImuSample;
  power: PowerState;
  can: CanState;
  policy: PolicyState;
  cmd: CmdVel;
  gait: GaitState;
  odom: OdomState;
  faults: FaultKind[];
}

export interface SceneLink {
  name: string;
  parent: string | null;
  mesh: number | null;
  mass: number;
  com: Vec3;
}

export interface SceneJoint {
  name: string;
  index: number | null;
  parent_link: string;
  child_link: string;
  axis: Vec3;
  /** `[x, y, z, qx, qy, qz, qw]` of the joint frame in the parent link. */
  origin: [number, number, number, number, number, number, number];
  limits: [number, number] | null;
  motor_id: number | null;
  can_channel: number | null;
  default_angle: number;
}

export interface SceneMesh {
  path: string;
  sha256: string;
  url: string;
}

export interface SceneGraph {
  schema: number;
  robot: string;
  base_link: string;
  links: SceneLink[];
  joints: SceneJoint[];
  meshes: SceneMesh[];
}

export interface TerrainBox {
  size: Vec3;
  position: Vec3;
}

export interface TerrainScene {
  terrain: Terrain;
  kind: 'plane' | 'hfield' | 'boxes';
  image?: string;
  /** `[radius_x, radius_y, radius_z, base_z]`. */
  size: [number, number, number, number];
  position: Vec3;
  boxes: TerrainBox[];
}

export interface AssetStatus {
  root: string;
  active: string | null;
  description: boolean;
  configs: boolean;
  models: boolean;
  motions: boolean;
  manifest: boolean;
  fallback_spec: string | null;
  fallback_model: string | null;
}

export interface Health {
  ok: boolean;
  version: string;
  schema: number;
  backend: string;
  mujoco: boolean;
  vcan: boolean;
  assets: AssetStatus;
  fallback_ready: boolean;
  policy: PolicyState;
  scenario: string | null;
  terrain: Terrain;
  uptime_s: number;
  faults: FaultKind[];
  token_required: boolean;
}

export interface AppConfig {
  sim: { rate_hz: number; realtime_factor: number; terrain: Terrain };
  policy: { spec: string | null; model: string | null; fallback: { enabled: boolean; on_error: string } };
  cmd: { source: string; topic: string; ramp_s: number };
  web: { host: string; port: number; token: string | null; cors: boolean };
}

export type Command =
  | { type: 'cmd_vel'; vx: number; vy: number; yaw: number }
  | { type: 'set_policy'; spec?: string | null; model?: string | null; index?: number | null }
  | { type: 'set_terrain'; terrain: Terrain }
  | { type: 'scenario'; action: ScenarioAction; name?: string | null }
  | { type: 'fault'; kind: FaultKind; enabled: boolean }
  | { type: 'reset'; seed?: number | null };

/** Envelope of one `/api/stream` message. */
export interface StreamMessage {
  type: 'snapshot';
  schema: number;
  data: Snapshot;
}

export const TERRAINS: Terrain[] = ['flat', 'rough', 'stairs'];

export const SCENARIOS = [
  'walk-straight',
  'walk-turn',
  'walk-omni',
  'walk-rough',
  'walk-cmd-step',
  'walk-can-drop',
  'motion-track',
  'getup',
  'stand-balance',
  'stand',
] as const;

export const FAULT_LABELS: Record<FaultKind, string> = {
  can_drop: 'CAN drop',
  can_bus_off: 'CAN bus-off',
  imu_dropout: 'IMU dropout',
  battery_sag: 'Battery sag',
  motor_over_temp: 'Motor over-temp',
  external_force: 'External push',
};
