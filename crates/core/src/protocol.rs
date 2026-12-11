//! Wire types shared by the desktop app, the web server, the agent and the
//! recorder.
//!
//! The same values travel over three very different transports, so everything
//! here is plain `serde` data with no behaviour beyond small accessors:
//!
//! * `serde_json` over the HTTP/WebSocket API consumed by the browser,
//! * `postcard` inside recorded runs and the TCP agent protocol,
//! * plain memory between the engine thread and the GUI (`arc-swap`).
//!
//! [`Snapshot::schema`] carries [`SCHEMA_VERSION`]. Consumers must refuse a
//! mismatch instead of guessing what a field means.

use std::str::FromStr;

use serde::{Deserialize, Serialize};

use crate::{CAN_CHANNELS, Error, JOINT_COUNT, SCHEMA_VERSION};

/// Locomotion terrain preset, mapped to the MJCF shipped by `rpo_description`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Terrain {
    #[default]
    Flat,
    Rough,
    Stairs,
}

impl Terrain {
    pub const ALL: [Terrain; 3] = [Terrain::Flat, Terrain::Rough, Terrain::Stairs];

    /// MJCF file name inside `rpo_description/mjcf`.
    pub const fn mjcf(self) -> &'static str {
        match self {
            Terrain::Flat => "rpo.xml",
            Terrain::Rough => "rpo_terrain.xml",
            Terrain::Stairs => "rpo_stairs.xml",
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Terrain::Flat => "flat",
            Terrain::Rough => "rough",
            Terrain::Stairs => "stairs",
        }
    }
}

impl std::fmt::Display for Terrain {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

impl FromStr for Terrain {
    type Err = Error;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.trim().to_ascii_lowercase().as_str() {
            "flat" => Ok(Terrain::Flat),
            "rough" => Ok(Terrain::Rough),
            "stairs" => Ok(Terrain::Stairs),
            other => Err(Error::Config(format!(
                "unknown terrain `{other}` (expected flat, rough or stairs)"
            ))),
        }
    }
}

/// Where the action actually driving the joints comes from.
///
/// This is deliberately part of the snapshot: silently substituting the
/// official policy for a broken user policy would make a benchmark look like it
/// validated the user's model. Every UI shows this value, and recordings store
/// it next to the model hash.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PolicySource {
    /// Policy explicitly selected by the user (`--policy` or `policy.model`).
    User,
    /// Official `policy.onnx` used because no user policy was supplied.
    OfficialFallback,
    /// Degraded standing controller; no neural policy is running.
    #[default]
    Stand,
}

impl PolicySource {
    pub const fn as_str(self) -> &'static str {
        match self {
            PolicySource::User => "user",
            PolicySource::OfficialFallback => "official_fallback",
            PolicySource::Stand => "stand",
        }
    }
}

impl std::fmt::Display for PolicySource {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

impl FromStr for PolicySource {
    type Err = Error;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.trim().to_ascii_lowercase().as_str() {
            "user" => Ok(PolicySource::User),
            "official_fallback" | "official-fallback" | "fallback" => {
                Ok(PolicySource::OfficialFallback)
            }
            "stand" => Ok(PolicySource::Stand),
            other => Err(Error::Config(format!(
                "unknown policy source `{other}` (expected user, official_fallback or stand)"
            ))),
        }
    }
}

/// Faults that can be injected from the UI to exercise the deploy stack.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FaultKind {
    /// Drop a fraction of CAN frames on one channel.
    CanDrop,
    /// Force a channel into bus-off until cleared.
    CanBusOff,
    /// Stop publishing IMU frames.
    ImuDropout,
    /// Sag the battery voltage under load.
    BatterySag,
    /// Hold a motor above its thermal limit.
    MotorOverTemp,
    /// Apply an external push to the base.
    ExternalForce,
}

impl FaultKind {
    pub const ALL: [FaultKind; 6] = [
        FaultKind::CanDrop,
        FaultKind::CanBusOff,
        FaultKind::ImuDropout,
        FaultKind::BatterySag,
        FaultKind::MotorOverTemp,
        FaultKind::ExternalForce,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            FaultKind::CanDrop => "can_drop",
            FaultKind::CanBusOff => "can_bus_off",
            FaultKind::ImuDropout => "imu_dropout",
            FaultKind::BatterySag => "battery_sag",
            FaultKind::MotorOverTemp => "motor_over_temp",
            FaultKind::ExternalForce => "external_force",
        }
    }
}

impl std::fmt::Display for FaultKind {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

impl FromStr for FaultKind {
    type Err = Error;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let normalised = s.trim().to_ascii_lowercase().replace('-', "_");
        FaultKind::ALL
            .into_iter()
            .find(|kind| kind.as_str() == normalised)
            .ok_or_else(|| {
                Error::Config(format!(
                    "unknown fault `{s}` (expected one of: can_drop, can_bus_off, imu_dropout, \
                     battery_sag, motor_over_temp, external_force)"
                ))
            })
    }
}

/// What a scenario command should do to the running scenario.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ScenarioAction {
    Start,
    Pause,
    Resume,
    Stop,
    Reset,
}

/// Position + orientation of a frame.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Pose {
    /// Metres, world frame.
    pub position: [f32; 3],
    /// Unit quaternion in `x, y, z, w` order (ROS convention).
    pub orientation: [f32; 4],
}

impl Default for Pose {
    fn default() -> Self {
        Self {
            position: [0.0; 3],
            orientation: [0.0, 0.0, 0.0, 1.0],
        }
    }
}

/// Floating base state as reported by the physics backend.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct BaseState {
    pub pose: Pose,
    /// World-frame linear velocity, m/s.
    pub lin_vel: [f32; 3],
    /// Body-frame angular velocity, rad/s.
    pub ang_vel: [f32; 3],
}

/// Joint-level telemetry in canonical URDF order ([`crate::JOINT_NAMES`]).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct JointState {
    /// Measured position, rad.
    pub position: [f32; JOINT_COUNT],
    /// Measured velocity, rad/s.
    pub velocity: [f32; JOINT_COUNT],
    /// Measured torque, N·m.
    pub torque: [f32; JOINT_COUNT],
    /// Position target handed to the PD loop, rad.
    pub target: [f32; JOINT_COUNT],
}

impl Default for JointState {
    fn default() -> Self {
        Self {
            position: [0.0; JOINT_COUNT],
            velocity: [0.0; JOINT_COUNT],
            torque: [0.0; JOINT_COUNT],
            target: [0.0; JOINT_COUNT],
        }
    }
}

/// One IMU sample, already transformed into the robot body frame.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ImuSample {
    /// Body-to-world orientation, `x, y, z, w`.
    pub orientation: [f32; 4],
    /// Body-frame angular velocity, rad/s.
    pub gyro: [f32; 3],
    /// Body-frame specific force, m/s².
    pub accel: [f32; 3],
    pub temperature_c: f32,
}

impl Default for ImuSample {
    fn default() -> Self {
        Self {
            orientation: [0.0, 0.0, 0.0, 1.0],
            gyro: [0.0; 3],
            accel: [0.0; 3],
            temperature_c: 25.0,
        }
    }
}

/// Power tree telemetry: 48 V battery, four XT30 branches, 5 V rail, RDK X5.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct PowerState {
    pub battery_voltage: f32,
    pub battery_current: f32,
    /// State of charge, 0..=1.
    pub battery_soc: f32,
    /// Current drawn from each of the four 48 V XT30 outputs, A.
    pub branch_current: [f32; 4],
    pub rail5v_voltage: f32,
    pub rail5v_current: f32,
    /// Total electrical draw at the battery terminals, W.
    pub total_power_w: f32,
    pub rdk_temp_c: f32,
    /// True once the RDK X5 has crossed its throttle temperature.
    pub rdk_throttled: bool,
}

/// Load and error counters for one CAN channel.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct CanChannel {
    /// Bus utilisation, 0..=1.
    pub load: f32,
    pub frames_per_s: u32,
    pub errors: u32,
    pub bus_off: bool,
}

/// Aggregate state of the four DM motor buses.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct CanState {
    pub channels: [CanChannel; CAN_CHANNELS],
}

/// Which policy is running and where it came from.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct PolicyState {
    pub source: PolicySource,
    /// Spec name, e.g. `default` or `amp` (file stem of the YAML).
    pub spec: String,
    /// Model file name as referenced by the spec.
    pub model: String,
    /// Lower-case hex SHA-256 of the loaded ONNX file.
    pub sha256: Option<String>,
    /// Human readable reason when the requested policy could not be used.
    pub fallback_reason: Option<String>,
    pub inference_hz: f32,
    pub obs_dim: usize,
    pub action_dim: usize,
}

impl PolicyState {
    /// True when the user's requested policy is *not* what is running.
    pub fn is_degraded(&self) -> bool {
        self.fallback_reason.is_some() || self.source != PolicySource::User
    }
}

/// Per-foot contact state used by the gait panel and the metrics.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct FootState {
    pub contact: bool,
    /// World-frame position of the foot centre, m.
    pub position: [f32; 3],
    /// Sum of normal contact forces, N.
    pub force: f32,
}

/// Gait quality metrics accumulated over the current run.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct GaitState {
    /// Left and right foot, in that order.
    pub feet: [FootState; 2],
    pub steps: u32,
    /// Steps per second over the last window.
    pub cadence_hz: f32,
    /// Mean stride length over the last window, m.
    pub stride_m: f32,
    /// Distance travelled since reset, m.
    pub distance_m: f32,
    /// Command minus achieved velocity `[vx, vy, yaw]`.
    pub tracking_error: [f32; 3],
    /// Simulation time of the first fall, if the robot fell.
    pub fall_time: Option<f64>,
}

/// `/odom` as published: planar pose plus the accumulated distance.
///
/// `ground_truth` copies the physics pose; `noisy` integrates the same motion
/// through a deterministic leg-odometry error model, so `drift_m` grows the
/// way a real estimator's does.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct OdomState {
    /// `[x, y]`, m.
    pub position: [f32; 2],
    /// Yaw, rad.
    pub yaw: f32,
    /// Path length the estimate itself accumulated, m.
    pub distance_m: f32,
    /// Distance between the estimate and the ground truth, m.
    pub drift_m: f32,
}

/// Desired base velocity. Components are clamped per policy spec (`clip_cmd`).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct CmdVel {
    pub vx: f32,
    pub vy: f32,
    pub yaw: f32,
}

impl CmdVel {
    /// Clamp against a `[vx_min, vx_max, vy_min, vy_max, yaw_min, yaw_max]` range.
    pub fn clamped(self, clip: &[f32; 6]) -> Self {
        Self {
            vx: self.vx.clamp(clip[0], clip[1]),
            vy: self.vy.clamp(clip[2], clip[3]),
            yaw: self.yaw.clamp(clip[4], clip[5]),
        }
    }

    pub const fn zero() -> Self {
        Self {
            vx: 0.0,
            vy: 0.0,
            yaw: 0.0,
        }
    }

    pub fn is_zero(&self) -> bool {
        self.vx == 0.0 && self.vy == 0.0 && self.yaw == 0.0
    }
}

/// Complete engine state published once per control tick.
///
/// This is the single source of truth for the desktop GUI, the web client and
/// the recorder; none of them derive state independently.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Snapshot {
    /// Wire schema version, see [`SCHEMA_VERSION`].
    pub schema: u32,
    /// Monotonic tick counter.
    pub seq: u64,
    /// Simulated time, seconds.
    pub sim_time: f64,
    /// Wall-clock time spent simulating, seconds.
    pub wall_time: f64,
    /// Achieved real-time factor (`sim_time / wall_time`).
    pub realtime_factor: f32,
    /// True while the engine is being stepped.
    pub running: bool,
    /// True while a front end has asked the host to stop stepping.
    pub paused: bool,
    /// Why the run stopped on its own, when it did (a policy abort, a physics
    /// failure). `None` while the engine is healthy.
    pub error: Option<String>,
    pub terrain: Terrain,
    /// Name of the running scenario, when one is active.
    pub scenario: Option<String>,
    pub base: BaseState,
    pub joints: JointState,
    pub imu: ImuSample,
    pub power: PowerState,
    pub can: CanState,
    pub policy: PolicyState,
    pub cmd: CmdVel,
    pub gait: GaitState,
    pub odom: OdomState,
    /// Faults currently injected.
    pub faults: Vec<FaultKind>,
}

impl Default for Snapshot {
    fn default() -> Self {
        Self {
            schema: SCHEMA_VERSION,
            seq: 0,
            sim_time: 0.0,
            wall_time: 0.0,
            realtime_factor: 0.0,
            running: false,
            paused: false,
            error: None,
            terrain: Terrain::Flat,
            scenario: None,
            base: BaseState::default(),
            joints: JointState::default(),
            imu: ImuSample::default(),
            power: PowerState::default(),
            can: CanState::default(),
            policy: PolicyState::default(),
            cmd: CmdVel::zero(),
            gait: GaitState::default(),
            odom: OdomState::default(),
            faults: Vec::new(),
        }
    }
}

impl Snapshot {
    /// True when the engine is running and the robot has not fallen.
    pub fn is_healthy(&self) -> bool {
        self.running && self.gait.fall_time.is_none()
    }
}

/// Commands accepted by the engine from any front end.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Command {
    /// Set the desired base velocity; clamped by the active policy.
    CmdVel {
        vx: f32,
        vy: f32,
        yaw: f32,
    },
    /// Position targets for every joint, in canonical order.
    ///
    /// `/joint_commands` arrives this way. It is honoured by the PD loop, so a
    /// scenario with no policy attached holds the commanded pose; a running
    /// policy overwrites the targets on its next inference tick.
    JointTargets {
        position: [f32; JOINT_COUNT],
    },
    /// Switch policy spec and/or model index.
    SetPolicy {
        spec: Option<String>,
        model: Option<String>,
        index: Option<usize>,
    },
    SetTerrain {
        terrain: Terrain,
    },
    Scenario {
        action: ScenarioAction,
        name: Option<String>,
    },
    Fault {
        kind: FaultKind,
        enabled: bool,
    },
    /// Reset the engine; `seed` makes the run reproducible.
    Reset {
        seed: Option<u64>,
    },
}

impl Command {
    pub fn cmd_vel(vx: f32, vy: f32, yaw: f32) -> Self {
        Command::CmdVel { vx, vy, yaw }
    }
}

/// One renderable link of the robot.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneLink {
    pub name: String,
    pub parent: Option<String>,
    /// Index into [`SceneGraph::meshes`] when the link has visual geometry.
    pub mesh: Option<usize>,
    pub mass: f32,
    /// Centre of mass in the link frame, m.
    pub com: [f32; 3],
}

/// One joint of the robot, in canonical URDF order.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneJoint {
    pub name: String,
    /// Index in [`crate::JOINT_NAMES`] and in every joint array of [`Snapshot`].
    /// `None` for fixed joints, which the simulator never actuates.
    pub index: Option<usize>,
    pub parent_link: String,
    pub child_link: String,
    pub axis: [f32; 3],
    /// `[x, y, z, qx, qy, qz, qw]` of the joint frame in the parent link.
    pub origin: [f32; 7],
    pub limits: Option<[f32; 2]>,
    /// DM motor id, when the joint is actuated.
    pub motor_id: Option<u16>,
    /// CAN channel index `0..CAN_CHANNELS`.
    pub can_channel: Option<u8>,
    /// Default angle used by the policy, rad.
    pub default_angle: f32,
}

/// Visual mesh referenced by the scene, served by the web API.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneMesh {
    /// Path relative to the description root, e.g. `meshes/left_thigh.stl`.
    pub path: String,
    /// Lower-case hex SHA-256, used as the cache key in `/api/assets/{sha}/...`.
    pub sha256: String,
    /// URL the browser should fetch, pre-computed so the client never builds paths.
    pub url: String,
}

/// Static description of the robot, parsed once by the core and shared with
/// every front end.
///
/// The browser deliberately does not parse URDF: two parsers would eventually
/// disagree about joint order or the `usd2urdf` permutation, and the 3D view
/// would silently drift from the simulation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneGraph {
    pub schema: u32,
    pub robot: String,
    pub base_link: String,
    pub links: Vec<SceneLink>,
    pub joints: Vec<SceneJoint>,
    pub meshes: Vec<SceneMesh>,
}

impl Default for SceneGraph {
    fn default() -> Self {
        Self {
            schema: SCHEMA_VERSION,
            robot: "rpo".to_string(),
            base_link: "base_link".to_string(),
            links: Vec::new(),
            joints: Vec::new(),
            meshes: Vec::new(),
        }
    }
}

impl SceneGraph {
    /// Look up a joint by name.
    pub fn joint(&self, name: &str) -> Option<&SceneJoint> {
        self.joints.iter().find(|joint| joint.name == name)
    }

    /// Actuated joints sorted by their canonical index.
    pub fn actuated(&self) -> impl Iterator<Item = &SceneJoint> {
        self.joints.iter().filter(|joint| joint.motor_id.is_some())
    }

    /// Joint names in canonical order; empty entries are a malformed scene.
    pub fn joint_names(&self) -> Vec<&str> {
        let mut joints: Vec<&SceneJoint> = self.joints.iter().collect();
        joints.sort_by_key(|joint| joint.index);
        joints
            .into_iter()
            .map(|joint| joint.name.as_str())
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn terrains_round_trip() {
        for terrain in Terrain::ALL {
            assert_eq!(terrain.as_str().parse::<Terrain>().unwrap(), terrain);
            assert_eq!(terrain.to_string(), terrain.as_str());
        }
        assert_eq!(" ROUGH ".parse::<Terrain>().unwrap(), Terrain::Rough);
        assert_eq!(Terrain::default(), Terrain::Flat);
        let error = "moon".parse::<Terrain>().unwrap_err().to_string();
        assert!(error.contains("unknown terrain"), "{error}");
        assert_eq!(
            serde_json::to_string(&Terrain::Stairs).unwrap(),
            r#""stairs""#
        );
    }

    #[test]
    fn policy_sources_accept_every_spelling() {
        for (text, source) in [
            ("user", PolicySource::User),
            ("official_fallback", PolicySource::OfficialFallback),
            ("official-fallback", PolicySource::OfficialFallback),
            ("fallback", PolicySource::OfficialFallback),
            (" STAND ", PolicySource::Stand),
        ] {
            assert_eq!(text.parse::<PolicySource>().unwrap(), source, "{text}");
            assert_eq!(source.to_string(), source.as_str());
        }
        assert_eq!(PolicySource::default(), PolicySource::Stand);
        let error = "neural".parse::<PolicySource>().unwrap_err().to_string();
        assert!(error.contains("unknown policy source"), "{error}");
        assert_eq!(
            serde_json::to_string(&PolicySource::OfficialFallback).unwrap(),
            r#""official_fallback""#
        );
    }

    #[test]
    fn faults_accept_dashes_and_case() {
        for kind in FaultKind::ALL {
            assert_eq!(kind.as_str().parse::<FaultKind>().unwrap(), kind);
            assert_eq!(
                kind.as_str()
                    .replace('_', "-")
                    .parse::<FaultKind>()
                    .unwrap(),
                kind
            );
            assert_eq!(kind.to_string(), kind.as_str());
        }
        assert_eq!(
            " EXTERNAL_FORCE ".parse::<FaultKind>().unwrap(),
            FaultKind::ExternalForce
        );
        let error = "sunburn".parse::<FaultKind>().unwrap_err().to_string();
        assert!(error.contains("unknown fault"), "{error}");
        assert_eq!(FaultKind::ALL.len(), 6);
    }

    #[test]
    fn scenario_actions_serialise_in_snake_case() {
        for (action, name) in [
            (ScenarioAction::Start, "start"),
            (ScenarioAction::Pause, "pause"),
            (ScenarioAction::Resume, "resume"),
            (ScenarioAction::Stop, "stop"),
            (ScenarioAction::Reset, "reset"),
        ] {
            assert_eq!(
                serde_json::to_string(&action).unwrap(),
                format!("\"{name}\"")
            );
        }
    }

    #[test]
    fn a_snapshot_is_healthy_until_it_stops_or_falls() {
        let mut snapshot = Snapshot::default();
        assert_eq!(snapshot.schema, SCHEMA_VERSION);
        assert_eq!(snapshot.terrain, Terrain::Flat);
        assert_eq!(snapshot.cmd, CmdVel::zero());
        assert!(!snapshot.is_healthy(), "a fresh snapshot is not running");

        snapshot.running = true;
        assert!(snapshot.is_healthy());
        snapshot.gait.fall_time = Some(1.5);
        assert!(!snapshot.is_healthy());
    }

    #[test]
    fn a_policy_is_degraded_unless_the_user_policy_runs() {
        let mut state = PolicyState {
            source: PolicySource::User,
            fallback_reason: None,
            ..PolicyState::default()
        };
        assert!(!state.is_degraded());
        state.source = PolicySource::OfficialFallback;
        assert!(state.is_degraded());
        state.source = PolicySource::User;
        state.fallback_reason = Some("model missing".to_string());
        assert!(state.is_degraded());
    }

    #[test]
    fn commands_round_trip_through_json() {
        let commands = [
            Command::cmd_vel(0.2, -0.1, 0.3),
            Command::JointTargets {
                position: [0.5; JOINT_COUNT],
            },
            Command::SetPolicy {
                spec: Some("amp".to_string()),
                model: None,
                index: Some(2),
            },
            Command::SetTerrain {
                terrain: Terrain::Rough,
            },
            Command::Scenario {
                action: ScenarioAction::Pause,
                name: Some("walk-omni".to_string()),
            },
            Command::Fault {
                kind: FaultKind::ImuDropout,
                enabled: true,
            },
            Command::Reset { seed: Some(7) },
        ];
        for command in commands {
            let json = serde_json::to_string(&command).unwrap();
            assert!(json.contains("\"type\""), "{json}");
            let parsed: Command = serde_json::from_str(&json).unwrap();
            assert_eq!(parsed, command);
        }
    }

    fn joint(name: &str, index: Option<usize>, motor_id: Option<u16>) -> SceneJoint {
        SceneJoint {
            name: name.to_string(),
            index,
            parent_link: "base_link".to_string(),
            child_link: format!("{name}_link"),
            axis: [0.0, 0.0, 1.0],
            origin: [0.0; 7],
            limits: Some([-1.5, 1.5]),
            motor_id,
            can_channel: motor_id.map(|_| 0),
            default_angle: 0.0,
        }
    }

    #[test]
    fn a_scene_graph_orders_joints_by_index() {
        let mut scene = SceneGraph::default();
        assert_eq!(scene.schema, SCHEMA_VERSION);
        assert_eq!(scene.robot, "rpo");
        assert!(scene.joint("hip").is_none());
        assert_eq!(scene.actuated().count(), 0);

        scene.joints = vec![
            joint("fixed_tool", None, None),
            joint("left_hip_pitch", Some(1), Some(3)),
            joint("right_hip_pitch", Some(0), Some(1)),
        ];

        assert!(scene.joint("left_hip_pitch").is_some());
        // `index` is `Option<usize>`, so fixed joints (`None`) sort first.
        assert_eq!(
            scene.joint_names(),
            vec!["fixed_tool", "right_hip_pitch", "left_hip_pitch"]
        );
        assert_eq!(scene.actuated().count(), 2);
        assert_eq!(
            scene.actuated().next().unwrap().name,
            "left_hip_pitch",
            "actuated keeps declaration order"
        );
    }
}
