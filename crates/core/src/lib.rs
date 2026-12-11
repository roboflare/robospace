//! Hardware simulation core for RoboParty RPO.
//!
//! The crate is deliberately free of GUI, async-runtime and native physics
//! dependencies so it can be unit tested everywhere and cross compiled for the
//! RDK X5 agent.

pub mod assets;
pub mod bench;
pub mod boards;
pub mod bus;
pub mod cmd;
pub mod config;
pub mod devices;
pub mod errors;
pub mod metrics;
pub mod policy;
pub mod protocol;
pub mod record;
pub mod rng;
#[cfg(feature = "ros")]
pub mod ros;
pub mod sim;

pub use assets::{AssetLayout, AssetStatus};
pub use boards::{BoardKind, BoardSpec, PortKind, RdkX5, TriOne};
pub use cmd::{ClipRange, CmdLimiter, VelocitySource};
pub use config::{AppConfig, InterfaceOverride, PolicySpec, RobotConfig};
pub use errors::{Error, Result};
pub use metrics::{GaitMetrics, GaitTracker, OdomMode, Odometry};
pub use policy::PdController;
pub use protocol::*;
pub use sim::{Engine, EngineConfig, RobotModel, Scenario, ScenarioSpec, TerrainSpec};

/// Version of the snapshot/command wire format. Bumped whenever a field is
/// removed or its meaning changes; the web client refuses mismatched versions.
///
/// `2`: `Snapshot` gained `odom`.
/// `3`: `Snapshot` gained `paused` and fault injection went live.
/// `4`: `Snapshot` gained `error`, so a stopped run can explain itself.
pub const SCHEMA_VERSION: u32 = 4;

/// Number of actuated joints on RPO.
pub const JOINT_COUNT: usize = 23;

/// Number of CAN channels exposed by the tri-in-one board.
pub const CAN_CHANNELS: usize = 4;

/// Canonical URDF joint order, matching `rpo_description/urdf/rpo.urdf`.
pub const JOINT_NAMES: [&str; JOINT_COUNT] = [
    "left_thigh_yaw_joint",
    "left_thigh_roll_joint",
    "left_thigh_pitch_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_thigh_yaw_joint",
    "right_thigh_roll_joint",
    "right_thigh_pitch_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "torso_joint",
    "left_arm_pitch_joint",
    "left_arm_roll_joint",
    "left_arm_yaw_joint",
    "left_elbow_pitch_joint",
    "left_elbow_yaw_joint",
    "right_arm_pitch_joint",
    "right_arm_roll_joint",
    "right_arm_yaw_joint",
    "right_elbow_pitch_joint",
    "right_elbow_yaw_joint",
];

/// True when the crate was built with the MuJoCo physics backend.
pub const MUJOCO_ENABLED: bool = cfg!(feature = "mujoco");

/// True when the crate was built with ONNX inference.
pub const POLICY_ENABLED: bool = cfg!(feature = "policy");

/// True when the crate was built with the zenoh ROS transport.
pub const ROS_ENABLED: bool = cfg!(feature = "ros");
