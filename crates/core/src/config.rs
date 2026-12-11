//! Configuration schemas.
//!
//! Three independent documents are mirrored here:
//!
//! * [`AppConfig`] — our own `robospace.yaml` (simulation, web, ROS options).
//! * [`RobotConfig`] — the RPO hardware contract, field-for-field identical to
//!   `roboparty_inference/robots/rpo/robot.yaml` so upstream files load
//!   unchanged.
//! * [`PolicySpec`] — a policy description, identical to
//!   `roboparty_inference/robots/rpo/configs/*.yaml`, including the
//!   `inference_node.ros__parameters` nesting and the multi-model arrays.
//!
//! Upstream documents are parsed permissively (missing fields fall back to the
//! deployed defaults) and then checked by [`PolicySpec::validate`] /
//! [`RobotConfig::validate`], because a spec that silently mis-sizes an
//! observation vector produces a policy that runs but walks badly instead of
//! failing loudly.

use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::str::FromStr;

use serde::{Deserialize, Serialize};

use crate::protocol::Terrain;
use crate::{CAN_CHANNELS, Error, JOINT_COUNT, Result};

// ---------------------------------------------------------------------------
// Application configuration (robospace.yaml)
// ---------------------------------------------------------------------------

/// How the simulated hardware is exposed to the deploy stack.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SimMode {
    /// ROS topics over zenoh; works on every platform.
    #[default]
    Topic,
    /// Real SocketCAN interfaces backed by virtual CAN (Linux only).
    Vcan,
    /// Pseudo terminals carrying HIPNUC frames (unix only).
    Pty,
    /// Frames relayed to `robospace-agent` over TCP.
    Tcp,
}

impl SimMode {
    pub const fn as_str(self) -> &'static str {
        match self {
            SimMode::Topic => "topic",
            SimMode::Vcan => "vcan",
            SimMode::Pty => "pty",
            SimMode::Tcp => "tcp",
        }
    }
}

impl std::fmt::Display for SimMode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

impl FromStr for SimMode {
    type Err = Error;

    fn from_str(s: &str) -> Result<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "topic" => Ok(SimMode::Topic),
            "vcan" => Ok(SimMode::Vcan),
            "pty" => Ok(SimMode::Pty),
            "tcp" => Ok(SimMode::Tcp),
            other => Err(Error::Config(format!(
                "unknown sim mode `{other}` (expected topic, vcan, pty or tcp)"
            ))),
        }
    }
}

/// Where `cmd_vel` comes from when no front end is connected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CmdSource {
    /// `/cmd_vel` from the ROS bridge.
    #[default]
    Topic,
    /// Arrow keys in the desktop window.
    Keyboard,
    /// On-screen pad in the web UI.
    Joystick,
}

impl CmdSource {
    pub const fn as_str(self) -> &'static str {
        match self {
            CmdSource::Topic => "topic",
            CmdSource::Keyboard => "keyboard",
            CmdSource::Joystick => "joystick",
        }
    }
}

impl std::fmt::Display for CmdSource {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

impl FromStr for CmdSource {
    type Err = Error;

    fn from_str(s: &str) -> Result<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "topic" => Ok(CmdSource::Topic),
            "keyboard" => Ok(CmdSource::Keyboard),
            "joystick" | "pad" => Ok(CmdSource::Joystick),
            other => Err(Error::Config(format!(
                "unknown cmd source `{other}` (expected topic, keyboard or joystick)"
            ))),
        }
    }
}

/// What to do when the requested policy cannot be used.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FallbackAction {
    /// Keep the robot standing with the built-in controller.
    #[default]
    Stand,
    /// Abort with a non-zero exit code (used by CI and reproducibility runs).
    Fail,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FallbackConfig {
    /// Allow degrading to the official policy, then to standing.
    #[serde(default = "default_true")]
    pub enabled: bool,
    #[serde(default)]
    pub on_error: FallbackAction,
}

impl Default for FallbackConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            on_error: FallbackAction::Stand,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SimConfig {
    #[serde(default = "default_robot")]
    pub robot: String,
    #[serde(default)]
    pub mode: SimMode,
    /// Physics/control tick rate, Hz.
    #[serde(default = "default_rate_hz")]
    pub rate_hz: u32,
    /// Target real-time factor; `0` runs as fast as possible.
    #[serde(default = "default_rtf")]
    pub realtime_factor: f32,
    #[serde(default)]
    pub terrain: Terrain,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            robot: default_robot(),
            mode: SimMode::Topic,
            rate_hz: default_rate_hz(),
            realtime_factor: default_rtf(),
            terrain: Terrain::Flat,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PolicyConfig {
    /// Path to a policy spec YAML. `None` means "no user policy", which lets
    /// the official fallback run and be reported as such.
    #[serde(default)]
    pub spec: Option<String>,
    /// Model file name inside the spec's model directory.
    #[serde(default)]
    pub model: Option<String>,
    #[serde(default)]
    pub fallback: FallbackConfig,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CmdConfig {
    #[serde(default)]
    pub source: CmdSource,
    #[serde(default = "default_cmd_topic")]
    pub topic: String,
    /// Ramp time for command changes; `0` keeps the deploy behaviour of pure
    /// clipping.
    #[serde(default)]
    pub ramp_s: f32,
}

impl Default for CmdConfig {
    fn default() -> Self {
        Self {
            source: CmdSource::Topic,
            topic: default_cmd_topic(),
            ramp_s: 0.0,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BenchConfig {
    #[serde(default = "default_seeds")]
    pub seeds: u32,
    #[serde(default = "default_velocities")]
    pub velocities: Vec<f32>,
    #[serde(default = "default_bench_terrains")]
    pub terrains: Vec<Terrain>,
    /// Seconds per run.
    #[serde(default = "default_duration")]
    pub duration: f32,
}

impl Default for BenchConfig {
    fn default() -> Self {
        Self {
            seeds: default_seeds(),
            velocities: default_velocities(),
            terrains: default_bench_terrains(),
            duration: default_duration(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WebConfig {
    #[serde(default = "default_web_host")]
    pub host: String,
    #[serde(default = "default_web_port")]
    pub port: u16,
    /// Required as soon as the listener is not loopback-only.
    #[serde(default)]
    pub token: Option<String>,
    #[serde(default)]
    pub cors: bool,
}

impl Default for WebConfig {
    fn default() -> Self {
        Self {
            host: default_web_host(),
            port: default_web_port(),
            token: None,
            cors: false,
        }
    }
}

impl WebConfig {
    /// True for `127.0.0.1`, `::1` and `localhost`.
    pub fn is_loopback(&self) -> bool {
        matches!(
            self.host.trim().to_ascii_lowercase().as_str(),
            "127.0.0.1" | "::1" | "localhost"
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RosTransport {
    #[default]
    Zenoh,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RosConfig {
    #[serde(default = "default_true")]
    pub enabled: bool,
    #[serde(default)]
    pub transport: RosTransport,
    #[serde(default = "default_ros_endpoint")]
    pub endpoint: String,
}

impl Default for RosConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            transport: RosTransport::Zenoh,
            endpoint: default_ros_endpoint(),
        }
    }
}

/// `robospace.yaml`, the only configuration file the binary itself needs.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AppConfig {
    #[serde(default)]
    pub sim: SimConfig,
    #[serde(default)]
    pub policy: PolicyConfig,
    #[serde(default)]
    pub cmd: CmdConfig,
    #[serde(default)]
    pub bench: BenchConfig,
    #[serde(default)]
    pub web: WebConfig,
    #[serde(default)]
    pub ros: RosConfig,
}

impl AppConfig {
    /// Load and validate a configuration file.
    pub fn load(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path).map_err(|e| Error::io(path, e))?;
        let config: Self = serde_yaml_ng::from_str(&text)
            .map_err(|e| Error::Config(format!("{}: {e}", path.display())))?;
        config.validate()?;
        Ok(config)
    }

    /// Load `path` when given, otherwise the first `robospace.yaml` found in
    /// the working directory, otherwise the built-in defaults.
    pub fn load_or_default(path: Option<&Path>) -> Result<Self> {
        match path {
            Some(path) => Self::load(path),
            None => match Self::discover() {
                Some(path) => Self::load(path),
                None => Ok(Self::default()),
            },
        }
    }

    /// Conventional locations, in priority order.
    pub fn discover() -> Option<PathBuf> {
        ["robospace.yaml", "config/robospace.yaml"]
            .into_iter()
            .map(PathBuf::from)
            .find(|candidate| candidate.is_file())
    }

    pub fn validate(&self) -> Result<()> {
        if self.sim.robot.trim().is_empty() {
            return Err(Error::Config("sim.robot must not be empty".into()));
        }
        if self.sim.rate_hz == 0 {
            return Err(Error::Config(
                "sim.rate_hz must be greater than zero".into(),
            ));
        }
        if !self.sim.realtime_factor.is_finite() || self.sim.realtime_factor < 0.0 {
            return Err(Error::Config(
                "sim.realtime_factor must be finite and non-negative (0 = as fast as possible)"
                    .into(),
            ));
        }
        if self.cmd.ramp_s < 0.0 || !self.cmd.ramp_s.is_finite() {
            return Err(Error::Config(
                "cmd.ramp_s must be finite and non-negative".into(),
            ));
        }
        if self.bench.seeds == 0 {
            return Err(Error::Config("bench.seeds must be at least 1".into()));
        }
        if self.bench.duration <= 0.0 {
            return Err(Error::Config("bench.duration must be positive".into()));
        }
        if self.bench.velocities.iter().any(|v| !v.is_finite()) {
            return Err(Error::Config("bench.velocities must be finite".into()));
        }
        if self.web.port == 0 {
            return Err(Error::Config("web.port must not be zero".into()));
        }
        if !self.web.is_loopback() {
            match self.web.token.as_deref() {
                Some(token) if !token.trim().is_empty() => {}
                _ => {
                    return Err(Error::Config(format!(
                        "web.host is `{}` but no web.token is set; refusing to expose full \
                         control to the network without a token",
                        self.web.host
                    )));
                }
            }
        }
        if self.ros.enabled && self.ros.endpoint.trim().is_empty() {
            return Err(Error::Config("ros.endpoint must not be empty".into()));
        }
        Ok(())
    }
}

fn default_true() -> bool {
    true
}

fn default_robot() -> String {
    "rpo".to_string()
}

fn default_rate_hz() -> u32 {
    1000
}

fn default_rtf() -> f32 {
    1.0
}

fn default_cmd_topic() -> String {
    "/cmd_vel".to_string()
}

fn default_seeds() -> u32 {
    5
}

fn default_velocities() -> Vec<f32> {
    vec![0.3, 0.6]
}

fn default_bench_terrains() -> Vec<Terrain> {
    vec![Terrain::Flat, Terrain::Rough]
}

fn default_duration() -> f32 {
    20.0
}

fn default_web_host() -> String {
    "127.0.0.1".to_string()
}

fn default_web_port() -> u16 {
    8770
}

fn default_ros_endpoint() -> String {
    "tcp/127.0.0.1:7447".to_string()
}

// ---------------------------------------------------------------------------
// Hardware contract (robots/rpo/robot.yaml)
// ---------------------------------------------------------------------------

/// HIPNUC IMU wiring, mirroring `robot.yaml: imu`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImuConfig {
    #[serde(default = "default_imu_id")]
    pub imu_id: u8,
    #[serde(default = "default_serial")]
    pub imu_interface_type: String,
    #[serde(default = "default_imu_interface")]
    pub imu_interface: String,
    #[serde(default = "default_hipnuc")]
    pub imu_type: String,
    #[serde(default = "default_baudrate")]
    pub baudrate: u32,
}

impl Default for ImuConfig {
    fn default() -> Self {
        Self {
            imu_id: default_imu_id(),
            imu_interface_type: default_serial(),
            imu_interface: default_imu_interface(),
            imu_type: default_hipnuc(),
            baudrate: default_baudrate(),
        }
    }
}

/// Motor bus wiring, mirroring `robot.yaml: motors`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MotorConfig {
    /// DM motor id per joint, in URDF order.
    #[serde(default)]
    pub motor_id: Vec<u16>,
    /// Transport per CAN channel (`can`).
    #[serde(default)]
    pub motor_interface_type: Vec<String>,
    /// Interface name per CAN channel (`can0`..`can3`).
    #[serde(default)]
    pub motor_interface: Vec<String>,
    /// Number of motors on each channel; sums to [`JOINT_COUNT`].
    #[serde(default)]
    pub motor_num: Vec<u8>,
    #[serde(default)]
    pub motor_type: Vec<String>,
    /// `0` = DM4340P_48V, `1` = DM10010L_48V.
    #[serde(default)]
    pub motor_model: Vec<u8>,
    /// Offset added to feedback ids to obtain the master id.
    #[serde(default = "default_master_offset")]
    pub master_id_offset: u16,
    /// Per-joint encoder zero, rad.
    #[serde(default)]
    pub motor_zero_offset: Vec<f32>,
}

impl Default for MotorConfig {
    fn default() -> Self {
        Self {
            motor_id: Vec::new(),
            motor_interface_type: vec!["can".to_string(); CAN_CHANNELS],
            motor_interface: (0..CAN_CHANNELS).map(|i| format!("can{i}")).collect(),
            motor_num: Vec::new(),
            motor_type: vec!["DM".to_string(); CAN_CHANNELS],
            motor_model: Vec::new(),
            master_id_offset: default_master_offset(),
            motor_zero_offset: Vec::new(),
        }
    }
}

/// Interface override written by `sim up --config-out`.
///
/// When the simulator stands in for the hardware only the two wiring sections
/// change, so this mirrors `robot.yaml: imu` and `robot.yaml: motors` and
/// nothing else; the deploy stack merges it over its own configuration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InterfaceOverride {
    pub imu: ImuInterfaceOverride,
    pub motors: MotorInterfaceOverride,
}

/// `robot.yaml: imu` with only the fields a simulated port changes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImuInterfaceOverride {
    pub imu_interface_type: String,
    /// Device the HIPNUC frames appear on, e.g. `/dev/pts/7`.
    pub imu_interface: String,
    /// Baud the driver configures; irrelevant on a PTY, kept so the driver's
    /// termios call matches the real hardware.
    pub baudrate: u32,
}

/// `robot.yaml: motors` with only the interface list.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MotorInterfaceOverride {
    pub motor_interface_type: Vec<String>,
    pub motor_interface: Vec<String>,
}

impl InterfaceOverride {
    /// Build an override for `motor_interface` and `imu_interface`.
    pub fn new(motor_interface: Vec<String>, imu_interface: impl Into<String>) -> Result<Self> {
        if motor_interface.len() != CAN_CHANNELS {
            return Err(Error::Config(format!(
                "motor_interface must list {CAN_CHANNELS} channels, got {}",
                motor_interface.len()
            )));
        }
        if motor_interface.iter().any(|name| name.trim().is_empty()) {
            return Err(Error::Config(
                "motor_interface names must not be empty".into(),
            ));
        }
        let imu_interface = imu_interface.into();
        if imu_interface.trim().is_empty() {
            return Err(Error::Config("imu_interface must not be empty".into()));
        }
        Ok(Self {
            imu: ImuInterfaceOverride {
                imu_interface_type: default_serial(),
                imu_interface,
                baudrate: default_baudrate(),
            },
            motors: MotorInterfaceOverride {
                motor_interface_type: vec!["can".to_string(); CAN_CHANNELS],
                motor_interface,
            },
        })
    }

    /// The document as YAML, in the same shape as `robot.yaml`.
    pub fn to_yaml(&self) -> Result<String> {
        serde_yaml_ng::to_string(self)
            .map_err(|error| Error::Config(format!("writing the override config: {error}")))
    }

    /// Write the override to `path`, replacing whatever is there.
    pub fn write(&self, path: impl AsRef<Path>) -> Result<()> {
        let path = path.as_ref();
        std::fs::write(path, self.to_yaml()?).map_err(|error| Error::io(path, error))
    }
}

/// Body wiring, mirroring `robot.yaml: robot`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BodyConfig {
    #[serde(rename = "type", default = "default_robot")]
    pub robot_type: String,
    /// Per-joint direction: `+1` or `-1`.
    #[serde(default)]
    pub motor_sign: Vec<i8>,
    /// Motor indices driven through a closed linkage (ankle pitch/roll).
    #[serde(default)]
    pub close_chain_motor_idx: Vec<usize>,
    /// URDF index -> motor index. Identity on RPO.
    #[serde(default)]
    pub urdf2motor: Vec<usize>,
    /// Row-major 3x3 rotation taking IMU axes to the body frame.
    #[serde(rename = "extrinsic_R", default = "default_extrinsic_r")]
    pub extrinsic_r: Vec<f32>,
}

impl Default for BodyConfig {
    fn default() -> Self {
        Self {
            robot_type: default_robot(),
            motor_sign: Vec::new(),
            close_chain_motor_idx: Vec::new(),
            urdf2motor: (0..JOINT_COUNT).collect(),
            extrinsic_r: default_extrinsic_r(),
        }
    }
}

/// `robots/rpo/robot.yaml` — the hardware contract the deploy stack expects.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotConfig {
    #[serde(default)]
    pub imu: ImuConfig,
    #[serde(default)]
    pub motors: MotorConfig,
    #[serde(default)]
    pub robot: BodyConfig,
}

impl RobotConfig {
    pub fn load(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path).map_err(|e| Error::io(path, e))?;
        let config: Self = serde_yaml_ng::from_str(&text)
            .map_err(|e| Error::Config(format!("{}: {e}", path.display())))?;
        config.validate()?;
        Ok(config)
    }

    pub fn from_yaml_str(text: &str) -> Result<Self> {
        let config: Self = serde_yaml_ng::from_str(text)?;
        config.validate()?;
        Ok(config)
    }

    /// CAN channel index carrying `joint`, derived from the cumulative
    /// `motor_num` split (`[6, 7, 5, 5]` on RPO).
    pub fn channel_of_joint(&self, joint: usize) -> Result<usize> {
        let mut start = 0usize;
        for (channel, count) in self.motors.motor_num.iter().enumerate() {
            let count = usize::from(*count);
            if joint < start + count {
                return Ok(channel);
            }
            start += count;
        }
        Err(Error::Config(format!(
            "joint {joint} is outside the {start} motors declared by motor_num"
        )))
    }

    /// Motor index for a URDF joint index (`urdf2motor`).
    pub fn motor_index_of_joint(&self, joint: usize) -> Result<usize> {
        self.robot
            .urdf2motor
            .get(joint)
            .copied()
            .ok_or_else(|| Error::Config(format!("urdf2motor has no entry for joint {joint}")))
    }

    /// DM CAN id of a URDF joint.
    pub fn motor_id_of_joint(&self, joint: usize) -> Result<u16> {
        let motor = self.motor_index_of_joint(joint)?;
        self.motors
            .motor_id
            .get(motor)
            .copied()
            .ok_or_else(|| Error::Config(format!("motor_id has no entry for motor {motor}")))
    }

    pub fn validate(&self) -> Result<()> {
        if self.robot.robot_type.trim().is_empty() {
            return Err(Error::Config("robot.type must not be empty".into()));
        }
        if !self.imu.imu_type.eq_ignore_ascii_case("HIPNUC") {
            return Err(Error::Config(format!(
                "unsupported imu type `{}` (only HIPNUC is modelled)",
                self.imu.imu_type
            )));
        }
        if self.imu.baudrate == 0 {
            return Err(Error::Config("imu.baudrate must be positive".into()));
        }

        let motors = &self.motors;
        if motors.motor_id.len() != JOINT_COUNT {
            return Err(Error::Config(format!(
                "motors.motor_id has {} entries, expected {JOINT_COUNT}",
                motors.motor_id.len()
            )));
        }
        let mut seen = HashSet::new();
        for id in &motors.motor_id {
            if *id == 0 {
                return Err(Error::Config("motor ids must start at 1".into()));
            }
            if !seen.insert(*id) {
                return Err(Error::Config(format!("duplicate motor id {id}")));
            }
        }
        if motors.motor_num.len() != CAN_CHANNELS {
            return Err(Error::Config(format!(
                "motors.motor_num has {} channels, expected {CAN_CHANNELS}",
                motors.motor_num.len()
            )));
        }
        let total: usize = motors.motor_num.iter().map(|n| usize::from(*n)).sum();
        if total != JOINT_COUNT {
            return Err(Error::Config(format!(
                "motors.motor_num sums to {total}, expected {JOINT_COUNT}"
            )));
        }
        if motors.motor_interface.len() != CAN_CHANNELS
            || motors.motor_interface_type.len() != CAN_CHANNELS
        {
            return Err(Error::Config(format!(
                "motor_interface/motor_interface_type must list {CAN_CHANNELS} channels"
            )));
        }
        if motors
            .motor_interface
            .iter()
            .any(|name| name.trim().is_empty())
        {
            return Err(Error::Config(
                "motor_interface names must not be empty".into(),
            ));
        }
        if motors.motor_model.len() != JOINT_COUNT {
            return Err(Error::Config(format!(
                "motors.motor_model has {} entries, expected {JOINT_COUNT}",
                motors.motor_model.len()
            )));
        }
        if let Some(bad) = motors.motor_model.iter().find(|model| **model > 1) {
            return Err(Error::Config(format!(
                "motor model {bad} is unknown (0 = DM4340P_48V, 1 = DM10010L_48V)"
            )));
        }
        if motors.motor_zero_offset.len() != JOINT_COUNT {
            return Err(Error::Config(format!(
                "motors.motor_zero_offset has {} entries, expected {JOINT_COUNT}",
                motors.motor_zero_offset.len()
            )));
        }

        let body = &self.robot;
        if body.motor_sign.len() != JOINT_COUNT {
            return Err(Error::Config(format!(
                "robot.motor_sign has {} entries, expected {JOINT_COUNT}",
                body.motor_sign.len()
            )));
        }
        if let Some(bad) = body
            .motor_sign
            .iter()
            .find(|sign| **sign != 1 && **sign != -1)
        {
            return Err(Error::Config(format!(
                "robot.motor_sign must be +1 or -1, found {bad}"
            )));
        }
        if !is_permutation(&body.urdf2motor, JOINT_COUNT) {
            return Err(Error::Config(
                "robot.urdf2motor must be a permutation of 0..22".into(),
            ));
        }
        if let Some(bad) = body
            .close_chain_motor_idx
            .iter()
            .find(|index| **index >= JOINT_COUNT)
        {
            return Err(Error::Config(format!(
                "close_chain_motor_idx entry {bad} is out of range"
            )));
        }
        if body.extrinsic_r.len() != 9 {
            return Err(Error::Config(format!(
                "robot.extrinsic_R has {} entries, expected 9",
                body.extrinsic_r.len()
            )));
        }
        Ok(())
    }
}

fn default_imu_id() -> u8 {
    8
}

fn default_serial() -> String {
    "serial".to_string()
}

fn default_imu_interface() -> String {
    "/dev/ttyUSB0".to_string()
}

fn default_hipnuc() -> String {
    "HIPNUC".to_string()
}

fn default_baudrate() -> u32 {
    921_600
}

fn default_master_offset() -> u16 {
    16
}

fn default_extrinsic_r() -> Vec<f32> {
    vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
}

fn is_permutation(values: &[usize], len: usize) -> bool {
    if values.len() != len {
        return false;
    }
    let mut seen = vec![false; len];
    for &value in values {
        if value >= len || seen[value] {
            return false;
        }
        seen[value] = true;
    }
    true
}

// ---------------------------------------------------------------------------
// Policy spec (robots/rpo/configs/*.yaml)
// ---------------------------------------------------------------------------

/// Order in which observation frames are stacked.
///
/// `frame_major` concatenates whole frames (`frame0[..], frame1[..], ...`),
/// `obs_major` groups each term across frames (`term0[frame0..frameN], ...`).
/// The two produce the same length and silently degrade a policy when swapped,
/// hence the golden byte-layout test in the policy crate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StackOrder {
    #[default]
    FrameMajor,
    ObsMajor,
}

/// One observation term, parsed from `"name:size"` or `"name:size@tap|tap"`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ObsTerm {
    pub name: String,
    pub size: usize,
    /// Inference-tick lags for this term, newest first. Empty keeps the
    /// contiguous stacking of the whole frame.
    pub taps: Vec<usize>,
}

impl ObsTerm {
    pub fn parse(text: &str) -> Result<Self> {
        let text = text.trim();
        if text.is_empty() {
            return Err(Error::Config("empty observation term".into()));
        }
        let (head, taps) = match text.split_once('@') {
            Some((head, taps)) => (head, parse_history_taps(taps, text)?),
            None => (text, Vec::new()),
        };
        let (name, size) = head.split_once(':').ok_or_else(|| {
            Error::Config(format!("observation term `{text}` is missing `:<size>`"))
        })?;
        let name = name.trim();
        if name.is_empty() {
            return Err(Error::Config(format!(
                "observation term `{text}` has an empty name"
            )));
        }
        let size: usize = size.trim().parse().map_err(|_| {
            Error::Config(format!("observation term `{text}` has a non-numeric size"))
        })?;
        if size == 0 {
            return Err(Error::Config(format!(
                "observation term `{text}` must have a non-zero size"
            )));
        }
        Ok(Self {
            name: name.to_string(),
            size,
            taps,
        })
    }

    /// Size the deployed observation manager uses for this term.
    pub fn expected_size(&self) -> Result<usize> {
        match self.name.as_str() {
            "ang_vel" | "gravity_b" | "cmd_vel" => Ok(3),
            "dof_pos" | "dof_vel" | "last_action" => Ok(JOINT_COUNT),
            "motion_command" => Ok(2 * JOINT_COUNT),
            "interrupt" => Ok(1),
            "perception" => Ok(128),
            "latent" => Ok(256),
            other => Err(Error::Config(format!(
                "unknown observation term `{other}` (supported: ang_vel, gravity_b, cmd_vel, \
                 dof_pos, dof_vel, last_action, motion_command, interrupt, perception, latent)"
            ))),
        }
    }
}

/// `@tap|tap` suffix: non-negative, duplicate-free inference-tick lags.
fn parse_history_taps(text: &str, term: &str) -> Result<Vec<usize>> {
    let mut taps = Vec::new();
    for chunk in text.split('|') {
        let chunk = chunk.trim();
        if chunk.is_empty() {
            return Err(Error::Config(format!(
                "observation term `{term}` has an empty history tap"
            )));
        }
        let tap: usize = chunk.parse().map_err(|_| {
            Error::Config(format!(
                "observation term `{term}` history taps must be non-negative integers: `{text}`"
            ))
        })?;
        if taps.contains(&tap) {
            return Err(Error::Config(format!(
                "observation term `{term}` history taps must not repeat: `{text}`"
            )));
        }
        taps.push(tap);
    }
    if taps.is_empty() {
        return Err(Error::Config(format!(
            "observation term `{term}` has an empty history tap list"
        )));
    }
    Ok(taps)
}

/// A parsed `obs_layouts` entry.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ObsLayout {
    pub terms: Vec<ObsTerm>,
    /// Sum of the term sizes for a single frame.
    pub frame_dim: usize,
}

impl ObsLayout {
    pub fn parse(text: &str) -> Result<Self> {
        let mut terms = Vec::new();
        let mut frame_dim = 0usize;
        for chunk in text.split(',') {
            let chunk = chunk.trim();
            if chunk.is_empty() {
                continue;
            }
            let term = ObsTerm::parse(chunk)?;
            let expected = term.expected_size()?;
            if term.size != expected {
                return Err(Error::Config(format!(
                    "observation term `{}` declares {} values but the deploy stack uses {expected}",
                    term.name, term.size
                )));
            }
            frame_dim += term.size;
            terms.push(term);
        }
        if terms.is_empty() {
            return Err(Error::Config("observation layout is empty".into()));
        }
        Ok(Self { terms, frame_dim })
    }

    pub fn has(&self, name: &str) -> bool {
        self.terms.iter().any(|term| term.name == name)
    }

    /// Total observation size for a given frame stack.
    pub fn stacked_dim(&self, frames: usize) -> usize {
        self.frame_dim * frames.max(1)
    }
}

/// `inference_node.ros__parameters` from a policy YAML.
///
/// Unknown keys are rejected: specs are pinned by commit and sha256, so a new
/// key means the upstream contract changed and the parser must be updated
/// deliberately rather than ignoring it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InferenceParams {
    #[serde(default)]
    pub model_names: Vec<String>,
    /// Motion clip names for `beyondmimic`/`getup` specs.
    #[serde(default)]
    pub motion_names: Vec<String>,
    #[serde(default)]
    pub obs_layouts: Vec<String>,
    #[serde(default)]
    pub frame_stacks: Vec<usize>,
    #[serde(default)]
    pub obs_stack_orders: Vec<StackOrder>,
    #[serde(default = "default_act_alpha")]
    pub act_alpha: f32,
    #[serde(default = "default_joint_num")]
    pub joint_num: usize,
    #[serde(default = "default_decimation")]
    pub decimation: usize,
    #[serde(default = "default_intra_threads")]
    pub intra_threads: usize,
    #[serde(default = "default_dt")]
    pub dt: f64,
    #[serde(default = "default_scale")]
    pub obs_scales_lin_vel: f32,
    #[serde(default = "default_scale")]
    pub obs_scales_ang_vel: f32,
    #[serde(default = "default_scale")]
    pub obs_scales_dof_pos: f32,
    #[serde(default = "default_scale")]
    pub obs_scales_dof_vel: f32,
    #[serde(default = "default_scale")]
    pub obs_scales_gravity_b: f32,
    /// Symmetric clip applied to the assembled frame before stacking. The
    /// deploy stack defaults it to infinity, i.e. no clipping.
    #[serde(default = "default_clip_observations")]
    pub clip_observations: f32,
    #[serde(default)]
    pub action_scale: Vec<f32>,
    /// Multiplier applied after clipping; the deploy stack hardcodes `1.0`.
    #[serde(default = "default_scale")]
    pub action_rescale: f32,
    /// Symmetric clip applied to the raw network output. Infinite by default:
    /// only `parkour` and `ufo` set a limit.
    #[serde(default = "default_clip_actions")]
    pub clip_actions: f32,
    /// `[vx_min, vx_max, vy_min, vy_max, yaw_min, yaw_max]`.
    #[serde(default)]
    pub clip_cmd: Vec<f32>,
    #[serde(default)]
    pub joint_default_angle: Vec<f32>,
    #[serde(default)]
    pub kp: Vec<f32>,
    #[serde(default)]
    pub kd: Vec<f32>,
    /// 23 `(lower, upper)` pairs flattened.
    #[serde(default)]
    pub joint_limits: Vec<f32>,
    #[serde(default)]
    pub usd2urdf: Vec<usize>,
    /// A fall is declared when `gravity_b.z` rises above this value.
    #[serde(default = "default_gravity_z_upper")]
    pub gravity_z_upper: f32,
    #[serde(default)]
    pub use_depth: bool,
    #[serde(default)]
    pub perception_obs_topic: Option<String>,
}

impl Default for InferenceParams {
    fn default() -> Self {
        Self {
            model_names: Vec::new(),
            motion_names: Vec::new(),
            obs_layouts: Vec::new(),
            frame_stacks: Vec::new(),
            obs_stack_orders: Vec::new(),
            act_alpha: default_act_alpha(),
            joint_num: default_joint_num(),
            decimation: default_decimation(),
            intra_threads: default_intra_threads(),
            dt: default_dt(),
            obs_scales_lin_vel: default_scale(),
            obs_scales_ang_vel: default_scale(),
            obs_scales_dof_pos: default_scale(),
            obs_scales_dof_vel: default_scale(),
            obs_scales_gravity_b: default_scale(),
            clip_observations: default_clip_observations(),
            action_scale: Vec::new(),
            action_rescale: default_scale(),
            clip_actions: default_clip_actions(),
            clip_cmd: Vec::new(),
            joint_default_angle: Vec::new(),
            kp: Vec::new(),
            kd: Vec::new(),
            joint_limits: Vec::new(),
            usd2urdf: Vec::new(),
            gravity_z_upper: default_gravity_z_upper(),
            use_depth: false,
            perception_obs_topic: None,
        }
    }
}

impl InferenceParams {
    /// `clip_cmd` as a fixed-size range array.
    pub fn clip_cmd_range(&self) -> Result<[f32; 6]> {
        self.clip_cmd.as_slice().try_into().map_err(|_| {
            Error::Config(format!(
                "clip_cmd has {} values, expected 6",
                self.clip_cmd.len()
            ))
        })
    }

    /// `(lower, upper)` for joint `index`.
    pub fn joint_limit(&self, index: usize) -> Option<(f32, f32)> {
        let lower = *self.joint_limits.get(index * 2)?;
        let upper = *self.joint_limits.get(index * 2 + 1)?;
        Some((lower, upper))
    }

    /// A per-joint vector, broadcasting a single value to every joint.
    ///
    /// The official specs ship `action_scale: [0.25]` and the deploy stack
    /// broadcasts it over `joint_num`; a full-length vector is used verbatim.
    fn per_joint(values: &[f32], name: &str) -> Result<[f32; JOINT_COUNT]> {
        match values {
            [only] => Ok([*only; JOINT_COUNT]),
            _ => values.try_into().map_err(|_| {
                Error::Config(format!(
                    "{name} has {} values, expected 1 or {JOINT_COUNT}",
                    values.len()
                ))
            }),
        }
    }

    /// Scale applied to the network output before the PD target, per joint.
    pub fn action_scale(&self) -> Result<[f32; JOINT_COUNT]> {
        Self::per_joint(&self.action_scale, "action_scale")
    }

    pub fn kp(&self) -> Result<[f32; JOINT_COUNT]> {
        Self::per_joint(&self.kp, "kp")
    }

    pub fn kd(&self) -> Result<[f32; JOINT_COUNT]> {
        Self::per_joint(&self.kd, "kd")
    }

    pub fn default_angle(&self) -> Result<[f32; JOINT_COUNT]> {
        Self::per_joint(&self.joint_default_angle, "joint_default_angle")
    }

    /// Layout for model `index`; the last entry is reused when a spec declares
    /// fewer layouts than models (`beyondmimic` declares four for five models).
    pub fn layout_for(&self, index: usize) -> Result<ObsLayout> {
        let text = match self.obs_layouts.len() {
            0 => return Err(Error::Config("obs_layouts must not be empty".into())),
            len => &self.obs_layouts[index.min(len - 1)],
        };
        ObsLayout::parse(text)
    }

    pub fn frame_stack_for(&self, index: usize) -> Result<usize> {
        match self.frame_stacks.len() {
            0 => Err(Error::Config("frame_stacks must not be empty".into())),
            len => Ok(self.frame_stacks[index.min(len - 1)].max(1)),
        }
    }

    pub fn stack_order_for(&self, index: usize) -> Result<StackOrder> {
        match self.obs_stack_orders.len() {
            0 => Ok(StackOrder::FrameMajor),
            len => Ok(self.obs_stack_orders[index.min(len - 1)]),
        }
    }

    /// Observation vector length for model `index`.
    pub fn obs_dim(&self, index: usize) -> Result<usize> {
        Ok(self
            .layout_for(index)?
            .stacked_dim(self.frame_stack_for(index)?))
    }

    /// Control period implied by `dt` and `decimation`.
    pub fn inference_period(&self) -> f64 {
        self.dt * self.decimation as f64
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InferenceNode {
    #[serde(rename = "ros__parameters")]
    pub parameters: InferenceParams,
}

/// A policy YAML document.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PolicySpec {
    pub inference_node: InferenceNode,
}

impl PolicySpec {
    pub fn load(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path).map_err(|e| Error::io(path, e))?;
        let spec: Self = serde_yaml_ng::from_str(&text)
            .map_err(|e| Error::Config(format!("{}: {e}", path.display())))?;
        spec.validate()?;
        Ok(spec)
    }

    pub fn from_yaml_str(text: &str) -> Result<Self> {
        let spec: Self = serde_yaml_ng::from_str(text)?;
        spec.validate()?;
        Ok(spec)
    }

    pub fn params(&self) -> &InferenceParams {
        &self.inference_node.parameters
    }

    /// Structural checks that must pass before any model is loaded.
    pub fn validate(&self) -> Result<()> {
        let params = self.params();
        if params.model_names.is_empty() {
            return Err(Error::Config("model_names must not be empty".into()));
        }
        if params.joint_num != JOINT_COUNT {
            return Err(Error::Config(format!(
                "joint_num is {}, but this build only supports {JOINT_COUNT}",
                params.joint_num
            )));
        }
        if !is_permutation(&params.usd2urdf, JOINT_COUNT) {
            return Err(Error::Config(
                "usd2urdf must be a permutation of 0..22".into(),
            ));
        }
        for values in [
            params.action_scale(),
            params.default_angle(),
            params.kp(),
            params.kd(),
        ] {
            values?;
        }
        if params.joint_limits.len() != JOINT_COUNT * 2 {
            return Err(Error::Config(format!(
                "joint_limits has {} values, expected {}",
                params.joint_limits.len(),
                JOINT_COUNT * 2
            )));
        }
        params.clip_cmd_range()?;
        if params.obs_layouts.is_empty() {
            return Err(Error::Config("obs_layouts must not be empty".into()));
        }
        if params.frame_stacks.is_empty() {
            return Err(Error::Config("frame_stacks must not be empty".into()));
        }
        if !params.obs_stack_orders.is_empty()
            && params.obs_stack_orders.len() != params.frame_stacks.len()
        {
            return Err(Error::Config(format!(
                "obs_stack_orders has {} entries but frame_stacks has {}",
                params.obs_stack_orders.len(),
                params.frame_stacks.len()
            )));
        }
        if params.dt <= 0.0 {
            return Err(Error::Config("dt must be positive".into()));
        }
        if params.decimation == 0 {
            return Err(Error::Config("decimation must be at least 1".into()));
        }
        if !(0.0..=1.0).contains(&params.act_alpha) {
            return Err(Error::Config("act_alpha must be within 0..=1".into()));
        }
        for index in 0..params.model_names.len() {
            params.obs_dim(index)?;
            validate_taps(params, index)?;
        }
        Ok(())
    }

    /// Specs that need a depth stream are parsed but not runnable in v1.
    pub fn requires_depth(&self) -> bool {
        self.params().use_depth
    }

    /// Observation sources the spec needs, in layout order of model 0.
    pub fn obs_sources(&self) -> Result<Vec<String>> {
        Ok(self
            .params()
            .layout_for(0)?
            .terms
            .iter()
            .map(|term| term.name.clone())
            .collect())
    }
}

/// History taps must address frames that exist, and `frame_major` gathers them
/// oldest-first, so its taps have to be strictly descending.
fn validate_taps(params: &InferenceParams, index: usize) -> Result<()> {
    let frames = params.frame_stack_for(index)?;
    let order = params.stack_order_for(index)?;
    for term in &params.layout_for(index)?.terms {
        if term.taps.is_empty() {
            continue;
        }
        if let Some(tap) = term.taps.iter().find(|tap| **tap >= frames) {
            return Err(Error::Config(format!(
                "observation term `{}` taps frame {tap}, but frame_stacks[{index}] is {frames}",
                term.name
            )));
        }
        if order == StackOrder::FrameMajor && term.taps.windows(2).any(|pair| pair[0] <= pair[1]) {
            return Err(Error::Config(format!(
                "observation term `{}` taps must be strictly descending for frame_major: {:?}",
                term.name, term.taps
            )));
        }
    }
    Ok(())
}

fn default_act_alpha() -> f32 {
    0.9
}

fn default_joint_num() -> usize {
    JOINT_COUNT
}

fn default_decimation() -> usize {
    10
}

fn default_intra_threads() -> usize {
    1
}

fn default_dt() -> f64 {
    0.004
}

fn default_scale() -> f32 {
    1.0
}

fn default_clip_actions() -> f32 {
    f32::INFINITY
}

fn default_clip_observations() -> f32 {
    f32::INFINITY
}

fn default_gravity_z_upper() -> f32 {
    -0.5
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One broken-field case: the mutation to apply and a substring the error
    /// message must carry.
    type Case<T> = (fn(&mut T), &'static str);

    fn list<T: std::fmt::Display>(values: &[T]) -> String {
        values
            .iter()
            .map(|value| value.to_string())
            .collect::<Vec<_>>()
            .join(", ")
    }

    fn policy_yaml() -> String {
        let zeros = vec!["0.0"; JOINT_COUNT];
        let ones = vec!["1.0"; JOINT_COUNT];
        let limits = vec!["-1.5, 1.5"; JOINT_COUNT];
        let permutation: Vec<String> = (0..JOINT_COUNT).map(|i| i.to_string()).collect();
        format!(
            r#"
inference_node:
  ros__parameters:
    model_names: ["policy.onnx"]
    obs_layouts:
      - "ang_vel:3, gravity_b:3, cmd_vel:3, dof_pos:23, dof_vel:23, last_action:23"
    frame_stacks: [10]
    obs_stack_orders: ["frame_major"]
    action_scale: [{zeros}]
    usd2urdf: [{perm}]
    clip_cmd: [-0.4, 0.6, -0.4, 0.4, -0.8, 0.8]
    joint_default_angle: [{zeros}]
    kp: [{ones}]
    kd: [{zeros}]
    joint_limits: [{limits}]
"#,
            zeros = list(&zeros),
            ones = list(&ones),
            perm = list(&permutation),
            limits = list(&limits),
        )
    }

    #[test]
    fn parses_default_policy_shape() {
        let spec = PolicySpec::from_yaml_str(&policy_yaml()).expect("spec should parse");
        let params = spec.params();
        assert_eq!(params.obs_dim(0).unwrap(), 78 * 10);
        // The fixture omits `decimation`, so this is the deploy stack default.
        assert_eq!(params.decimation, 10);
        assert!((params.inference_period() - 0.04).abs() < 1e-9);
        assert_eq!(
            params.clip_cmd_range().unwrap(),
            [-0.4, 0.6, -0.4, 0.4, -0.8, 0.8]
        );
        assert_eq!(params.joint_limit(22), Some((-1.5, 1.5)));
        // `clip_actions` is infinite unless a spec sets it.
        assert!(params.clip_actions.is_infinite());
        assert!(params.clip_observations.is_infinite());
    }

    #[test]
    fn rejects_wrong_observation_size() {
        let yaml = policy_yaml().replace("dof_pos:23", "dof_pos:22");
        let error = PolicySpec::from_yaml_str(&yaml).unwrap_err().to_string();
        assert!(error.contains("dof_pos"), "unexpected error: {error}");
    }

    #[test]
    fn rejects_non_permutation_usd2urdf() {
        let mut permutation: Vec<String> = (0..JOINT_COUNT).map(|i| i.to_string()).collect();
        permutation[5] = "4".to_string();
        let yaml = policy_yaml().replace(
            &list(&(0..JOINT_COUNT).map(|i| i.to_string()).collect::<Vec<_>>()),
            &list(&permutation),
        );
        let error = PolicySpec::from_yaml_str(&yaml).unwrap_err().to_string();
        assert!(error.contains("usd2urdf"), "unexpected error: {error}");
    }

    #[test]
    fn reuses_last_layout_for_extra_models() {
        let mut params = PolicySpec::from_yaml_str(&policy_yaml())
            .unwrap()
            .params()
            .clone();
        params.model_names = vec!["a.onnx".into(), "b.onnx".into()];
        params.frame_stacks = vec![10, 1];
        params.obs_stack_orders = vec![StackOrder::FrameMajor, StackOrder::ObsMajor];
        assert_eq!(params.obs_dim(1).unwrap(), 78);
        assert_eq!(params.stack_order_for(1).unwrap(), StackOrder::ObsMajor);
        // Index past the end falls back to the last declared layout.
        assert_eq!(params.obs_dim(9).unwrap(), 78);
    }

    #[test]
    fn parses_taps() {
        let layout = ObsLayout::parse("perception:128@0, ang_vel:3").unwrap();
        assert_eq!(layout.frame_dim, 131);
        assert_eq!(layout.terms[0].taps, vec![0]);
        assert!(layout.has("perception"));
    }

    #[test]
    fn rejects_malformed_taps() {
        assert!(ObsLayout::parse("ang_vel:3@").is_err());
        assert!(ObsLayout::parse("ang_vel:3@1|1").is_err());
        assert!(ObsLayout::parse("ang_vel:3@-1").is_err());
        assert!(ObsLayout::parse("ang_vel:3@a").is_err());
    }

    #[test]
    fn robot_yaml_round_trip() {
        let yaml = r#"
imu:
    imu_id: 8
    imu_interface_type: "serial"
    imu_interface: "/dev/ttyUSB0"
    imu_type: "HIPNUC"
    baudrate: 921600
motors:
    motor_id: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23]
    motor_interface_type: ["can", "can", "can", "can"]
    motor_interface: ["can0", "can1", "can2", "can3"]
    motor_num: [6, 7, 5, 5]
    motor_type: ["DM", "DM", "DM", "DM"]
    motor_model: [1, 1, 1, 1, 0, 0, 1, 1, 1, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    master_id_offset: 16
    motor_zero_offset: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.093, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
robot:
    type: "rpo"
    motor_sign: [1, 1, 1, 1, 1, 1, 1, 1, -1, -1, -1, -1, 1, 1, 1, 1, 1, 1, -1, 1, 1, -1, 1]
    close_chain_motor_idx: [4, 5, 10, 11]
    urdf2motor: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22]
    extrinsic_R: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
"#;
        let config = RobotConfig::from_yaml_str(yaml).expect("robot.yaml should parse");
        assert_eq!(config.channel_of_joint(0).unwrap(), 0);
        assert_eq!(config.channel_of_joint(5).unwrap(), 0);
        assert_eq!(config.channel_of_joint(6).unwrap(), 1);
        assert_eq!(config.channel_of_joint(12).unwrap(), 1);
        assert_eq!(config.channel_of_joint(13).unwrap(), 2);
        assert_eq!(config.channel_of_joint(22).unwrap(), 3);
        assert_eq!(config.motor_id_of_joint(12).unwrap(), 13);
        assert!((config.motors.motor_zero_offset[12] - 2.093).abs() < 1e-6);
        assert!(config.channel_of_joint(23).is_err());
    }

    #[test]
    fn rejects_motor_count_mismatch() {
        let yaml = r#"
motors:
    motor_id: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23]
    motor_interface: ["can0", "can1", "can2", "can3"]
    motor_num: [6, 7, 5, 4]
    motor_model: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    motor_zero_offset: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
robot:
    motor_sign: [1, 1, 1, 1, 1, 1, 1, 1, -1, -1, -1, -1, 1, 1, 1, 1, 1, 1, -1, 1, 1, -1, 1]
"#;
        let error = RobotConfig::from_yaml_str(yaml).unwrap_err().to_string();
        assert!(error.contains("motor_num"), "unexpected error: {error}");
    }

    #[test]
    fn app_config_defaults_are_valid() {
        let config = AppConfig::default();
        config.validate().expect("defaults must validate");
        assert!(config.web.is_loopback());
        assert!(config.policy.spec.is_none());
        assert!(config.policy.fallback.enabled);
    }

    #[test]
    fn public_listener_requires_token() {
        let mut config = AppConfig::default();
        config.web.host = "0.0.0.0".to_string();
        let error = config.validate().unwrap_err().to_string();
        assert!(error.contains("token"), "unexpected error: {error}");

        config.web.token = Some("secret".to_string());
        config
            .validate()
            .expect("token makes a public listener valid");
    }

    #[test]
    fn an_override_maps_every_channel_to_the_simulated_interface() {
        let override_config = InterfaceOverride::new(
            ["can0", "can1", "can2", "can3"]
                .map(str::to_string)
                .to_vec(),
            "/dev/pts/7",
        )
        .expect("a four channel override");
        let yaml = override_config.to_yaml().expect("yaml");
        assert!(yaml.contains("imu:"), "{yaml}");
        assert!(yaml.contains("motors:"), "{yaml}");
        assert!(yaml.contains("/dev/pts/7"), "{yaml}");

        let parsed: InterfaceOverride = serde_yaml_ng::from_str(&yaml).expect("round trip");
        assert_eq!(parsed, override_config);
        assert_eq!(parsed.motors.motor_interface.len(), CAN_CHANNELS);
        assert_eq!(parsed.imu.baudrate, 921_600);
    }

    #[test]
    fn an_override_needs_one_name_per_channel() {
        let short = InterfaceOverride::new(vec!["can0".to_string()], "/dev/pts/1");
        assert!(short.unwrap_err().to_string().contains("4 channels"));
        let empty = InterfaceOverride::new(vec![String::new(); CAN_CHANNELS], "/dev/pts/1");
        assert!(empty.unwrap_err().to_string().contains("must not be empty"));
    }

    #[test]
    fn partial_document_uses_defaults() {
        let config: AppConfig = serde_yaml_ng::from_str("web: {port: 9000}").unwrap();
        assert_eq!(config.web.port, 9000);
        assert_eq!(config.web.host, "127.0.0.1");
        assert_eq!(config.sim.rate_hz, 1000);
        config.validate().unwrap();
    }
    // ---------------------------------------------------------------- modes

    #[test]
    fn sim_modes_parse_case_insensitively() {
        for (text, mode) in [
            ("topic", SimMode::Topic),
            (" VCAN ", SimMode::Vcan),
            ("Pty", SimMode::Pty),
            ("tcp", SimMode::Tcp),
        ] {
            assert_eq!(text.parse::<SimMode>().unwrap(), mode);
            assert_eq!(mode.as_str(), text.trim().to_ascii_lowercase());
            assert_eq!(mode.to_string(), mode.as_str());
        }
        let error = "serial".parse::<SimMode>().unwrap_err().to_string();
        assert!(error.contains("unknown sim mode"), "{error}");
    }

    #[test]
    fn cmd_sources_parse_case_insensitively() {
        for (text, source) in [
            ("topic", CmdSource::Topic),
            ("KEYBOARD", CmdSource::Keyboard),
            ("joystick", CmdSource::Joystick),
            ("pad", CmdSource::Joystick),
        ] {
            assert_eq!(text.parse::<CmdSource>().unwrap(), source);
            assert_eq!(source.to_string(), source.as_str());
        }
        assert_eq!(
            "nope".parse::<CmdSource>().unwrap_err().to_string(),
            "configuration error: unknown cmd source `nope` (expected topic, keyboard or \
             joystick)"
        );
    }

    #[test]
    fn enums_serialise_with_snake_case() {
        let json =
            serde_json::to_string(&(SimMode::Vcan, CmdSource::Joystick, FallbackAction::Fail))
                .unwrap();
        assert_eq!(json, r#"["vcan","joystick","fail"]"#);
        let parsed: (SimMode, CmdSource, FallbackAction) =
            serde_json::from_str(r#"["pty","keyboard","stand"]"#).unwrap();
        assert_eq!(
            parsed,
            (SimMode::Pty, CmdSource::Keyboard, FallbackAction::Stand)
        );
        assert_eq!(RosTransport::default(), RosTransport::Zenoh);
        assert_eq!(StackOrder::default(), StackOrder::FrameMajor);
    }

    #[test]
    fn loopback_detection_covers_the_usual_spellings() {
        for host in ["127.0.0.1", "::1", "localhost", "LOCALHOST", " 127.0.0.1 "] {
            let config = WebConfig {
                host: host.to_string(),
                ..WebConfig::default()
            };
            assert!(config.is_loopback(), "{host} should be loopback");
        }
        for host in ["0.0.0.0", "192.168.1.20", "::", ""] {
            let config = WebConfig {
                host: host.to_string(),
                ..WebConfig::default()
            };
            assert!(!config.is_loopback(), "{host} should not be loopback");
        }
    }

    // ------------------------------------------------------------- app config

    #[test]
    fn app_config_loads_from_a_file() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robospace.yaml");
        std::fs::write(&path, "web: {port: 9001}\nsim: {rate_hz: 500}\n").unwrap();

        let config = AppConfig::load(&path).unwrap();
        assert_eq!(config.web.port, 9001);
        assert_eq!(config.sim.rate_hz, 500);
        assert_eq!(AppConfig::load_or_default(Some(&path)).unwrap(), config);

        std::fs::write(&path, "nope: 1\n").unwrap();
        let error = AppConfig::load(&path).unwrap_err().to_string();
        assert!(error.contains("unknown field"), "{error}");

        let missing = AppConfig::load(dir.path().join("absent.yaml"))
            .unwrap_err()
            .to_string();
        assert!(missing.contains("io error"), "{missing}");
    }

    #[test]
    fn load_or_default_falls_back_to_the_built_in_defaults() {
        // `cargo test` runs in the crate directory, which has no robospace.yaml.
        if AppConfig::discover().is_none() {
            assert_eq!(
                AppConfig::load_or_default(None).unwrap(),
                AppConfig::default()
            );
        }
    }

    #[test]
    fn validate_names_every_broken_field() {
        let cases: [Case<AppConfig>; 10] = [
            (|c| c.sim.robot.clear(), "sim.robot"),
            (|c| c.sim.rate_hz = 0, "sim.rate_hz"),
            (|c| c.sim.realtime_factor = -1.0, "realtime_factor"),
            (|c| c.sim.realtime_factor = f32::NAN, "realtime_factor"),
            (|c| c.cmd.ramp_s = -0.1, "cmd.ramp_s"),
            (|c| c.bench.seeds = 0, "bench.seeds"),
            (|c| c.bench.duration = 0.0, "bench.duration"),
            (|c| c.bench.velocities = vec![f32::NAN], "velocities"),
            (|c| c.web.port = 0, "web.port"),
            (|c| c.ros.endpoint = " ".to_string(), "ros.endpoint"),
        ];
        for (break_it, needle) in cases {
            let mut config = AppConfig::default();
            break_it(&mut config);
            let error = config.validate().unwrap_err().to_string();
            assert!(error.contains(needle), "{needle}: {error}");
        }
    }

    #[test]
    fn a_disabled_bridge_does_not_need_an_endpoint() {
        let mut config = AppConfig::default();
        config.ros.enabled = false;
        config.ros.endpoint.clear();
        config
            .validate()
            .expect("a disabled bridge is not validated");
    }

    // ----------------------------------------------------------- robot config

    /// The smallest `robot.yaml` that passes validation.
    fn valid_robot() -> RobotConfig {
        RobotConfig {
            imu: ImuConfig::default(),
            motors: MotorConfig {
                motor_id: (1..=JOINT_COUNT as u16).collect(),
                motor_num: vec![6, 7, 5, 5],
                motor_model: vec![0; JOINT_COUNT],
                motor_zero_offset: vec![0.0; JOINT_COUNT],
                ..MotorConfig::default()
            },
            robot: BodyConfig {
                motor_sign: vec![1; JOINT_COUNT],
                close_chain_motor_idx: vec![4, 5, 10, 11],
                ..BodyConfig::default()
            },
        }
    }

    #[test]
    fn robot_validation_names_every_broken_field() {
        valid_robot().validate().expect("the fixture is valid");

        let cases: [Case<RobotConfig>; 18] = [
            (|c| c.robot.robot_type.clear(), "robot.type"),
            (|c| c.imu.imu_type = "BNO055".to_string(), "imu type"),
            (|c| c.imu.baudrate = 0, "baudrate"),
            (
                |c| {
                    c.motors.motor_id.pop();
                },
                "motor_id",
            ),
            (|c| c.motors.motor_id[3] = 0, "start at 1"),
            (|c| c.motors.motor_id[3] = 1, "duplicate motor id"),
            (
                |c| {
                    c.motors.motor_num.pop();
                },
                "motor_num",
            ),
            (|c| c.motors.motor_num[0] = 5, "sums to"),
            (
                |c| {
                    c.motors.motor_interface.pop();
                },
                "motor_interface",
            ),
            (|c| c.motors.motor_interface[1].clear(), "must not be empty"),
            (
                |c| {
                    c.motors.motor_model.pop();
                },
                "motor_model",
            ),
            (|c| c.motors.motor_model[2] = 2, "unknown"),
            (
                |c| {
                    c.motors.motor_zero_offset.pop();
                },
                "motor_zero_offset",
            ),
            (
                |c| {
                    c.robot.motor_sign.pop();
                },
                "motor_sign",
            ),
            (|c| c.robot.motor_sign[0] = 2, "+1 or -1"),
            (|c| c.robot.urdf2motor[1] = 0, "permutation"),
            (
                |c| {
                    c.robot.urdf2motor.pop();
                },
                "permutation",
            ),
            (
                |c| {
                    c.robot.extrinsic_r.pop();
                },
                "extrinsic_R",
            ),
        ];
        for (break_it, needle) in cases {
            let mut config = valid_robot();
            break_it(&mut config);
            let error = config.validate().unwrap_err().to_string();
            assert!(error.contains(needle), "{needle}: {error}");
        }
    }

    #[test]
    fn an_out_of_range_linkage_index_is_rejected() {
        let mut config = valid_robot();
        config.robot.close_chain_motor_idx = vec![JOINT_COUNT];
        let error = config.validate().unwrap_err().to_string();
        assert!(error.contains("out of range"), "{error}");
    }

    #[test]
    fn a_robot_config_loads_from_a_file() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robot.yaml");
        let yaml = serde_yaml_ng::to_string(&valid_robot()).unwrap();
        std::fs::write(&path, yaml).unwrap();
        assert_eq!(RobotConfig::load(&path).unwrap(), valid_robot());

        std::fs::write(&path, "imu: {imu_type: BNO055}\n").unwrap();
        let error = RobotConfig::load(&path).unwrap_err().to_string();
        assert!(error.contains("imu type"), "{error}");

        std::fs::write(&path, "imu: [unclosed\n").unwrap();
        let error = RobotConfig::load(&path).unwrap_err().to_string();
        assert!(error.contains("robot.yaml"), "{error}");

        let missing = RobotConfig::load(dir.path().join("absent.yaml"))
            .unwrap_err()
            .to_string();
        assert!(missing.contains("io error"), "{missing}");
    }

    #[test]
    fn an_omitted_enabled_flag_defaults_to_true() {
        let ros: RosConfig = serde_yaml_ng::from_str("{}").unwrap();
        assert!(ros.enabled);
        assert_eq!(ros.endpoint, RosConfig::default().endpoint);

        let fallback: FallbackConfig = serde_yaml_ng::from_str("{}").unwrap();
        assert!(fallback.enabled);
    }

    #[test]
    fn motor_lookups_report_missing_entries() {
        let mut config = valid_robot();
        config.robot.urdf2motor = vec![0; JOINT_COUNT];
        assert_eq!(config.motor_index_of_joint(0).unwrap(), 0);
        assert!(config.motor_index_of_joint(JOINT_COUNT).is_err());

        config.motors.motor_id.clear();
        let error = config.motor_id_of_joint(0).unwrap_err().to_string();
        assert!(error.contains("motor_id has no entry"), "{error}");
    }

    // ---------------------------------------------------------- policy config

    fn valid_spec() -> PolicySpec {
        PolicySpec::from_yaml_str(&policy_yaml()).expect("the fixture parses")
    }

    #[test]
    fn policy_validation_names_every_broken_field() {
        let cases: [Case<InferenceParams>; 15] = [
            (|p| p.model_names.clear(), "model_names"),
            (|p| p.joint_num = 12, "joint_num"),
            (|p| p.usd2urdf[0] = 99, "usd2urdf"),
            (|p| p.action_scale.clear(), "action_scale"),
            (|p| p.kp = vec![1.0; 5], "kp"),
            (|p| p.kd = vec![0.0; 5], "kd"),
            (|p| p.joint_default_angle.clear(), "joint_default_angle"),
            (
                |p| {
                    p.joint_limits.pop();
                },
                "joint_limits",
            ),
            (
                |p| {
                    p.clip_cmd.pop();
                },
                "clip_cmd",
            ),
            (|p| p.obs_layouts.clear(), "obs_layouts"),
            (|p| p.frame_stacks.clear(), "frame_stacks"),
            (
                |p| p.obs_stack_orders = vec![StackOrder::FrameMajor; 2],
                "obs_stack_orders",
            ),
            (|p| p.dt = 0.0, "dt"),
            (|p| p.decimation = 0, "decimation"),
            (|p| p.act_alpha = 1.5, "act_alpha"),
        ];
        for (break_it, needle) in cases {
            let mut spec = valid_spec();
            break_it(&mut spec.inference_node.parameters);
            let error = spec.validate().unwrap_err().to_string();
            assert!(error.contains(needle), "{needle}: {error}");
        }
    }

    #[test]
    fn history_taps_must_address_existing_frames() {
        let mut spec = valid_spec();
        let params = &mut spec.inference_node.parameters;
        params.obs_layouts = vec!["ang_vel:3@10, gravity_b:3".to_string()];
        params.frame_stacks = vec![10];
        let error = spec.validate().unwrap_err().to_string();
        assert!(error.contains("taps frame 10"), "{error}");
    }

    #[test]
    fn frame_major_taps_must_descend() {
        let mut spec = valid_spec();
        let params = &mut spec.inference_node.parameters;
        params.obs_layouts = vec!["ang_vel:3@2|1|0, gravity_b:3".to_string()];
        params.frame_stacks = vec![10];
        spec.validate()
            .expect("descending taps are the frame_major contract");

        let params = &mut spec.inference_node.parameters;
        params.obs_layouts = vec!["ang_vel:3@0|1, gravity_b:3".to_string()];
        let error = spec.validate().unwrap_err().to_string();
        assert!(error.contains("strictly descending"), "{error}");

        // `obs_major` groups by term, so ascending taps are fine there.
        let params = &mut spec.inference_node.parameters;
        params.obs_stack_orders = vec![StackOrder::ObsMajor];
        spec.validate().expect("obs_major accepts ascending taps");
    }

    #[test]
    fn a_policy_spec_loads_from_a_file() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("default.yaml");
        std::fs::write(&path, policy_yaml()).unwrap();
        let spec = PolicySpec::load(&path).unwrap();
        assert_eq!(spec.obs_sources().unwrap()[0], "ang_vel");
        assert!(!spec.requires_depth());

        let missing = PolicySpec::load(dir.path().join("absent.yaml"))
            .unwrap_err()
            .to_string();
        assert!(missing.contains("io error"), "{missing}");

        std::fs::write(&path, "inference_node:\n  ros__parameters: {}\n").unwrap();
        let error = PolicySpec::load(&path).unwrap_err().to_string();
        assert!(error.contains("model_names"), "{error}");

        std::fs::write(&path, "inference_node: [unclosed\n").unwrap();
        let error = PolicySpec::load(&path).unwrap_err().to_string();
        assert!(error.contains("default.yaml"), "{error}");
    }

    #[test]
    fn a_depth_spec_is_flagged() {
        let mut spec = valid_spec();
        spec.inference_node.parameters.use_depth = true;
        spec.inference_node.parameters.perception_obs_topic = Some("/depth".to_string());
        assert!(spec.requires_depth());
    }

    #[test]
    fn inference_params_handle_missing_vectors() {
        let params = InferenceParams::default();
        assert!(
            params
                .layout_for(0)
                .unwrap_err()
                .to_string()
                .contains("obs_layouts")
        );
        assert!(
            params
                .frame_stack_for(0)
                .unwrap_err()
                .to_string()
                .contains("frame_stacks")
        );
        assert_eq!(params.stack_order_for(0).unwrap(), StackOrder::FrameMajor);
        assert_eq!(params.joint_limit(0), None);
        assert!(params.clip_cmd_range().is_err());
        assert!(params.action_scale().is_err());
        assert!(params.default_angle().is_err());
        assert!((params.inference_period() - 0.04).abs() < 1e-9);
    }

    #[test]
    fn observation_terms_validate_their_own_size() {
        assert_eq!(ObsTerm::parse(" ang_vel : 3 ").unwrap().size, 3);
        for (text, needle) in [
            ("", "empty observation term"),
            ("ang_vel", "missing"),
            (":3", "empty name"),
            ("ang_vel:x", "non-numeric"),
            ("ang_vel:0", "non-zero"),
        ] {
            let error = ObsTerm::parse(text).unwrap_err().to_string();
            assert!(error.contains(needle), "{text}: {error}");
        }

        for (name, size) in [
            ("ang_vel", 3),
            ("gravity_b", 3),
            ("cmd_vel", 3),
            ("dof_pos", JOINT_COUNT),
            ("dof_vel", JOINT_COUNT),
            ("last_action", JOINT_COUNT),
            ("motion_command", 2 * JOINT_COUNT),
            ("interrupt", 1),
            ("perception", 128),
            ("latent", 256),
        ] {
            let term = ObsTerm::parse(&format!("{name}:{size}")).unwrap();
            assert_eq!(term.expected_size().unwrap(), size, "{name}");
        }
        let unknown = ObsTerm::parse("depth:128")
            .unwrap()
            .expected_size()
            .unwrap_err()
            .to_string();
        assert!(unknown.contains("unknown observation term"), "{unknown}");
        assert!(
            ObsLayout::parse("  ,  ")
                .unwrap_err()
                .to_string()
                .contains("empty")
        );
    }

    #[test]
    fn an_override_is_written_to_disk() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("override.yaml");
        let override_config =
            InterfaceOverride::new(vec!["can0".to_string(); CAN_CHANNELS], "/dev/pts/3").unwrap();
        override_config.write(&path).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        let parsed: InterfaceOverride = serde_yaml_ng::from_str(&text).unwrap();
        assert_eq!(parsed, override_config);

        let error = InterfaceOverride::new(vec!["can0".to_string(); CAN_CHANNELS], " ")
            .unwrap_err()
            .to_string();
        assert!(error.contains("imu_interface"), "{error}");
    }
}
