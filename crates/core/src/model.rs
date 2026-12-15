//! YAML documents: board modules, interconnects, and the motion profile.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::error::{Error, Result};
use crate::joints::JOINT_NAMES;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BoardKind {
    Compute,
    PowerHub,
    Battery,
}

impl BoardKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Compute => "compute",
            Self::PowerHub => "power_hub",
            Self::Battery => "battery",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PortKind {
    PowerIn,
    PowerOut,
    Usb,
    Can,
    Ethernet,
    Debug,
    Fan,
}

impl PortKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::PowerIn => "power_in",
            Self::PowerOut => "power_out",
            Self::Usb => "usb",
            Self::Can => "can",
            Self::Ethernet => "ethernet",
            Self::Debug => "debug",
            Self::Fan => "fan",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PortDirection {
    In,
    Out,
    Bidirectional,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum VisualEdge {
    Top,
    Bottom,
    Left,
    Right,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Converter {
    pub efficiency: f64,
    pub max_current_a: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rail {
    pub id: String,
    pub voltage_v: f64,
    pub max_current_a: f64,
    #[serde(default)]
    pub parent: Option<String>,
    #[serde(default)]
    pub converter: Option<Converter>,
    pub source: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Port {
    pub id: String,
    pub kind: PortKind,
    pub direction: PortDirection,
    #[serde(default)]
    pub rail: Option<String>,
    #[serde(default)]
    pub voltage_v: Option<f64>,
    pub max_current_a: f64,
    #[serde(default = "one")]
    pub count: u32,
    pub connector: String,
    pub source: String,
}

fn one() -> u32 {
    1
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Limits {
    pub power_idle_w: f64,
    pub power_peak_w: f64,
    #[serde(default)]
    pub throttle_temp_c: Option<f64>,
    #[serde(default)]
    pub shutdown_temp_c: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MountHole {
    pub x_mm: f64,
    pub y_mm: f64,
    pub diameter_mm: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VisualSlot {
    pub port_id: String,
    pub edge: VisualEdge,
    pub offset: f64,
    pub size_mm: [f64; 2],
    pub label: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Visual {
    pub outline_mm: [f64; 2],
    pub thickness_mm: f64,
    #[serde(default)]
    pub mount_holes: Vec<MountHole>,
    #[serde(default)]
    pub slots: Vec<VisualSlot>,
    pub source: String,
    #[serde(default)]
    pub notes: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CanChannel {
    pub name: String,
    pub joints: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImuPort {
    pub baud: u32,
    pub device: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GuestConfig {
    pub ssh_port: u16,
    #[serde(default = "default_cpu")]
    pub cpu: String,
    #[serde(default = "default_memory")]
    pub memory_mb: u32,
    pub can_bitrate: u32,
    pub can: Vec<CanChannel>,
    pub imu: ImuPort,
}

fn default_cpu() -> String {
    "cortex-a55".into()
}

fn default_memory() -> u32 {
    2048
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Board {
    pub id: String,
    pub name: String,
    pub kind: BoardKind,
    pub dimensions_mm: [f64; 3],
    pub rails: Vec<Rail>,
    pub ports: Vec<Port>,
    pub limits: Limits,
    #[serde(default)]
    pub visual: Option<Visual>,
    #[serde(default)]
    pub guest: Option<GuestConfig>,
    #[serde(default)]
    pub sources: Vec<String>,
    #[serde(default)]
    pub notes: Vec<String>,
}

impl Board {
    pub fn validate(&self) -> Result<()> {
        if self.id.is_empty() || self.source_missing() {
            return Err(Error::Config(format!(
                "board `{}` needs an id and a source on every rail and port",
                self.id
            )));
        }
        for rail in &self.rails {
            if rail.source.trim().is_empty() || !rail.voltage_v.is_finite() || rail.voltage_v < 0.0
            {
                return Err(Error::Config(format!(
                    "board `{}` rail `{}` has no source or a bad voltage",
                    self.id, rail.id
                )));
            }
            if let Some(parent) = &rail.parent {
                if !self.rails.iter().any(|other| &other.id == parent) {
                    return Err(Error::Config(format!(
                        "board `{}` rail `{}` parent `{parent}` does not exist",
                        self.id, rail.id
                    )));
                }
            }
            if rail.converter.is_some() && rail.parent.is_none() {
                return Err(Error::Config(format!(
                    "board `{}` rail `{}` has a converter without a parent rail",
                    self.id, rail.id
                )));
            }
            if let Some(converter) = &rail.converter {
                if !(0.0 < converter.efficiency && converter.efficiency <= 1.0) {
                    return Err(Error::Config(format!(
                        "board `{}` rail `{}` converter efficiency must be in (0, 1]",
                        self.id, rail.id
                    )));
                }
            }
        }
        for port in &self.ports {
            if port.source.trim().is_empty() {
                return Err(Error::Config(format!(
                    "board `{}` port `{}` is missing source",
                    self.id, port.id
                )));
            }
            if matches!(port.kind, PortKind::PowerIn | PortKind::PowerOut) {
                let rail = port.rail.as_deref().ok_or_else(|| {
                    Error::Config(format!(
                        "board `{}` power port `{}` needs a rail",
                        self.id, port.id
                    ))
                })?;
                if !self.rails.iter().any(|item| item.id == rail) {
                    return Err(Error::Config(format!(
                        "board `{}` port `{}` rail `{rail}` does not exist",
                        self.id, port.id
                    )));
                }
            }
        }
        if let Some(visual) = &self.visual {
            if visual.source.trim().is_empty() {
                return Err(Error::Config(format!(
                    "board `{}` visual is missing source",
                    self.id
                )));
            }
            for slot in &visual.slots {
                if !(0.0..=1.0).contains(&slot.offset) {
                    return Err(Error::Config(format!(
                        "board `{}` slot `{}` offset is outside 0..1",
                        self.id, slot.port_id
                    )));
                }
                if !self.ports.iter().any(|port| port.id == slot.port_id) {
                    return Err(Error::Config(format!(
                        "board `{}` slot references unknown port `{}`",
                        self.id, slot.port_id
                    )));
                }
            }
        }
        if let Some(guest) = &self.guest {
            if guest.can.len() != 4 {
                return Err(Error::Config(format!(
                    "board `{}` guest needs four CAN channels",
                    self.id
                )));
            }
            for channel in &guest.can {
                for joint in &channel.joints {
                    require_joint(joint)?;
                }
            }
            if guest.imu.baud == 0 {
                return Err(Error::Config("IMU baud must be non-zero".into()));
            }
        }
        Ok(())
    }

    fn source_missing(&self) -> bool {
        self.rails.iter().any(|rail| rail.source.trim().is_empty())
    }

    pub fn rail(&self, id: &str) -> Option<&Rail> {
        self.rails.iter().find(|rail| rail.id == id)
    }

    pub fn port(&self, id: &str) -> Option<&Port> {
        self.ports.iter().find(|port| port.id == id)
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ModuleRef {
    pub id: String,
    pub file: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Feed {
    pub module: String,
    pub port: String,
    pub voltage_v: f64,
    pub source: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LinkKind {
    Power,
    Data,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinkEnd {
    pub module: String,
    pub port: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Link {
    pub id: String,
    pub kind: LinkKind,
    pub from: LinkEnd,
    pub to: LinkEnd,
    #[serde(default)]
    pub resistance_ohm: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Winding {
    pub joint: String,
    pub resistance_ohm: f64,
    pub inductance_h: f64,
    pub ke_v_s_per_rad: f64,
    pub kt_nm_per_a: f64,
    pub gear_ratio: f64,
    pub max_current_a: f64,
    pub kp_v: f64,
    pub source: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CircuitConfig {
    pub modules: Vec<ModuleRef>,
    #[serde(default)]
    pub feeds: Vec<Feed>,
    #[serde(default)]
    pub links: Vec<Link>,
    #[serde(default)]
    pub windings: Vec<Winding>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SystemFile {
    pub circuit: CircuitConfig,
    pub motion: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MotionSource {
    Board,
    Builtin,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ModelPin {
    pub repo: String,
    pub commit: String,
    pub mjcf: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HoldConfig {
    pub kp: f32,
    pub kd: f32,
    #[serde(default)]
    pub pose: BTreeMap<String, f32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BridgeConfig {
    pub can_port: u16,
    pub imu_port: u16,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MotionConfig {
    pub name: String,
    pub model: ModelPin,
    #[serde(default = "default_true")]
    pub fixed_base: bool,
    pub physics_hz: u32,
    pub rate_hz: u32,
    pub source: MotionSource,
    pub hold: HoldConfig,
    pub bridge: BridgeConfig,
}

fn default_true() -> bool {
    true
}

impl MotionConfig {
    pub fn validate(&self) -> Result<()> {
        if self.physics_hz == 0 || self.rate_hz == 0 {
            return Err(Error::Config(
                "physics_hz and rate_hz must be non-zero".into(),
            ));
        }
        if self.hold.kp < 0.0 || self.hold.kd < 0.0 {
            return Err(Error::Config("hold gains must be non-negative".into()));
        }
        for name in self.hold.pose.keys() {
            require_joint(name)?;
        }
        if self.model.commit.len() < 8 || self.model.mjcf.is_empty() {
            return Err(Error::Config(
                "motion.model needs a commit and an mjcf path".into(),
            ));
        }
        Ok(())
    }

    pub fn pose(&self, joint: &str) -> f32 {
        self.hold.pose.get(joint).copied().unwrap_or(0.0)
    }
}

pub fn require_joint(name: &str) -> Result<()> {
    if JOINT_NAMES.contains(&name) {
        Ok(())
    } else {
        Err(Error::Config(format!(
            "unknown joint `{name}` (expected one of the ROBOTO ORIGIN MJCF names)"
        )))
    }
}

#[derive(Debug, Clone)]
pub struct LoadedSystem {
    pub path: PathBuf,
    pub boards: Vec<Board>,
    pub circuit: CircuitConfig,
    pub motion: MotionConfig,
}

pub fn load_system(path: &Path) -> Result<LoadedSystem> {
    let text = fs::read_to_string(path).map_err(|error| Error::io(path, error))?;
    let file: SystemFile = serde_yaml_ng::from_str(&text)
        .map_err(|error| Error::Config(format!("{}: {error}", path.display())))?;
    let root = path.parent().unwrap_or_else(|| Path::new("."));
    let mut boards = Vec::new();
    for module in &file.circuit.modules {
        let board_path = root.join(&module.file);
        let board = load_board(&board_path)?;
        if board.id != module.id {
            return Err(Error::Config(format!(
                "{} id is `{}`, but the system lists it as `{}`",
                board_path.display(),
                board.id,
                module.id
            )));
        }
        boards.push(board);
    }
    let motion_path = root.join(&file.motion);
    let motion = load_motion(&motion_path)?;
    for winding in &file.circuit.windings {
        require_joint(&winding.joint)?;
        if winding.source.trim().is_empty()
            || winding.gear_ratio <= 0.0
            || winding.kt_nm_per_a <= 0.0
        {
            return Err(Error::Config(format!(
                "winding `{}` needs a source, a positive gear ratio and Kt",
                winding.joint
            )));
        }
    }
    Ok(LoadedSystem {
        path: path.to_path_buf(),
        boards,
        circuit: file.circuit,
        motion,
    })
}

pub fn load_board(path: &Path) -> Result<Board> {
    let text = fs::read_to_string(path).map_err(|error| Error::io(path, error))?;
    let board: Board = serde_yaml_ng::from_str(&text)
        .map_err(|error| Error::Config(format!("{}: {error}", path.display())))?;
    board.validate()?;
    Ok(board)
}

pub fn load_motion(path: &Path) -> Result<MotionConfig> {
    let text = fs::read_to_string(path).map_err(|error| Error::io(path, error))?;
    let motion: MotionConfig = serde_yaml_ng::from_str(&text)
        .map_err(|error| Error::Config(format!("{}: {error}", path.display())))?;
    motion.validate()?;
    Ok(motion)
}

pub fn configs_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../configs")
}
