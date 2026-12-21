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
    /// A connector that is drawn and budgeted, with no switched PHY in the netlist.
    Io,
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
            Self::Io => "io",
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

/// Which face of the board the connector sits on. `top` is the component side.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BoardSide {
    Top,
    Bottom,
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
    /// An unfed, unlinked power input is allowed. Used for the tri-in-one rear switch.
    #[serde(default)]
    pub optional: bool,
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
    /// Millimetres from the outline center. `+x` follows `outline_mm[0]`.
    pub x_mm: f64,
    /// Millimetres from the outline center. `+y` follows `outline_mm[1]`.
    pub y_mm: f64,
    pub side: BoardSide,
    pub size_mm: [f64; 2],
    pub label: String,
    /// The cached PCB STEP already contains this connector solid.
    #[serde(default)]
    pub in_step: bool,
    #[serde(default)]
    pub source: String,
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
            let half_w = visual.outline_mm[0] / 2.0 + 20.0;
            let half_h = visual.outline_mm[1] / 2.0 + 20.0;
            for slot in &visual.slots {
                if !slot.x_mm.is_finite()
                    || !slot.y_mm.is_finite()
                    || slot.x_mm.abs() > half_w
                    || slot.y_mm.abs() > half_h
                    || slot.size_mm[0] <= 0.0
                    || slot.size_mm[1] <= 0.0
                {
                    return Err(Error::Config(format!(
                        "board `{}` slot `{}` is outside the outline or has no size",
                        self.id, slot.port_id
                    )));
                }
                if !self.ports.iter().any(|port| port.id == slot.port_id) {
                    return Err(Error::Config(format!(
                        "board `{}` slot references unknown port `{}`",
                        self.id, slot.port_id
                    )));
                }
                if slot.in_step && slot.source.trim().is_empty() {
                    return Err(Error::Config(format!(
                        "board `{}` slot `{}` is marked in the STEP and needs a source",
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
    let root = parent_or_dot(path);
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
    let text = crate::error::adapt_io_value(fs::read_to_string(path), path)?;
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

fn parent_or_dot(path: &Path) -> &Path {
    path.parent().unwrap_or_else(|| Path::new("."))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn board_yaml() -> &'static str {
        r#"
id: tiny
name: tiny
kind: compute
dimensions_mm: [10.0, 20.0, 3.0]
rails:
  - id: rail
    voltage_v: 5.0
    max_current_a: 1.0
    source: test
ports:
  - id: port
    kind: power_in
    direction: in
    rail: rail
    max_current_a: 1.0
    connector: test
    source: test
limits:
  power_idle_w: 1.0
  power_peak_w: 2.0
sources: [test]
"#
    }

    fn parse(yaml: &str) -> Board {
        serde_yaml_ng::from_str(yaml).unwrap()
    }

    #[test]
    fn names_defaults_and_parents() {
        for kind in [BoardKind::Compute, BoardKind::PowerHub, BoardKind::Battery] {
            assert!(!kind.as_str().is_empty());
        }
        for kind in [
            PortKind::PowerIn,
            PortKind::PowerOut,
            PortKind::Usb,
            PortKind::Can,
            PortKind::Ethernet,
            PortKind::Debug,
            PortKind::Fan,
            PortKind::Io,
        ] {
            assert!(!kind.as_str().is_empty());
        }
        assert_eq!(default_cpu(), "cortex-a55");
        assert_eq!(default_memory(), 2048);
        assert_eq!(one(), 1);
        assert!(default_true());
        assert_eq!(parent_or_dot(Path::new("a/b")), Path::new("a"));
        assert_eq!(parent_or_dot(Path::new("")), Path::new("."));
        assert!(configs_dir().join("default.yaml").is_file());
        assert!(require_joint("left_knee_joint").is_ok());
        assert!(require_joint("nope").is_err());

        let guest: GuestConfig = serde_yaml_ng::from_str(
            "ssh_port: 2222\ncan_bitrate: 1\ncan: []\nimu: { baud: 1, device: /dev/ttyUSB0 }\n",
        )
        .unwrap();
        assert_eq!(guest.cpu, "cortex-a55");
        assert_eq!(guest.memory_mb, 2048);
        let port: Port = serde_yaml_ng::from_str(
            "id: p\nkind: usb\ndirection: bidirectional\nmax_current_a: 1\nconnector: c\nsource: s\n",
        )
        .unwrap();
        assert_eq!(port.count, 1);
        let motion: MotionConfig = serde_yaml_ng::from_str(
            r#"
name: robot
model: { repo: r, commit: "12345678", mjcf: mjcf/rpo.xml }
physics_hz: 10
rate_hz: 10
source: builtin
hold: { kp: 1.0, kd: 0.0, pose: { left_knee_joint: 0.2 } }
bridge: { can_port: 1, imu_port: 2 }
"#,
        )
        .unwrap();
        assert!(motion.fixed_base);
        assert!((motion.pose("left_knee_joint") - 0.2).abs() < 1e-6);
        assert_eq!(motion.pose("missing"), 0.0);
        motion.validate().unwrap();
    }

    #[test]
    fn board_and_motion_validation_reports_each_problem() {
        let mut board = parse(board_yaml());
        board.validate().unwrap();
        board.id.clear();
        assert!(board.validate().is_err());
        board = parse(board_yaml());
        board.rails[0].voltage_v = f64::NAN;
        assert!(board.validate().is_err());
        board.rails[0].voltage_v = -1.0;
        assert!(board.validate().is_err());
        board = parse(board_yaml());
        board.rails[0].parent = Some("missing".into());
        assert!(board.validate().is_err());
        board = parse(board_yaml());
        board.rails.push(Rail {
            id: "buck".into(),
            voltage_v: 5.0,
            max_current_a: 1.0,
            parent: None,
            converter: Some(Converter {
                efficiency: 0.9,
                max_current_a: 1.0,
            }),
            source: "test".into(),
        });
        assert!(board.validate().is_err());
        board.rails[1].parent = Some("rail".into());
        board.rails[1].converter.as_mut().unwrap().efficiency = 0.0;
        assert!(board.validate().is_err());
        board.rails[1].converter.as_mut().unwrap().efficiency = 1.2;
        assert!(board.validate().is_err());
        board.rails[1].converter.as_mut().unwrap().efficiency = 1.0;
        board.validate().unwrap();
        board.ports[0].source.clear();
        assert!(board.validate().is_err());
        board = parse(board_yaml());
        board.ports[0].rail = None;
        assert!(board.validate().is_err());
        board.ports[0].rail = Some("missing".into());
        assert!(board.validate().is_err());
        board = parse(board_yaml());
        board.visual = Some(Visual {
            outline_mm: [10.0, 10.0],
            thickness_mm: 1.0,
            mount_holes: Vec::new(),
            slots: Vec::new(),
            source: " ".into(),
            notes: Vec::new(),
        });
        assert!(board.validate().is_err());
        board.visual.as_mut().unwrap().source = "test".into();
        board.visual.as_mut().unwrap().slots.push(VisualSlot {
            port_id: "port".into(),
            x_mm: 80.0,
            y_mm: 0.0,
            side: BoardSide::Top,
            size_mm: [1.0, 1.0],
            label: "x".into(),
            in_step: false,
            source: String::new(),
        });
        assert!(board.validate().is_err());
        board.visual.as_mut().unwrap().slots[0].x_mm = 0.0;
        board.visual.as_mut().unwrap().slots[0].port_id = "missing".into();
        assert!(board.validate().is_err());
        board.visual.as_mut().unwrap().slots[0].port_id = "port".into();
        board.guest = Some(GuestConfig {
            ssh_port: 2222,
            cpu: default_cpu(),
            memory_mb: 2048,
            can_bitrate: 1,
            can: vec![CanChannel {
                name: "can0".into(),
                joints: vec!["not-a-joint".into()],
            }],
            imu: ImuPort {
                baud: 1,
                device: "/dev/ttyUSB0".into(),
            },
        });
        assert!(board.validate().is_err());
        board.guest.as_mut().unwrap().can[0].joints.clear();
        assert!(board.validate().is_err());
        board.guest.as_mut().unwrap().can = vec![
            CanChannel {
                name: "can0".into(),
                joints: vec!["left_knee_joint".into()],
            };
            4
        ];
        board.guest.as_mut().unwrap().imu.baud = 0;
        assert!(board.validate().is_err());
        board.guest.as_mut().unwrap().imu.baud = 921_600;
        board.validate().unwrap();
        assert!(board.rail("rail").is_some());
        assert!(board.port("missing").is_none());

        let mut motion: MotionConfig = serde_yaml_ng::from_str(
            r#"
name: robot
model: { repo: r, commit: "12345678", mjcf: mjcf/rpo.xml }
physics_hz: 10
rate_hz: 10
source: board
hold: { kp: 1.0, kd: 1.0 }
bridge: { can_port: 1, imu_port: 2 }
"#,
        )
        .unwrap();
        motion.rate_hz = 0;
        assert!(motion.validate().is_err());
        motion.rate_hz = 10;
        motion.hold.kp = -1.0;
        assert!(motion.validate().is_err());
        motion.hold.kp = 1.0;
        motion.hold.pose.insert("nope".into(), 1.0);
        assert!(motion.validate().is_err());
        motion.hold.pose.clear();
        motion.model.commit = "short".into();
        assert!(motion.validate().is_err());
        motion.model.commit = "12345678".into();
        motion.model.mjcf.clear();
        assert!(motion.validate().is_err());
    }

    #[test]
    fn load_system_reports_io_yaml_identity_and_windings() {
        assert!(load_system(Path::new("/no/such.yaml")).is_err());
        let root = std::env::temp_dir().join(format!("robospace-model-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(&root).unwrap();
        fs::write(root.join("bad.yaml"), b"[").unwrap();
        assert!(load_board(&root.join("bad.yaml")).is_err());
        assert!(load_motion(&root.join("missing.yaml")).is_err());
        assert!(load_board(&root.join("missing.yaml")).is_err());
        fs::write(root.join("bad-motion.yaml"), b"[\n").unwrap();
        assert!(load_motion(&root.join("bad-motion.yaml")).is_err());
        fs::write(root.join("board.yaml"), board_yaml()).unwrap();
        fs::write(
            root.join("motion.yaml"),
            r#"
name: robot
model: { repo: r, commit: "12345678", mjcf: mjcf/rpo.xml }
physics_hz: 10
rate_hz: 10
source: builtin
hold: { kp: 1.0, kd: 1.0 }
bridge: { can_port: 1, imu_port: 2 }
"#,
        )
        .unwrap();
        fs::write(root.join("system.yaml"), "circuit: [\n").unwrap();
        assert!(load_system(&root.join("system.yaml")).is_err());
        fs::write(
            root.join("system.yaml"),
            "circuit:\n  modules:\n    - { id: other, file: board.yaml }\nmotion: motion.yaml\n",
        )
        .unwrap();
        assert!(load_system(&root.join("system.yaml"))
            .unwrap_err()
            .to_string()
            .contains("id"));
        fs::write(
            root.join("system.yaml"),
            r#"
circuit:
  modules:
    - { id: tiny, file: board.yaml }
  feeds:
    - { module: tiny, port: port, voltage_v: 5.0, source: test }
  windings:
    - joint: left_knee_joint
      resistance_ohm: 1
      inductance_h: 0.001
      ke_v_s_per_rad: 0.1
      kt_nm_per_a: 0.1
      gear_ratio: 1
      max_current_a: 1
      kp_v: 1
      source: " "
motion: motion.yaml
"#,
        )
        .unwrap();
        assert!(load_system(&root.join("system.yaml")).is_err());
        let winding = |joint: &str, gear: &str, kt: &str, source: &str| {
            format!(
                r#"
circuit:
  modules:
    - {{ id: tiny, file: board.yaml }}
  feeds:
    - {{ module: tiny, port: port, voltage_v: 5.0, source: test }}
  windings:
    - joint: {joint}
      resistance_ohm: 1
      inductance_h: 0.001
      ke_v_s_per_rad: 0.1
      kt_nm_per_a: {kt}
      gear_ratio: {gear}
      max_current_a: 1
      kp_v: 1
      source: {source}
motion: motion.yaml
"#
            )
        };
        fs::write(
            root.join("system.yaml"),
            winding("left_knee_joint", "0", "0.1", "test"),
        )
        .unwrap();
        assert!(load_system(&root.join("system.yaml")).is_err());
        fs::write(
            root.join("system.yaml"),
            winding("left_knee_joint", "1", "0", "test"),
        )
        .unwrap();
        assert!(load_system(&root.join("system.yaml")).is_err());
        fs::write(
            root.join("system.yaml"),
            winding("not-a-joint", "1", "0.1", "test"),
        )
        .unwrap();
        assert!(load_system(&root.join("system.yaml")).is_err());
        fs::write(
            root.join("system.yaml"),
            winding("left_knee_joint", "1", "0.1", "test"),
        )
        .unwrap();
        assert_eq!(
            load_system(&root.join("system.yaml")).unwrap().boards[0].id,
            "tiny"
        );
        let _ = fs::remove_dir_all(&root);
    }
}
