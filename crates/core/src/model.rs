//! YAML documents: board modules, interconnects, and the motion profile.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::error::{Error, Result};
use crate::joints::{joint_index, JOINT_COUNT, JOINT_NAMES};

pub const CAN_CHANNEL_NAMES: [&str; 4] = ["can0", "can1", "can2", "can3"];
pub const MASTER_ID_OFFSET: u16 = 16;
const CAN_ID_MAX: u16 = 0x7EF;
const MASTER_ID_MAX: u16 = 0x7FF;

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
    pub source: String,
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
    pub source: String,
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
    /// USB port on this board that the IMU cable uses. USB2CAN stays on `usb3_1`.
    pub usb: String,
    pub rate_hz: u32,
    pub source: String,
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
    /// Motor joints on `can0`–`can3`. The tri-in-one board uses this; the RDK
    /// X5 keeps the same map on `guest.can`.
    #[serde(default)]
    pub can: Vec<CanChannel>,
    #[serde(default)]
    pub sources: Vec<String>,
    #[serde(default)]
    pub notes: Vec<String>,
}

impl Board {
    /// Joints this board places on `can0`–`can3`, if it declares a map.
    pub fn motor_can(&self) -> Option<&[CanChannel]> {
        match &self.guest {
            Some(guest) if !guest.can.is_empty() => Some(&guest.can),
            _ if self.can.is_empty() => None,
            _ => Some(&self.can),
        }
    }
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
                if converter.source.trim().is_empty() {
                    return Err(Error::Config(format!(
                        "board `{}` rail `{}` converter is missing source",
                        self.id, rail.id
                    )));
                }
            }
        }
        if self.limits.source.trim().is_empty()
            || !self.limits.power_idle_w.is_finite()
            || !self.limits.power_peak_w.is_finite()
            || self.limits.power_idle_w < 0.0
            || self.limits.power_peak_w < 0.0
        {
            return Err(Error::Config(format!(
                "board `{}` limits need a source and finite non-negative power",
                self.id
            )));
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
            validate_can_map(&self.id, &guest.can)?;
            validate_imu_port(&self.id, &guest.imu, self)?;
        }
        if !self.can.is_empty() {
            validate_can_map(&self.id, &self.can)?;
        }
        if self
            .guest
            .as_ref()
            .is_some_and(|guest| !self.can.is_empty() && guest.can != self.can)
        {
            return Err(Error::Config(format!(
                "board `{}` guest.can and can list different joints",
                self.id
            )));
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
    pub source: String,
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
    pub joy_port: u16,
    #[serde(default = "default_depth_port")]
    pub depth_port: u16,
}

fn default_depth_port() -> u16 {
    8775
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
    #[serde(default)]
    pub imu: Option<ImuPort>,
    #[serde(default)]
    pub camera: Option<CameraPort>,
    pub motors: MotorTable,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CameraPort {
    /// USB port on the RDK X5. The circuit views mark this connector; they do
    /// not add a camera module or a USB polyline.
    pub usb: String,
    pub width: u16,
    pub height: u16,
    pub rate_hz: u32,
    pub size_mm: [f64; 3],
    pub hfov_deg: f64,
    pub vfov_deg: f64,
    pub source: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MotorIds {
    pub can_id: u16,
    pub master_id: u16,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MotorTable {
    pub source: String,
    pub joints: BTreeMap<String, MotorIds>,
}

/// One actuated joint as the CAN bridge sees it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MotorBinding {
    pub joint: String,
    pub index: usize,
    pub channel: u8,
    pub can: String,
    pub can_id: u16,
    pub master_id: u16,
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
        self.motors.validate()?;
        if let Some(imu) = &self.imu {
            if imu.baud == 0 || imu.rate_hz == 0 {
                return Err(Error::Config(
                    "robot IMU baud and rate_hz must be non-zero".into(),
                ));
            }
            if imu.usb.trim().is_empty()
                || imu.device.trim().is_empty()
                || imu.source.trim().is_empty()
            {
                return Err(Error::Config(
                    "robot IMU needs usb, device and source".into(),
                ));
            }
        }
        if let Some(camera) = &self.camera {
            if camera.usb.trim().is_empty() || camera.source.trim().is_empty() {
                return Err(Error::Config("robot camera needs usb and source".into()));
            }
            if camera.width == 0
                || camera.height == 0
                || camera.rate_hz == 0
                || camera.size_mm.iter().any(|value| *value <= 0.0)
                || camera.hfov_deg <= 0.0
                || camera.vfov_deg <= 0.0
            {
                return Err(Error::Config(
                    "robot camera needs a frame size, rate, body size and field of view".into(),
                ));
            }
            if self.imu.as_ref().is_some_and(|imu| imu.usb == camera.usb) {
                return Err(Error::Config(
                    "robot camera USB must not share the IMU USB port".into(),
                ));
            }
        }
        Ok(())
    }

    pub fn pose(&self, joint: &str) -> f32 {
        self.hold.pose.get(joint).copied().unwrap_or(0.0)
    }
}

fn validate_imu_port(board_id: &str, imu: &ImuPort, board: &Board) -> Result<()> {
    if imu.baud == 0 {
        return Err(Error::Config("IMU baud must be non-zero".into()));
    }
    if imu.rate_hz == 0 {
        return Err(Error::Config("IMU rate_hz must be non-zero".into()));
    }
    if imu.device.trim().is_empty() || imu.source.trim().is_empty() {
        return Err(Error::Config(format!(
            "board `{board_id}` IMU needs a device and a source"
        )));
    }
    let port = board.port(&imu.usb).ok_or_else(|| {
        Error::Config(format!(
            "board `{board_id}` IMU USB `{}` is not a port on that board",
            imu.usb
        ))
    })?;
    if port.kind != PortKind::Usb {
        return Err(Error::Config(format!(
            "board `{board_id}` IMU USB `{}` is not a USB port",
            imu.usb
        )));
    }
    Ok(())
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

pub fn validate_can_map(board_id: &str, channels: &[CanChannel]) -> Result<()> {
    if channels.len() != CAN_CHANNEL_NAMES.len() {
        return Err(Error::Config(format!(
            "board `{board_id}` needs four CAN channels"
        )));
    }
    let mut seen = BTreeMap::new();
    for (index, channel) in channels.iter().enumerate() {
        if channel.name != CAN_CHANNEL_NAMES[index] {
            return Err(Error::Config(format!(
                "board `{board_id}` CAN channel {index} must be `{}`",
                CAN_CHANNEL_NAMES[index]
            )));
        }
        for joint in &channel.joints {
            require_joint(joint)?;
            if seen.insert(joint.clone(), channel.name.clone()).is_some() {
                return Err(Error::Config(format!(
                    "board `{board_id}` lists joint `{joint}` on more than one CAN channel"
                )));
            }
        }
    }
    if seen.len() != JOINT_COUNT {
        let missing: Vec<_> = JOINT_NAMES
            .iter()
            .copied()
            .filter(|name| !seen.contains_key(*name))
            .collect();
        return Err(Error::Config(format!(
            "board `{board_id}` CAN map is missing joints: {}",
            missing.join(", ")
        )));
    }
    Ok(())
}

impl MotorTable {
    pub fn validate(&self) -> Result<()> {
        if self.source.trim().is_empty() {
            return Err(Error::Config("motors.source is required".into()));
        }
        if self.joints.len() != JOINT_COUNT {
            return Err(Error::Config(format!(
                "motors.joints has {} entries, expected {JOINT_COUNT}",
                self.joints.len()
            )));
        }
        for name in JOINT_NAMES {
            let ids = self
                .joints
                .get(name)
                .ok_or_else(|| Error::Config(format!("motors.joints is missing `{name}`")))?;
            if ids.can_id == 0 || ids.can_id > CAN_ID_MAX {
                return Err(Error::Config(format!(
                    "motor `{name}` can_id must be in 1..={CAN_ID_MAX}"
                )));
            }
            if ids.master_id == 0 || ids.master_id > MASTER_ID_MAX {
                return Err(Error::Config(format!(
                    "motor `{name}` master_id must be in 1..={MASTER_ID_MAX}"
                )));
            }
            if ids.master_id != ids.can_id + MASTER_ID_OFFSET {
                return Err(Error::Config(format!(
                    "motor `{name}` master_id must equal can_id + {MASTER_ID_OFFSET}"
                )));
            }
        }
        for name in self.joints.keys() {
            require_joint(name)?;
        }
        Ok(())
    }
}

pub fn can_path(boards: &[Board], links: &[Link]) -> String {
    if let Some(link) = links.iter().find(|link| link.kind == LinkKind::Data) {
        return link.from.module.clone();
    }
    if let Some(board) = boards.iter().find(|board| board.guest.is_some()) {
        return board.id.clone();
    }
    boards
        .iter()
        .find(|board| board.motor_can().is_some())
        .map(|board| board.id.clone())
        .unwrap_or_else(|| "rdk_x5".into())
}

pub fn resolve_can_map<'a>(boards: &'a [Board], path: &str) -> Result<&'a [CanChannel]> {
    let mut maps: Vec<(&str, &[CanChannel])> = Vec::new();
    for board in boards {
        if let Some(map) = board.motor_can() {
            maps.push((board.id.as_str(), map));
        }
    }
    if maps.len() >= 2 {
        let first = maps[0].1;
        for (id, map) in maps.iter().skip(1) {
            if *map != first {
                return Err(Error::Config(format!(
                    "CAN maps on `{}` and `{id}` do not match",
                    maps[0].0
                )));
            }
        }
    }
    boards
        .iter()
        .find(|board| board.id == path)
        .and_then(Board::motor_can)
        .ok_or_else(|| Error::Config(format!("CAN path `{path}` has no can0-can3 motor map")))
}

pub fn bind_motors(channels: &[CanChannel], motors: &MotorTable) -> Result<Vec<MotorBinding>> {
    let mut bindings = Vec::with_capacity(JOINT_COUNT);
    let mut can_ids: BTreeMap<(u8, u16), String> = BTreeMap::new();
    let mut master_ids: BTreeMap<(u8, u16), String> = BTreeMap::new();
    for (channel_index, channel) in channels.iter().enumerate() {
        let channel_id = u8::try_from(channel_index).unwrap_or(0);
        for joint in &channel.joints {
            let index = joint_index(joint)
                .ok_or_else(|| Error::Config(format!("unknown joint `{joint}`")))?;
            let ids = motors
                .joints
                .get(joint)
                .ok_or_else(|| Error::Config(format!("motors.joints is missing `{joint}`")))?;
            if let Some(other) = can_ids.insert((channel_id, ids.can_id), joint.clone()) {
                return Err(Error::Config(format!(
                    "CAN id {} is used by `{other}` and `{joint}` on {}",
                    ids.can_id, channel.name
                )));
            }
            if let Some(other) = master_ids.insert((channel_id, ids.master_id), joint.clone()) {
                return Err(Error::Config(format!(
                    "Master id {} is used by `{other}` and `{joint}` on {}",
                    ids.master_id, channel.name
                )));
            }
            if can_ids.contains_key(&(channel_id, ids.master_id)) {
                return Err(Error::Config(format!(
                    "Master id {} on {} equals a CAN id on the same channel",
                    ids.master_id, channel.name
                )));
            }
            if master_ids.contains_key(&(channel_id, ids.can_id)) {
                return Err(Error::Config(format!(
                    "CAN id {} on {} equals a Master id on the same channel",
                    ids.can_id, channel.name
                )));
            }
            bindings.push(MotorBinding {
                joint: joint.clone(),
                index,
                channel: channel_id,
                can: channel.name.clone(),
                can_id: ids.can_id,
                master_id: ids.master_id,
            });
        }
    }
    bindings.sort_by_key(|binding| binding.index);
    if bindings.len() != JOINT_COUNT {
        return Err(Error::Config(
            "CAN map does not cover every ROBOTO ORIGIN motor".into(),
        ));
    }
    motors.validate()?;
    Ok(bindings)
}

/// Default ROBOTO ORIGIN map: can0 left leg, can1 right leg and waist, can2
/// left arm, can3 right arm, CAN ids 1..23, Master ID = CAN ID + 16.
pub fn default_motor_bindings() -> Vec<MotorBinding> {
    let channels = [
        ("can0", &JOINT_NAMES[0..6]),
        ("can1", &JOINT_NAMES[6..13]),
        ("can2", &JOINT_NAMES[13..18]),
        ("can3", &JOINT_NAMES[18..23]),
    ];
    let mut bindings = Vec::with_capacity(JOINT_COUNT);
    for (channel, (name, joints)) in channels.iter().enumerate() {
        for joint in *joints {
            let index = joint_index(joint).unwrap_or(0);
            let can_id = u16::try_from(index + 1).unwrap_or(0);
            bindings.push(MotorBinding {
                joint: (*joint).into(),
                index,
                channel: u8::try_from(channel).unwrap_or(0),
                can: (*name).into(),
                can_id,
                master_id: can_id + MASTER_ID_OFFSET,
            });
        }
    }
    bindings.sort_by_key(|binding| binding.index);
    bindings
}

#[derive(Debug, Clone)]
pub struct LoadedSystem {
    pub path: PathBuf,
    pub boards: Vec<Board>,
    pub circuit: CircuitConfig,
    pub motion: MotionConfig,
    pub motors: Vec<MotorBinding>,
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
    let path_name = can_path(&boards, &file.circuit.links);
    let map = resolve_can_map(&boards, &path_name)?;
    let motors = bind_motors(map, &motion.motors)?;
    if let Some(robot_imu) = &motion.imu {
        if let Some(guest) = boards.iter().find_map(|board| board.guest.as_ref()) {
            if robot_imu.usb != guest.imu.usb
                || robot_imu.baud != guest.imu.baud
                || robot_imu.rate_hz != guest.imu.rate_hz
                || robot_imu.device != guest.imu.device
            {
                return Err(Error::Config(
                    "robot IMU USB, baud, rate and device must match the guest IMU".into(),
                ));
            }
        }
    }
    if let Some(camera) = &motion.camera {
        let port = boards
            .iter()
            .find_map(|board| board.port(&camera.usb).map(|port| (board, port)));
        if let Some((_, port)) = port {
            if port.kind != PortKind::Usb {
                return Err(Error::Config(format!(
                    "robot camera USB `{}` is not a USB port",
                    camera.usb
                )));
            }
        } else if boards.iter().any(|board| board.guest.is_some()) {
            return Err(Error::Config(format!(
                "robot camera USB `{}` is not a port on this circuit",
                camera.usb
            )));
        }
    }
    Ok(LoadedSystem {
        path: path.to_path_buf(),
        boards,
        circuit: file.circuit,
        motion,
        motors,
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
  - id: usb3_2
    kind: usb
    direction: out
    max_current_a: 1.0
    connector: USB
    source: test
limits:
  power_idle_w: 1.0
  power_peak_w: 2.0
  source: test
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
            "ssh_port: 2222\ncan_bitrate: 1\ncan: []\nimu: { baud: 1, device: /dev/ttyUSB0, usb: usb3_2, rate_hz: 500, source: test }\n",
        )
        .unwrap();
        assert_eq!(guest.cpu, "cortex-a55");
        assert_eq!(guest.memory_mb, 2048);
        let port: Port = serde_yaml_ng::from_str(
            "id: p\nkind: usb\ndirection: bidirectional\nmax_current_a: 1\nconnector: c\nsource: s\n",
        )
        .unwrap();
        assert_eq!(port.count, 1);
        let motion: MotionConfig = serde_yaml_ng::from_str(&format!(
            r#"
name: robot
model: {{ repo: r, commit: "12345678", mjcf: mjcf/rpo.xml }}
physics_hz: 10
rate_hz: 10
source: builtin
hold: {{ kp: 1.0, kd: 0.0, pose: {{ left_knee_joint: 0.2 }} }}
bridge: {{ can_port: 1, imu_port: 2, joy_port: 3 }}
{}
"#,
            motors_yaml()
        ))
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
                source: "test".into(),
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
        board.rails[1].converter.as_mut().unwrap().source.clear();
        assert!(board.validate().is_err());
        board.rails[1].converter.as_mut().unwrap().source = "test".into();
        board.limits.source.clear();
        assert!(board.validate().is_err());
        board.limits.source = "test".into();
        board.limits.power_idle_w = -1.0;
        assert!(board.validate().is_err());
        board.limits.power_idle_w = 1.0;
        board.limits.power_peak_w = -1.0;
        assert!(board.validate().is_err());
        board.limits.power_peak_w = 2.0;
        board.limits.power_idle_w = f64::NAN;
        assert!(board.validate().is_err());
        board.limits.power_idle_w = 1.0;
        board.limits.power_peak_w = f64::NAN;
        assert!(board.validate().is_err());
        board.limits.power_peak_w = 2.0;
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
            imu: test_imu(),
        });
        assert!(board.validate().is_err());
        board.guest.as_mut().unwrap().can = default_can_map();
        board.guest.as_mut().unwrap().can[0]
            .joints
            .retain(|joint| joint != "left_knee_joint");
        assert!(board.validate().is_err());
        board.guest.as_mut().unwrap().can = default_can_map();
        board.guest.as_mut().unwrap().can[1]
            .joints
            .push("left_knee_joint".into());
        assert!(board.validate().is_err());
        board.guest.as_mut().unwrap().can = default_can_map();
        board.guest.as_mut().unwrap().imu.baud = 0;
        assert!(board.validate().is_err());
        board.guest.as_mut().unwrap().imu.baud = 921_600;
        board.guest.as_mut().unwrap().imu.rate_hz = 0;
        assert!(board.validate().is_err());
        board.guest.as_mut().unwrap().imu.rate_hz = 500;
        board.guest.as_mut().unwrap().imu.source.clear();
        assert!(board.validate().is_err());
        board.guest.as_mut().unwrap().imu.source = "test".into();
        board.guest.as_mut().unwrap().imu.device.clear();
        assert!(board.validate().is_err());
        board.guest.as_mut().unwrap().imu.device = "/dev/ttyUSB0".into();
        board.guest.as_mut().unwrap().imu.usb = "missing".into();
        assert!(board.validate().is_err());
        board.guest.as_mut().unwrap().imu.usb = "port".into();
        assert!(board.validate().is_err());
        board.guest.as_mut().unwrap().imu.usb = "usb3_2".into();
        board.validate().unwrap();
        assert!(board.rail("rail").is_some());
        assert!(board.port("missing").is_none());

        let mut motion: MotionConfig = serde_yaml_ng::from_str(&format!(
            r#"
name: robot
model: {{ repo: r, commit: "12345678", mjcf: mjcf/rpo.xml }}
physics_hz: 10
rate_hz: 10
source: board
hold: {{ kp: 1.0, kd: 1.0 }}
bridge: {{ can_port: 1, imu_port: 2, joy_port: 3 }}
{}
"#,
            motors_yaml()
        ))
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
        motion.model.mjcf = "mjcf/rpo.xml".into();
        motion
            .motors
            .joints
            .get_mut("left_knee_joint")
            .unwrap()
            .master_id = 4;
        assert!(motion.validate().is_err());
        motion
            .motors
            .joints
            .get_mut("left_knee_joint")
            .unwrap()
            .master_id = 20;
        motion.motors.joints.remove("torso_joint");
        assert!(motion.validate().is_err());
        motion.motors = serde_yaml_ng::from_str::<MotionConfig>(&format!(
            r#"
name: robot
model: {{ repo: r, commit: "12345678", mjcf: mjcf/rpo.xml }}
physics_hz: 10
rate_hz: 10
source: board
hold: {{ kp: 1.0, kd: 1.0 }}
bridge: {{ can_port: 1, imu_port: 2, joy_port: 3 }}
{}
"#,
            motors_yaml()
        ))
        .unwrap()
        .motors;
        motion.imu = Some(test_imu());
        motion.validate().unwrap();
        motion.imu.as_mut().unwrap().baud = 0;
        assert!(motion.validate().is_err());
        motion.imu.as_mut().unwrap().baud = 921_600;
        motion.imu.as_mut().unwrap().rate_hz = 0;
        assert!(motion.validate().is_err());
        motion.imu.as_mut().unwrap().rate_hz = 500;
        motion.imu.as_mut().unwrap().source.clear();
        assert!(motion.validate().is_err());
        motion.imu.as_mut().unwrap().source = "test".into();
        motion.imu.as_mut().unwrap().usb.clear();
        assert!(motion.validate().is_err());
        motion.imu.as_mut().unwrap().usb = "usb3_2".into();
        motion.imu.as_mut().unwrap().device.clear();
        assert!(motion.validate().is_err());
        motion.imu.as_mut().unwrap().device = "/dev/ttyUSB0".into();
        motion.camera = Some(CameraPort {
            usb: "usb3_3".into(),
            width: 480,
            height: 270,
            rate_hz: 60,
            size_mm: [90.0, 25.0, 25.0],
            hfov_deg: 87.0,
            vfov_deg: 58.0,
            source: "test".into(),
        });
        motion.validate().unwrap();
        motion.camera.as_mut().unwrap().usb.clear();
        assert!(motion.validate().is_err());
        motion.camera.as_mut().unwrap().usb = "usb3_3".into();
        motion.camera.as_mut().unwrap().source.clear();
        assert!(motion.validate().is_err());
        motion.camera.as_mut().unwrap().source = "test".into();
        motion.camera.as_mut().unwrap().width = 0;
        assert!(motion.validate().is_err());
        motion.camera.as_mut().unwrap().width = 480;
        motion.camera.as_mut().unwrap().usb = "usb3_2".into();
        assert!(motion.validate().is_err());
        assert_eq!(default_depth_port(), 8775);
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
        fs::write(
            root.join("board.yaml"),
            format!("{}\n{}", board_yaml(), can_yaml()),
        )
        .unwrap();
        fs::write(
            root.join("motion.yaml"),
            format!(
                r#"
name: robot
model: {{ repo: r, commit: "12345678", mjcf: mjcf/rpo.xml }}
physics_hz: 10
rate_hz: 10
source: builtin
hold: {{ kp: 1.0, kd: 1.0 }}
bridge: {{ can_port: 1, imu_port: 2, joy_port: 3 }}
{}
"#,
                motors_yaml()
            ),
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
        let loaded = load_system(&root.join("system.yaml")).unwrap();
        assert_eq!(loaded.motors.len(), JOINT_COUNT);
        assert_eq!(loaded.motors[3].can_id, 4);
        assert_eq!(loaded.motors[3].master_id, 20);
        let _ = fs::remove_dir_all(&root);
    }

    fn test_imu() -> ImuPort {
        ImuPort {
            baud: 921_600,
            device: "/dev/ttyUSB0".into(),
            usb: "usb3_2".into(),
            rate_hz: 500,
            source: "test".into(),
        }
    }

    fn default_can_map() -> Vec<CanChannel> {
        vec![
            CanChannel {
                name: "can0".into(),
                joints: JOINT_NAMES[0..6]
                    .iter()
                    .map(|name| (*name).into())
                    .collect(),
            },
            CanChannel {
                name: "can1".into(),
                joints: JOINT_NAMES[6..13]
                    .iter()
                    .map(|name| (*name).into())
                    .collect(),
            },
            CanChannel {
                name: "can2".into(),
                joints: JOINT_NAMES[13..18]
                    .iter()
                    .map(|name| (*name).into())
                    .collect(),
            },
            CanChannel {
                name: "can3".into(),
                joints: JOINT_NAMES[18..23]
                    .iter()
                    .map(|name| (*name).into())
                    .collect(),
            },
        ]
    }

    fn can_yaml() -> String {
        let mut text = String::from("can:\n");
        for channel in default_can_map() {
            text.push_str(&format!("  - name: {}\n    joints:\n", channel.name));
            for joint in channel.joints {
                text.push_str(&format!("      - {joint}\n"));
            }
        }
        text
    }

    fn motors_yaml() -> String {
        let mut text = String::from("motors:\n  source: test\n  joints:\n");
        for (index, name) in JOINT_NAMES.iter().enumerate() {
            let can_id = index + 1;
            text.push_str(&format!(
                "    {name}: {{ can_id: {can_id}, master_id: {} }}\n",
                can_id + 16
            ));
        }
        text
    }

    #[test]
    fn default_system_binds_every_motor_and_rejects_bad_ids() {
        let default = load_system(&configs_dir().join("default.yaml")).unwrap();
        assert_eq!(default.motors.len(), JOINT_COUNT);
        assert_eq!(can_path(&default.boards, &default.circuit.links), "tri_one");
        assert_eq!(
            default
                .boards
                .iter()
                .find(|board| board.id == "rdk_x5")
                .unwrap()
                .guest
                .as_ref()
                .unwrap()
                .imu
                .usb,
            "usb3_2"
        );
        assert_eq!(default.motion.imu.as_ref().unwrap().usb, "usb3_2");
        assert_eq!(default.motion.camera.as_ref().unwrap().usb, "usb3_3");
        assert_eq!(default.motion.bridge.depth_port, 8775);
        assert_eq!(default.circuit.modules.len(), 3);
        assert!(default
            .circuit
            .links
            .iter()
            .all(|link| link.id != "usb_imu"));
        assert_eq!(default.motors[0].can, "can0");
        assert_eq!(default.motors[0].can_id, 1);
        assert_eq!(default.motors[0].master_id, 17);
        assert_eq!(default.motors[9].can, "can1");
        assert_eq!(default.motors[9].joint, "right_knee_joint");
        assert_eq!(default.motors[12].joint, "torso_joint");
        for motor in &default.motors {
            assert_eq!(motor.master_id, motor.can_id + MASTER_ID_OFFSET);
        }

        let lone = load_system(&configs_dir().join("examples/rdk_x5_only.yaml")).unwrap();
        assert_eq!(can_path(&lone.boards, &lone.circuit.links), "rdk_x5");
        assert_eq!(lone.motors[9].can, "can1");
        assert_eq!(lone.motion.camera.as_ref().unwrap().usb, "usb3_3");

        let root =
            std::env::temp_dir().join(format!("robospace-imu-mismatch-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(&root).unwrap();
        fs::write(
            root.join("board.yaml"),
            format!(
                "{}\n{}\nguest:\n  ssh_port: 2222\n  can_bitrate: 1\n  imu: {{ baud: 921600, device: /dev/ttyUSB0, usb: usb3_2, rate_hz: 500, source: test }}\n  can:\n",
                board_yaml(),
                can_yaml()
            ) + &default_can_map()
                .iter()
                .map(|channel| {
                    let mut block = format!("    - name: {}\n      joints:\n", channel.name);
                    for joint in &channel.joints {
                        block.push_str(&format!("        - {joint}\n"));
                    }
                    block
                })
                .collect::<String>(),
        )
        .unwrap();
        fs::write(
            root.join("motion.yaml"),
            format!(
                r#"
name: robot
model: {{ repo: r, commit: "12345678", mjcf: mjcf/rpo.xml }}
physics_hz: 10
rate_hz: 10
source: builtin
hold: {{ kp: 1.0, kd: 1.0 }}
bridge: {{ can_port: 1, imu_port: 2, joy_port: 3 }}
imu: {{ usb: usb3_1, baud: 921600, rate_hz: 500, device: /dev/ttyUSB0, source: test }}
{}
"#,
                motors_yaml()
            ),
        )
        .unwrap();
        fs::write(
            root.join("system.yaml"),
            r#"
circuit:
  modules:
    - { id: tiny, file: board.yaml }
  feeds:
    - { module: tiny, port: port, voltage_v: 5.0, source: test }
motion: motion.yaml
"#,
        )
        .unwrap();
        let mismatch = load_system(&root.join("system.yaml"))
            .unwrap_err()
            .to_string();
        assert!(mismatch.contains("must match"), "{mismatch}");

        fs::write(
            root.join("board.yaml"),
            format!("{}\n{}", board_yaml(), can_yaml()),
        )
        .unwrap();
        let guestless = load_system(&root.join("system.yaml")).unwrap();
        assert!(guestless.boards[0].guest.is_none());
        assert_eq!(guestless.motion.imu.as_ref().unwrap().usb, "usb3_1");
        let _ = fs::remove_dir_all(&root);

        let mut motors = default.motion.motors.clone();
        motors.joints.get_mut("right_knee_joint").unwrap().can_id = 7;
        motors.joints.get_mut("right_knee_joint").unwrap().master_id = 23;
        let error = bind_motors(
            default
                .boards
                .iter()
                .find(|board| board.id == "tri_one")
                .unwrap()
                .motor_can()
                .unwrap(),
            &motors,
        )
        .unwrap_err()
        .to_string();
        assert!(error.contains("CAN id"), "{error}");
    }

    #[test]
    fn remaining_board_and_motor_errors_are_reported() {
        let default = load_system(&configs_dir().join("default.yaml")).unwrap();
        let rdk = default
            .boards
            .iter()
            .find(|board| board.id == "rdk_x5")
            .unwrap();
        assert!(rdk.motor_can().is_some());
        assert!(!rdk.guest.as_ref().unwrap().can.is_empty());

        let mut board = parse(board_yaml());
        board.visual = Some(Visual {
            outline_mm: [10.0, 10.0],
            thickness_mm: 1.0,
            mount_holes: Vec::new(),
            slots: vec![VisualSlot {
                port_id: "port".into(),
                x_mm: 0.0,
                y_mm: 0.0,
                side: BoardSide::Top,
                size_mm: [1.0, 1.0],
                label: "port".into(),
                in_step: true,
                source: String::new(),
            }],
            source: "test".into(),
            notes: Vec::new(),
        });
        let error = board.validate().unwrap_err().to_string();
        assert!(error.contains("STEP"), "{error}");

        board = parse(board_yaml());
        board.guest = Some(GuestConfig {
            ssh_port: 2222,
            cpu: default_cpu(),
            memory_mb: 2048,
            can_bitrate: 1,
            can: default_can_map(),
            imu: test_imu(),
        });
        board.can = default_can_map();
        board.can[0].joints.swap(0, 1);
        let error = board.validate().unwrap_err().to_string();
        assert!(error.contains("different joints"), "{error}");

        let mut channels = default_can_map();
        channels[0].name = "can9".into();
        let error = validate_can_map("tiny", &channels).unwrap_err().to_string();
        assert!(error.contains("must be"), "{error}");

        let mut motors = default.motion.motors.clone();
        motors.source.clear();
        assert!(motors
            .validate()
            .unwrap_err()
            .to_string()
            .contains("source"));
        motors = default.motion.motors.clone();
        motors.joints.get_mut("left_knee_joint").unwrap().can_id = 0;
        assert!(motors
            .validate()
            .unwrap_err()
            .to_string()
            .contains("can_id"));
        motors = default.motion.motors.clone();
        motors.joints.get_mut("left_knee_joint").unwrap().master_id = 0x800;
        assert!(motors
            .validate()
            .unwrap_err()
            .to_string()
            .contains("master_id"));
        motors = default.motion.motors.clone();
        let ids = motors.joints.remove("torso_joint").unwrap();
        motors.joints.insert("not_a_joint".into(), ids);
        assert!(motors
            .validate()
            .unwrap_err()
            .to_string()
            .contains("missing"));

        let mut other = rdk.clone();
        other.id = "other".into();
        other.guest.as_mut().unwrap().can[0].joints.swap(0, 1);
        let error = resolve_can_map(&[rdk.clone(), other], "rdk_x5")
            .unwrap_err()
            .to_string();
        assert!(error.contains("do not match"), "{error}");
        let battery = default
            .boards
            .iter()
            .find(|board| board.id == "battery")
            .unwrap()
            .clone();
        assert!(resolve_can_map(&[battery], "battery")
            .unwrap_err()
            .to_string()
            .contains("no can0-can3"));

        let map = rdk.motor_can().unwrap();
        let mut unknown = map.to_vec();
        unknown[0].joints[0] = "not_a_joint".into();
        assert!(bind_motors(&unknown, &default.motion.motors)
            .unwrap_err()
            .to_string()
            .contains("unknown joint"));
        let mut missing = default.motion.motors.clone();
        missing.joints.remove("left_thigh_yaw_joint");
        assert!(bind_motors(map, &missing)
            .unwrap_err()
            .to_string()
            .contains("missing"));
        let mut masters = default.motion.motors.clone();
        masters
            .joints
            .get_mut("left_thigh_roll_joint")
            .unwrap()
            .master_id = masters.joints["left_thigh_yaw_joint"].master_id;
        assert!(bind_motors(map, &masters)
            .unwrap_err()
            .to_string()
            .contains("Master id"));
        let mut collide = default.motion.motors.clone();
        collide
            .joints
            .get_mut("left_thigh_roll_joint")
            .unwrap()
            .can_id = 17;
        collide
            .joints
            .get_mut("left_thigh_roll_joint")
            .unwrap()
            .master_id = 33;
        let error = bind_motors(map, &collide).unwrap_err().to_string();
        assert!(error.contains("equals a Master id"), "{error}");
        collide = default.motion.motors.clone();
        collide
            .joints
            .get_mut("left_thigh_roll_joint")
            .unwrap()
            .master_id = 1;
        let error = bind_motors(map, &collide).unwrap_err().to_string();
        assert!(error.contains("equals a CAN id"), "{error}");
        let short = vec![CanChannel {
            name: "can0".into(),
            joints: vec!["left_thigh_yaw_joint".into()],
        }];
        assert!(bind_motors(&short, &default.motion.motors)
            .unwrap_err()
            .to_string()
            .contains("every ROBOTO ORIGIN motor"));
        assert_eq!(can_path(std::slice::from_ref(rdk), &[]), "rdk_x5");
        let lone_board = parse(board_yaml());
        assert_eq!(can_path(&[lone_board], &[]), "rdk_x5");
    }

    #[test]
    fn camera_usb_must_be_a_free_usb_port() {
        let root =
            std::env::temp_dir().join(format!("robospace-camera-usb-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(root.join("boards")).unwrap();
        fs::create_dir_all(root.join("robots")).unwrap();
        fs::write(
            root.join("boards/rdk_x5.yaml"),
            fs::read_to_string(configs_dir().join("boards/rdk_x5.yaml")).unwrap(),
        )
        .unwrap();
        let motion = fs::read_to_string(configs_dir().join("robots/roboto_origin.yaml")).unwrap();
        fs::write(root.join("robots/roboto_origin.yaml"), &motion).unwrap();
        fs::write(
            root.join("system.yaml"),
            "circuit:\n  modules:\n    - { id: rdk_x5, file: boards/rdk_x5.yaml }\n  feeds:\n    - { module: rdk_x5, port: usbc_power, voltage_v: 5.0, source: test }\nmotion: robots/roboto_origin.yaml\n",
        )
        .unwrap();
        load_system(&root.join("system.yaml")).unwrap();

        fs::write(
            root.join("robots/roboto_origin.yaml"),
            motion.replace("usb: usb3_3", "usb: missing"),
        )
        .unwrap();
        let missing = load_system(&root.join("system.yaml"))
            .unwrap_err()
            .to_string();
        assert!(missing.contains("not a port"), "{missing}");

        fs::write(
            root.join("robots/roboto_origin.yaml"),
            motion.replace("usb: usb3_3", "usb: hdmi"),
        )
        .unwrap();
        let hdmi = load_system(&root.join("system.yaml"))
            .unwrap_err()
            .to_string();
        assert!(hdmi.contains("not a USB"), "{hdmi}");

        fs::write(
            root.join("robots/roboto_origin.yaml"),
            motion.replace("usb: usb3_3", "usb: usb3_2"),
        )
        .unwrap();
        let shared = load_system(&root.join("system.yaml"))
            .unwrap_err()
            .to_string();
        assert!(shared.contains("must not share"), "{shared}");

        fs::write(
            root.join("system.yaml"),
            format!(
                "circuit:\n  modules:\n    - {{ id: battery, file: {} }}\n    - {{ id: tri_one, file: {} }}\n  feeds:\n    - module: battery\n      port: xt60\n      voltage_v: 48.0\n      source: test\n  links:\n    - id: battery_xt60\n      kind: power\n      from: {{ module: battery, port: xt60 }}\n      to: {{ module: tri_one, port: xt60_in }}\n      resistance_ohm: 0.02\n      source: test\nmotion: {}\n",
                configs_dir().join("boards/battery.yaml").display(),
                configs_dir().join("boards/tri_one.yaml").display(),
                configs_dir().join("robots/roboto_origin.yaml").display()
            ),
        )
        .unwrap();
        fs::write(root.join("robots/roboto_origin.yaml"), &motion).unwrap();
        load_system(&root.join("system.yaml")).unwrap();
        let _ = fs::remove_dir_all(&root);
    }
}
