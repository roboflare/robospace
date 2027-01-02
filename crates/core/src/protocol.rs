//! Wire types shared by the engine, the HTTP API and the web UI.

use serde::{Deserialize, Serialize};

pub const SCHEMA_VERSION: u32 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GuestPhase {
    Off,
    Booting,
    Ubuntu,
    Motion,
}

impl GuestPhase {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::Booting => "booting",
            Self::Ubuntu => "ubuntu",
            Self::Motion => "motion",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointState {
    pub name: String,
    pub position: f32,
    pub velocity: f32,
    pub torque: f32,
    /// `hold` until a CAN command arrives, then `board`.
    pub owner: String,
    pub current_a: Option<f32>,
    /// Damiao ERR nibble: 0 disabled, 1 enabled, 9 undervoltage.
    pub err: u8,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LinkSegment {
    pub name: String,
    pub from: [f32; 3],
    pub to: [f32; 3],
}

/// One MJCF body. `rotation` is row-major in the description frame (Z up).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyPose {
    pub name: String,
    pub position: [f32; 3],
    pub rotation: [f32; 9],
    /// Joint driven at this body origin, if the body is a motor link.
    pub joint: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NodeState {
    pub id: String,
    pub module: String,
    pub rail: String,
    pub voltage_v: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WireState {
    pub id: String,
    pub current_a: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SlotView {
    pub port_id: String,
    pub label: String,
    pub x_mm: f32,
    pub y_mm: f32,
    pub z_mm: f32,
    pub size_mm: [f32; 2],
    pub side: String,
    pub in_step: bool,
    /// Power rail this connector sits on. USB, HDMI and other data ports are empty.
    pub rail: Option<String>,
    /// Label origin in the 2D view, kept off the wire that leaves this connector.
    pub label_x_mm: f32,
    pub label_y_mm: f32,
    pub label_anchor: String,
    /// Wrapped connector name. Empty means the view should draw `label`.
    pub label_lines: Vec<String>,
    /// Board-millimetre step from one wrapped line to the next.
    pub label_step_mm: f32,
    /// Extra text reserved on the connector label, such as IMU USB status.
    #[serde(default)]
    pub layout_suffix: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ImuState {
    pub usb: String,
    pub status: String,
    pub position: [f32; 3],
    pub rotation: [f32; 9],
    pub gyro: [f32; 3],
    pub accel: [f32; 3],
    pub quat: [f32; 4],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraState {
    pub usb: String,
    pub status: String,
    pub position: [f32; 3],
    pub rotation: [f32; 9],
    pub width: u16,
    pub height: u16,
    pub size_mm: [f32; 3],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DepthFrame {
    pub status: String,
    pub width: u16,
    pub height: u16,
    pub seq: u32,
    pub millimetres: Vec<u16>,
}

impl DepthFrame {
    pub fn unavailable(status: &str) -> Self {
        Self {
            status: status.into(),
            width: 0,
            height: 0,
            seq: 0,
            millimetres: Vec::new(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ModuleView {
    pub id: String,
    pub name: String,
    pub kind: String,
    pub origin_mm: [f32; 2],
    pub origin_m: [f32; 3],
    pub size_mm: [f32; 3],
    pub slots: Vec<SlotView>,
    pub model_url: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneWire {
    pub id: String,
    pub kind: String,
    pub label: String,
    pub from_mm: [f32; 2],
    pub to_mm: [f32; 2],
    pub from_m: [f32; 3],
    pub to_m: [f32; 3],
    /// Orthogonal polyline that leaves each connector and stays outside the boards.
    pub path_mm: Vec<[f32; 2]>,
    pub path_m: Vec<[f32; 3]>,
    /// Wire caption, placed beside the polyline rather than on it.
    pub label_x_mm: f32,
    pub label_y_mm: f32,
    pub label_anchor: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeshView {
    pub body: String,
    pub url: String,
    #[serde(default = "mesh_scale")]
    pub scale: f32,
    #[serde(default = "mesh_kind")]
    pub kind: String,
}

fn mesh_scale() -> f32 {
    1.0
}

fn mesh_kind() -> String {
    "stl".into()
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneMotor {
    pub name: String,
    pub can: String,
    pub can_id: u16,
    pub master_id: u16,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Scene {
    pub schema: u32,
    pub robot: String,
    pub plant: String,
    pub can_path: String,
    pub mesh_status: String,
    pub board_models: String,
    pub modules: Vec<ModuleView>,
    pub wires: Vec<SceneWire>,
    pub joints: Vec<String>,
    pub motors: Vec<SceneMotor>,
    pub meshes: Vec<MeshView>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Snapshot {
    pub schema: u32,
    pub t: f64,
    pub plant: String,
    pub circuit_backend: String,
    pub can_path: String,
    pub guest: GuestPhase,
    pub paused: bool,
    pub serial_tail: String,
    pub serial_seq: u64,
    pub unmatched_can: u64,
    pub ssh: String,
    pub joints: Vec<JointState>,
    pub links: Vec<LinkSegment>,
    pub bodies: Vec<BodyPose>,
    pub nodes: Vec<NodeState>,
    pub wires: Vec<WireState>,
    pub joy: crate::joy::JoyState,
    pub imu: ImuState,
    pub camera: CameraState,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Health {
    pub ok: bool,
    pub plant: String,
    pub circuit_backend: String,
    pub guest: GuestPhase,
    pub ngspice: bool,
    pub message: String,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guest_phases_have_stable_names() {
        assert_eq!(GuestPhase::Off.as_str(), "off");
        assert_eq!(GuestPhase::Booting.as_str(), "booting");
        assert_eq!(GuestPhase::Ubuntu.as_str(), "ubuntu");
        assert_eq!(GuestPhase::Motion.as_str(), "motion");
        let frame = DepthFrame::unavailable("unavailable");
        assert_eq!(frame.status, "unavailable");
        assert_eq!(mesh_scale(), 1.0);
        assert_eq!(mesh_kind(), "stl");
        let camera = CameraState {
            usb: "usb3_3".into(),
            status: "online".into(),
            position: [0.0, 0.0, 0.0],
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            width: 480,
            height: 270,
            size_mm: [90.0, 25.0, 25.0],
        };
        assert_eq!(camera.size_mm[0], 90.0);
    }
}
