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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guest_phases_have_stable_names() {
        assert_eq!(GuestPhase::Off.as_str(), "off");
        assert_eq!(GuestPhase::Booting.as_str(), "booting");
        assert_eq!(GuestPhase::Ubuntu.as_str(), "ubuntu");
        assert_eq!(GuestPhase::Motion.as_str(), "motion");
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
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeshView {
    pub body: String,
    pub url: String,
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
    pub serial_tail: String,
    pub ssh: String,
    pub joints: Vec<JointState>,
    pub links: Vec<LinkSegment>,
    pub bodies: Vec<BodyPose>,
    pub nodes: Vec<NodeState>,
    pub wires: Vec<WireState>,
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
