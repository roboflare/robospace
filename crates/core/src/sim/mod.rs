//! Simulation: robot description, terrain, physics backends and the engine.

pub mod engine;
pub mod kinematics;
#[cfg(feature = "mujoco")]
pub mod mujoco;
pub mod robot;
pub mod scenario;
pub mod terrain;

pub use engine::{Engine, EngineConfig, RunReport};
#[cfg(feature = "mujoco")]
pub use mujoco::{MujocoOptions, MujocoSim};
pub use robot::{Joint, Link, MotorBinding, RobotModel};
pub use scenario::{Scenario, ScenarioSpec, run};
pub use terrain::TerrainSpec;

/// One contact reported by a physics backend.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ContactPoint {
    /// World-frame contact position, m.
    pub position: [f32; 3],
    /// Normal force, N.
    pub normal_force: f32,
    /// Penetration depth, m (negative when separated).
    pub depth: f32,
    /// Geom indices in the physics model; both are `usize::MAX` for backends
    /// that do not expose geometry.
    pub geom1: usize,
    pub geom2: usize,
    /// True when one of the geoms belongs to the static environment, i.e. this
    /// is a foot/body contact with the ground rather than a self collision.
    pub with_world: bool,
}

impl Default for ContactPoint {
    fn default() -> Self {
        Self {
            position: [0.0; 3],
            normal_force: 0.0,
            depth: 0.0,
            geom1: usize::MAX,
            geom2: usize::MAX,
            with_world: false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_default_contact_names_no_geometry() {
        let contact = ContactPoint::default();
        assert_eq!(contact.position, [0.0; 3]);
        assert_eq!(contact.normal_force, 0.0);
        assert_eq!(contact.depth, 0.0);
        assert_eq!(contact.geom1, usize::MAX);
        assert_eq!(contact.geom2, usize::MAX);
        assert!(!contact.with_world);
    }
}
