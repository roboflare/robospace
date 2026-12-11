//! Joint-space PD control.
//!
//! `τ = kp · (target − q) − kd · q̇`, clamped to the torque the DM motor can
//! actually deliver. Gains, default pose and joint limits come from the policy
//! spec, so the simulator uses exactly the numbers the deploy stack uses.

use std::str::FromStr;

use crate::config::PolicySpec;
use crate::sim::robot::RobotModel;
use crate::{Error, JOINT_COUNT, Result};

/// How a joint target reaches the motor.
///
/// The deploy stack sends MIT-mode frames either way; the difference is who
/// closes the position loop. `pd-torque` computes the torque here and sends it
/// to a torque actuator, `position` sends the target to a position servo, which
/// is what the DM motors do on the real robot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum ActuatorMode {
    /// `τ = kp · (target − q) − kd · q̇`, clamped to the motor's `TauMax`.
    #[default]
    PdTorque,
    /// The target goes straight to a position actuator; the actuator closes the
    /// loop with the same `kp`/`kd`.
    Position,
}

impl ActuatorMode {
    pub const fn as_str(self) -> &'static str {
        match self {
            ActuatorMode::PdTorque => "pd-torque",
            ActuatorMode::Position => "position",
        }
    }
}

impl std::fmt::Display for ActuatorMode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

impl FromStr for ActuatorMode {
    type Err = Error;

    fn from_str(s: &str) -> Result<Self> {
        match s.trim().to_ascii_lowercase().replace('_', "-").as_str() {
            "pd-torque" | "pd" | "torque" => Ok(ActuatorMode::PdTorque),
            "position" | "pos" => Ok(ActuatorMode::Position),
            other => Err(Error::Config(format!(
                "unknown actuator mode `{other}` (expected pd-torque or position)"
            ))),
        }
    }
}

/// Per-joint PD controller.
#[derive(Debug, Clone, PartialEq)]
pub struct PdController {
    kp: [f32; JOINT_COUNT],
    kd: [f32; JOINT_COUNT],
    default_angle: [f32; JOINT_COUNT],
    limits: [[f32; 2]; JOINT_COUNT],
    torque_limit: [f32; JOINT_COUNT],
}

impl PdController {
    pub fn new(
        kp: [f32; JOINT_COUNT],
        kd: [f32; JOINT_COUNT],
        default_angle: [f32; JOINT_COUNT],
        limits: [[f32; 2]; JOINT_COUNT],
        torque_limit: [f32; JOINT_COUNT],
    ) -> Self {
        Self {
            kp,
            kd,
            default_angle,
            limits,
            torque_limit,
        }
    }

    /// Build from a policy spec plus the motor models of the robot.
    pub fn from_spec(spec: &PolicySpec, robot: &RobotModel) -> Result<Self> {
        let params = spec.params();
        let kp = params.kp()?;
        let kd = params.kd()?;
        let default_angle = params.default_angle()?;
        let mut limits = [[0.0; 2]; JOINT_COUNT];
        let mut torque_limit = [0.0; JOINT_COUNT];

        for index in 0..JOINT_COUNT {
            let (lower, upper) = params.joint_limit(index).ok_or_else(|| {
                Error::Config(format!("joint_limits has no entry for joint {index}"))
            })?;
            limits[index] = [lower, upper];
            let binding = robot.binding(index).ok_or_else(|| {
                Error::Config(format!("robot has no motor binding for joint {index}"))
            })?;
            torque_limit[index] = binding.model.limits().torque;
        }

        Ok(Self {
            kp,
            kd,
            default_angle,
            limits,
            torque_limit,
        })
    }

    pub fn default_angle(&self) -> [f32; JOINT_COUNT] {
        self.default_angle
    }

    pub fn kp(&self) -> [f32; JOINT_COUNT] {
        self.kp
    }

    pub fn kd(&self) -> [f32; JOINT_COUNT] {
        self.kd
    }

    pub fn limits(&self) -> [[f32; 2]; JOINT_COUNT] {
        self.limits
    }

    pub fn torque_limit(&self) -> [f32; JOINT_COUNT] {
        self.torque_limit
    }

    /// Clamp a target into the joint range.
    pub fn clamp(&self, target: [f32; JOINT_COUNT]) -> [f32; JOINT_COUNT] {
        let mut clamped = target;
        for (index, value) in clamped.iter_mut().enumerate() {
            let [lower, upper] = self.limits[index];
            *value = value.clamp(lower, upper);
        }
        clamped
    }

    /// Torque command for the current state.
    pub fn torque(
        &self,
        target: &[f32; JOINT_COUNT],
        position: &[f32; JOINT_COUNT],
        velocity: &[f32; JOINT_COUNT],
    ) -> [f32; JOINT_COUNT] {
        let mut torque = [0.0; JOINT_COUNT];
        for (index, value) in torque.iter_mut().enumerate() {
            let raw = self.kp[index] * (target[index] - position[index])
                - self.kd[index] * velocity[index];
            *value = raw.clamp(-self.torque_limit[index], self.torque_limit[index]);
        }
        torque
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn controller() -> PdController {
        let mut kp = [0.0; JOINT_COUNT];
        let mut kd = [0.0; JOINT_COUNT];
        let mut limits = [[-1.0, 1.0]; JOINT_COUNT];
        let mut torque_limit = [10.0; JOINT_COUNT];
        kp[0] = 100.0;
        kd[0] = 2.0;
        limits[0] = [-0.5, 0.5];
        torque_limit[0] = 5.0;
        PdController::new(kp, kd, [0.0; JOINT_COUNT], limits, torque_limit)
    }

    #[test]
    fn proportional_term_pushes_towards_the_target() {
        let controller = controller();
        let mut position = [0.0; JOINT_COUNT];
        position[0] = 0.1;
        let torque = controller.torque(&[0.2; JOINT_COUNT], &position, &[0.0; JOINT_COUNT]);
        // 100 * (0.2 - 0.1) = 10 N·m, clamped to 5.
        assert_eq!(torque[0], 5.0);
    }

    #[test]
    fn derivative_term_opposes_motion() {
        let controller = controller();
        let torque = controller.torque(
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
            &[0.5; JOINT_COUNT],
        );
        assert!((torque[0] + 1.0).abs() < 1e-6);
    }

    #[test]
    fn clamps_targets_into_the_joint_range() {
        let controller = controller();
        let mut target = [0.0; JOINT_COUNT];
        target[0] = 3.0;
        let clamped = controller.clamp(target);
        assert_eq!(clamped[0], 0.5);
    }

    #[test]
    fn parses_the_actuator_modes() {
        assert_eq!(
            "pd-torque".parse::<ActuatorMode>().unwrap(),
            ActuatorMode::PdTorque
        );
        assert_eq!(
            "position".parse::<ActuatorMode>().unwrap(),
            ActuatorMode::Position
        );
        assert_eq!(
            "POSITION".parse::<ActuatorMode>().unwrap(),
            ActuatorMode::Position
        );
        assert!("servo".parse::<ActuatorMode>().is_err());
        assert_eq!(ActuatorMode::default(), ActuatorMode::PdTorque);
    }
}
