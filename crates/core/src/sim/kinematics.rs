//! First-order joint tracking used when no physics library is available.
//!
//! This is not a physical model: it exists so the protocol, scenario and
//! telemetry paths can be exercised on machines where MuJoCo cannot be built
//! (and in unit tests). It tracks the commanded joint angles with a first-order
//! lag, which is enough to check wiring, joint order and limit handling, and is
//! reported as `backend = "kinematic"` so nobody mistakes it for dynamics.

use crate::{JOINT_COUNT, protocol::JointState};

/// Lag of the tracking loop, seconds.
pub const DEFAULT_TIME_CONSTANT_S: f32 = 0.02;

/// First-order joint tracker.
#[derive(Debug, Clone, PartialEq)]
pub struct Kinematics {
    position: [f32; JOINT_COUNT],
    velocity: [f32; JOINT_COUNT],
    torque: [f32; JOINT_COUNT],
    target: [f32; JOINT_COUNT],
    time_constant: f32,
}

impl Default for Kinematics {
    fn default() -> Self {
        Self::new()
    }
}

impl Kinematics {
    pub fn new() -> Self {
        Self {
            position: [0.0; JOINT_COUNT],
            velocity: [0.0; JOINT_COUNT],
            torque: [0.0; JOINT_COUNT],
            target: [0.0; JOINT_COUNT],
            time_constant: DEFAULT_TIME_CONSTANT_S,
        }
    }

    /// Start from a known pose (the default stand pose).
    pub fn with_position(position: [f32; JOINT_COUNT]) -> Self {
        Self {
            position,
            target: position,
            ..Self::new()
        }
    }

    pub fn position(&self) -> [f32; JOINT_COUNT] {
        self.position
    }

    pub fn velocity(&self) -> [f32; JOINT_COUNT] {
        self.velocity
    }

    pub fn torque(&self) -> [f32; JOINT_COUNT] {
        self.torque
    }

    pub fn set_target(&mut self, target: [f32; JOINT_COUNT]) {
        self.target = target;
    }

    pub fn joint_state(&self) -> JointState {
        JointState {
            position: self.position,
            velocity: self.velocity,
            torque: self.torque,
            target: self.target,
        }
    }

    /// Advance the tracker; `torque` is recorded but does not drive the motion.
    pub fn step(&mut self, dt: f32, torque: [f32; JOINT_COUNT]) {
        if dt <= 0.0 || !dt.is_finite() {
            return;
        }
        self.torque = torque;
        let alpha = 1.0 - (-dt / self.time_constant).exp();
        for index in 0..JOINT_COUNT {
            let delta = self.target[index] - self.position[index];
            self.velocity[index] = delta * alpha / dt;
            self.position[index] += delta * alpha;
        }
    }

    /// Largest absolute deviation from the target, rad.
    pub fn tracking_error(&self) -> f32 {
        (0..JOINT_COUNT)
            .map(|index| (self.target[index] - self.position[index]).abs())
            .fold(0.0, f32::max)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn converges_to_the_target() {
        let mut kinematics = Kinematics::new();
        let mut target = [0.0; JOINT_COUNT];
        target[0] = 0.4;
        kinematics.set_target(target);
        for _ in 0..500 {
            kinematics.step(0.001, [0.0; JOINT_COUNT]);
        }
        assert!(
            (kinematics.position()[0] - 0.4).abs() < 1e-3,
            "position {}",
            kinematics.position()[0]
        );
        assert!(kinematics.tracking_error() < 1e-3);
    }

    #[test]
    fn starts_at_the_given_pose() {
        let mut pose = [0.0; JOINT_COUNT];
        pose[3] = 0.3;
        let kinematics = Kinematics::with_position(pose);
        assert_eq!(kinematics.position()[3], 0.3);
        assert_eq!(kinematics.tracking_error(), 0.0);
    }

    #[test]
    fn reports_the_commanded_torque() {
        let mut kinematics = Kinematics::new();
        let mut torque = [0.0; JOINT_COUNT];
        torque[2] = 1.5;
        kinematics.step(0.001, torque);
        assert_eq!(kinematics.joint_state().torque[2], 1.5);
    }

    #[test]
    fn ignores_non_positive_steps() {
        let mut kinematics = Kinematics::new();
        let before = kinematics.position();
        kinematics.step(0.0, [1.0; JOINT_COUNT]);
        kinematics.step(-0.001, [1.0; JOINT_COUNT]);
        assert_eq!(kinematics.position(), before);
    }

    #[test]
    fn default_matches_a_fresh_tracker() {
        assert_eq!(Kinematics::default(), Kinematics::new());
        assert_eq!(Kinematics::default().time_constant, DEFAULT_TIME_CONSTANT_S);
    }

    #[test]
    fn reports_velocity_and_the_commanded_target() {
        let mut pose = [0.0; JOINT_COUNT];
        pose[1] = 0.2;
        let mut kinematics = Kinematics::with_position(pose);
        let mut target = pose;
        target[1] = 0.6;
        kinematics.set_target(target);
        kinematics.step(0.01, [0.0; JOINT_COUNT]);

        let state = kinematics.joint_state();
        assert_eq!(state.position, kinematics.position());
        assert_eq!(state.target, target);
        assert_eq!(state.velocity, kinematics.velocity());
        assert_eq!(state.torque, kinematics.torque());
        assert!(
            state.velocity[1] > 0.0,
            "moving towards the target has positive velocity"
        );
        assert!((kinematics.tracking_error() - (target[1] - state.position[1])).abs() < 1e-6);
    }

    #[test]
    fn a_non_finite_step_does_not_change_the_pose() {
        let mut kinematics = Kinematics::new();
        let before = kinematics.joint_state();
        kinematics.step(f32::NAN, [1.0; JOINT_COUNT]);
        kinematics.step(f32::INFINITY, [1.0; JOINT_COUNT]);
        assert_eq!(kinematics.joint_state(), before);
    }
}
