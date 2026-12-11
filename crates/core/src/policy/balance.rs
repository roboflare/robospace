//! The built-in standing controller.
//!
//! This is the last resort of the fallback chain: no neural policy is running,
//! the robot simply holds the default pose and leans its ankles against the
//! IMU. It can stand, and it is honest about being a fallback —
//! [`crate::protocol::PolicySource::Stand`] is published in every snapshot.
//!
//! The ankles carry the loop. Their torque authority is small (28 N·m each, and
//! only a few centimetres above the sole), so the law acts on three signals:
//! body tilt, body rate and base velocity. Tilt alone is not enough — a level
//! body sliding forward has nothing to react to — and the velocity term is what
//! keeps the capture point over the feet. A controller that tried to walk would
//! be a hand-written gait, which this project does not ship.

use crate::JOINT_COUNT;

/// Ankle pitch joints, left then right.
const ANKLE_PITCH: [usize; 2] = [4, 10];
/// Ankle roll joints, left then right.
const ANKLE_ROLL: [usize; 2] = [5, 11];
/// Hip (thigh) pitch joints, left then right.
const HIP_PITCH: [usize; 2] = [2, 8];

/// Ankle gain, rad of joint angle per rad of body tilt.
const ANKLE_PITCH_GAIN: f32 = 6.0;
const ANKLE_ROLL_GAIN: f32 = 6.0;
/// Hip gain, rad per rad of body pitch; a small share of the correction.
const HIP_PITCH_GAIN: f32 = 0.2;
/// Rate damping, rad per rad/s of body rate.
const RATE_DAMPING: f32 = 0.3;
/// Velocity feedback, rad per m/s of base speed.
const VELOCITY_GAIN: f32 = 8.0;

/// Stateless standing controller: default pose plus IMU lean correction.
#[derive(Debug, Clone, PartialEq)]
pub struct StandController {
    default_angle: [f32; JOINT_COUNT],
}

impl StandController {
    pub fn new(default_angle: [f32; JOINT_COUNT]) -> Self {
        Self { default_angle }
    }

    /// The pose the controller holds when the robot is level.
    pub fn default_targets(&self) -> [f32; JOINT_COUNT] {
        self.default_angle
    }

    /// Joint targets for the current body orientation, rate and velocity.
    ///
    /// `orientation` is body-to-world `x, y, z, w`; `gyro` is the body-frame
    /// angular velocity in rad/s; `lin_vel` is the world-frame base velocity in
    /// m/s.
    pub fn targets(
        &self,
        orientation: [f32; 4],
        gyro: [f32; 3],
        lin_vel: [f32; 3],
    ) -> [f32; JOINT_COUNT] {
        let (roll, pitch) = roll_pitch(orientation);
        let mut targets = self.default_angle;

        // A forward lean (positive pitch) is corrected by plantarflexing the
        // ankles: a positive ankle pitch torque pushes the shank — and with it
        // the body — backwards. The plant therefore has `pitch'' = a·pitch −
        // b·torque`, so the stabilising law adds the rate term: a body already
        // rotating nose-down needs *more* backward torque, not less.
        //
        // The velocity term closes the loop on the capture point: a level body
        // sliding forward has almost no pitch to react to, but the ankles must
        // still push it back. A positive ankle roll torque tilts the body
        // towards +y, so the roll velocity term has the opposite sign.
        let pitch_correction =
            ANKLE_PITCH_GAIN * pitch + RATE_DAMPING * gyro[1] + VELOCITY_GAIN * lin_vel[0];
        let roll_correction =
            ANKLE_ROLL_GAIN * roll + RATE_DAMPING * gyro[0] - VELOCITY_GAIN * lin_vel[1];
        for joint in ANKLE_PITCH {
            targets[joint] += pitch_correction;
        }
        for joint in ANKLE_ROLL {
            targets[joint] += roll_correction;
        }
        for joint in HIP_PITCH {
            targets[joint] += HIP_PITCH_GAIN * pitch;
        }
        targets
    }
}

/// Roll and pitch in radians from a body-to-world quaternion.
pub fn roll_pitch(quat: [f32; 4]) -> (f32, f32) {
    let [x, y, z, w] = quat;
    let norm = (x * x + y * y + z * z + w * w).sqrt();
    if norm <= f32::EPSILON {
        return (0.0, 0.0);
    }
    let (x, y, z, w) = (x / norm, y / norm, z / norm, w / norm);
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let sin_pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
    (roll, sin_pitch.asin())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn controller() -> StandController {
        StandController::new([0.0; JOINT_COUNT])
    }

    #[test]
    fn a_level_robot_holds_the_default_pose() {
        let targets = controller().targets([0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3]);
        assert!(targets.iter().all(|value| value.abs() < 1e-6));
    }

    #[test]
    fn pitching_forward_moves_the_ankles_and_hips() {
        // 10 degrees nose-down about y.
        let half = (5.0f32).to_radians();
        let quat = [0.0, half.sin(), 0.0, half.cos()];
        let targets = controller().targets(quat, [0.0; 3], [0.0; 3]);
        assert!(targets[ANKLE_PITCH[0]] > 0.1, "{:?}", targets[4]);
        assert!(targets[ANKLE_PITCH[1]] > 0.1);
        // Roll joints are untouched.
        assert!(targets[ANKLE_ROLL[0]].abs() < 1e-6);
    }

    #[test]
    fn rolling_right_moves_the_ankle_roll_joints() {
        let half = (10.0f32).to_radians();
        let quat = [half.sin(), 0.0, 0.0, half.cos()];
        let targets = controller().targets(quat, [0.0; 3], [0.0; 3]);
        assert!(targets[ANKLE_ROLL[0]] > 0.1);
        assert!(targets[ANKLE_ROLL[1]] > 0.1);
        assert!(targets[ANKLE_PITCH[0]].abs() < 1e-6);
    }

    #[test]
    fn body_rate_adds_damping_to_the_correction() {
        let level = controller().targets([0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3]);
        let moving = controller().targets([0.0, 0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0; 3]);
        assert!(moving[ANKLE_ROLL[0]] > level[ANKLE_ROLL[0]]);
    }

    #[test]
    fn forward_drift_pushes_back_and_left_drift_pushes_right() {
        let level = controller().targets([0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3]);
        let forward = controller().targets([0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.2, 0.0, 0.0]);
        assert!(forward[ANKLE_PITCH[0]] > level[ANKLE_PITCH[0]]);

        let left = controller().targets([0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0, 0.2, 0.0]);
        assert!(left[ANKLE_ROLL[0]] < level[ANKLE_ROLL[0]]);
    }

    #[test]
    fn roll_and_pitch_come_from_the_quaternion() {
        let (roll, pitch) = roll_pitch([0.0, 0.0, 0.0, 1.0]);
        assert!(roll.abs() < 1e-6 && pitch.abs() < 1e-6);

        let half = (15.0f32).to_radians();
        let (_, pitch) = roll_pitch([0.0, half.sin(), 0.0, half.cos()]);
        assert!((pitch.to_degrees() - 30.0).abs() < 1e-3);

        let (roll, _) = roll_pitch([half.sin(), 0.0, 0.0, half.cos()]);
        assert!((roll.to_degrees() - 30.0).abs() < 1e-3);
    }
}
