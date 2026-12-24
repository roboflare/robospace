//! Canonical ROBOTO ORIGIN hinge order, matching `rpo_description` `rpo.xml`.

pub const JOINT_COUNT: usize = 23;

pub const JOINT_NAMES: [&str; JOINT_COUNT] = [
    "left_thigh_yaw_joint",
    "left_thigh_roll_joint",
    "left_thigh_pitch_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_thigh_yaw_joint",
    "right_thigh_roll_joint",
    "right_thigh_pitch_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "torso_joint",
    "left_arm_pitch_joint",
    "left_arm_roll_joint",
    "left_arm_yaw_joint",
    "left_elbow_pitch_joint",
    "left_elbow_yaw_joint",
    "right_arm_pitch_joint",
    "right_arm_roll_joint",
    "right_arm_yaw_joint",
    "right_elbow_pitch_joint",
    "right_elbow_yaw_joint",
];

pub fn joint_index(name: &str) -> Option<usize> {
    JOINT_NAMES.iter().position(|joint| *joint == name)
}

/// Default CAN id for tests that use the stock ROBOTO ORIGIN table: 1..23.
pub fn motor_id(index: usize) -> u16 {
    u16::try_from(index + 1).unwrap_or(0)
}
