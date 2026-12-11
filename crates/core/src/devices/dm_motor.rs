//! Damiao (DM) motor: wire protocol and a lumped joint-space dynamic model.
//!
//! The byte layout is copied from `roboparty_motors/src/drivers/dm`, because
//! the point of the simulator is that the *unmodified* deploy stack can talk to
//! it. Two details are easy to get wrong and are pinned by tests:
//!
//! * the zero offset is a coordinate shift at the driver boundary: the driver
//!   subtracts it before packing a command and adds it back after unpacking
//!   feedback (`dm_motor_driver.cpp:263` and `:353`);
//! * the packer truncates instead of rounding (the reference assigns a float to
//!   a `uint16_t`), which costs one quantum of position per command.

use serde::{Deserialize, Serialize};

use crate::{Error, Result};

/// Enable all motors on the bus (broadcast id, no payload).
pub const CMD_ENABLE: [u8; 8] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC];
/// Disable all motors on the bus.
pub const CMD_DISABLE: [u8; 8] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD];
/// Store the current position as zero.
pub const CMD_SET_ZERO: [u8; 8] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE];
/// Clear latched errors.
pub const CMD_CLEAR_ERROR: [u8; 8] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB];

/// Position resolution of the MIT frame.
const POSITION_BITS_MAX: f32 = 65_535.0;
/// Velocity, gain and torque resolution of the MIT frame.
const SMALL_BITS_MAX: f32 = 4_095.0;

/// Motor variant, matching `enum DM_Motor_Model` (0 = 4340P, 1 = 10010L).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DmModel {
    /// `DM4340P_48V`, used for the ankles.
    Dm4340p48v,
    /// `DM10010L_48V`, used for hips and knees.
    Dm10010l48v,
}

impl DmModel {
    /// Index used by `robot.yaml: motors.motor_model`.
    pub const fn index(self) -> u8 {
        match self {
            DmModel::Dm4340p48v => 0,
            DmModel::Dm10010l48v => 1,
        }
    }

    pub fn from_index(index: u8) -> Result<Self> {
        match index {
            0 => Ok(DmModel::Dm4340p48v),
            1 => Ok(DmModel::Dm10010l48v),
            other => Err(Error::Device(format!(
                "unknown DM motor model index {other} (0 = DM4340P_48V, 1 = DM10010L_48V)"
            ))),
        }
    }

    pub const fn name(self) -> &'static str {
        match self {
            DmModel::Dm4340p48v => "DM4340P_48V",
            DmModel::Dm10010l48v => "DM10010L_48V",
        }
    }

    /// Limits from `dm_limit_param` in the reference driver.
    pub const fn limits(self) -> DmLimits {
        match self {
            DmModel::Dm4340p48v => DmLimits {
                position: 12.5,
                velocity: 20.0,
                torque: 28.0,
                kp: 500.0,
                kd: 5.0,
            },
            DmModel::Dm10010l48v => DmLimits {
                position: 12.5,
                velocity: 25.0,
                torque: 200.0,
                kp: 500.0,
                kd: 5.0,
            },
        }
    }
}

/// Hard limits of one motor model.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DmLimits {
    pub position: f32,
    pub velocity: f32,
    pub torque: f32,
    pub kp: f32,
    pub kd: f32,
}

/// Motor state reported in the feedback frame (`err` nibble).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DmError {
    /// `DM_DOWN`: driver disabled.
    Disabled,
    /// `DM_UP`: driver enabled, no fault.
    Enabled,
    OverVoltage,
    UnderVoltage,
    OverCurrent,
    MosOverTemp,
    CoilOverTemp,
    LostConnection,
    OverLoad,
    /// Code without a documented meaning.
    Unknown(u8),
}

impl DmError {
    pub const fn from_code(code: u8) -> Self {
        match code {
            0x00 => DmError::Disabled,
            0x01 => DmError::Enabled,
            0x08 => DmError::OverVoltage,
            0x09 => DmError::UnderVoltage,
            0x0A => DmError::OverCurrent,
            0x0B => DmError::MosOverTemp,
            0x0C => DmError::CoilOverTemp,
            0x0D => DmError::LostConnection,
            0x0E => DmError::OverLoad,
            other => DmError::Unknown(other),
        }
    }

    pub const fn code(self) -> u8 {
        match self {
            DmError::Disabled => 0x00,
            DmError::Enabled => 0x01,
            DmError::OverVoltage => 0x08,
            DmError::UnderVoltage => 0x09,
            DmError::OverCurrent => 0x0A,
            DmError::MosOverTemp => 0x0B,
            DmError::CoilOverTemp => 0x0C,
            DmError::LostConnection => 0x0D,
            DmError::OverLoad => 0x0E,
            DmError::Unknown(code) => code,
        }
    }

    /// True for anything that should stop the robot.
    pub const fn is_fault(self) -> bool {
        !matches!(self, DmError::Disabled | DmError::Enabled)
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            DmError::Disabled => "disabled",
            DmError::Enabled => "enabled",
            DmError::OverVoltage => "over_voltage",
            DmError::UnderVoltage => "under_voltage",
            DmError::OverCurrent => "over_current",
            DmError::MosOverTemp => "mos_over_temp",
            DmError::CoilOverTemp => "coil_over_temp",
            DmError::LostConnection => "lost_connection",
            DmError::OverLoad => "over_load",
            DmError::Unknown(_) => "unknown",
        }
    }
}

/// MIT-mode command, in the joint coordinate frame (zero offset applied).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct MitCommand {
    pub position: f32,
    pub velocity: f32,
    pub kp: f32,
    pub kd: f32,
    /// Feed-forward torque, N·m.
    pub torque: f32,
}

/// One feedback frame, decoded into the joint coordinate frame.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct DmFeedback {
    pub error: Option<DmError>,
    pub position: f32,
    pub velocity: f32,
    pub torque: f32,
    pub mos_temp_c: f32,
    pub rotor_temp_c: f32,
}

impl DmFeedback {
    /// True when the motor reports a latched fault.
    pub fn is_fault(&self) -> bool {
        self.error.is_some_and(DmError::is_fault)
    }
}

fn range_map(value: f32, in_min: f32, in_max: f32, out_min: f32, out_max: f32) -> f32 {
    (value - in_min) * (out_max - out_min) / (in_max - in_min) + out_min
}

/// Pack an MIT command. `position` is in motor coordinates (no zero offset).
///
/// Values outside the model limits are clamped, matching the reference driver.
pub fn encode_mit(command: &MitCommand, limits: DmLimits) -> [u8; 8] {
    let position = range_map(
        command.position.clamp(-limits.position, limits.position),
        -limits.position,
        limits.position,
        0.0,
        POSITION_BITS_MAX,
    );
    let velocity = range_map(
        command.velocity.clamp(-limits.velocity, limits.velocity),
        -limits.velocity,
        limits.velocity,
        0.0,
        SMALL_BITS_MAX,
    );
    let kp = range_map(
        command.kp.clamp(0.0, limits.kp),
        0.0,
        limits.kp,
        0.0,
        SMALL_BITS_MAX,
    );
    let kd = range_map(
        command.kd.clamp(0.0, limits.kd),
        0.0,
        limits.kd,
        0.0,
        SMALL_BITS_MAX,
    );
    let torque = range_map(
        command.torque.clamp(-limits.torque, limits.torque),
        -limits.torque,
        limits.torque,
        0.0,
        SMALL_BITS_MAX,
    );

    // The reference assigns float to uint16_t, i.e. truncates.
    let position = position as u16;
    let velocity = velocity as u16;
    let kp = kp as u16;
    let kd = kd as u16;
    let torque = torque as u16;

    [
        (position >> 8) as u8,
        position as u8,
        (velocity >> 4) as u8,
        (((velocity & 0x0F) << 4) | (kp >> 8)) as u8,
        kp as u8,
        (kd >> 4) as u8,
        (((kd & 0x0F) << 4) | (torque >> 8)) as u8,
        torque as u8,
    ]
}

/// Unpack a feedback frame. `zero_offset` is added to the position, matching
/// `dm_motor_driver.cpp:202`.
pub fn decode_feedback(bytes: &[u8; 8], limits: DmLimits, zero_offset: f32) -> DmFeedback {
    let error_code = (bytes[0] & 0xF0) >> 4;
    let position_raw = (u16::from(bytes[1]) << 8) | u16::from(bytes[2]);
    let velocity_raw = (u16::from(bytes[3]) << 4) | ((u16::from(bytes[4]) & 0xF0) >> 4);
    let torque_raw = ((u16::from(bytes[4]) & 0x0F) << 8) | u16::from(bytes[5]);

    DmFeedback {
        error: Some(DmError::from_code(error_code)),
        position: range_map(
            f32::from(position_raw),
            0.0,
            POSITION_BITS_MAX,
            -limits.position,
            limits.position,
        ) + zero_offset,
        velocity: range_map(
            f32::from(velocity_raw),
            0.0,
            SMALL_BITS_MAX,
            -limits.velocity,
            limits.velocity,
        ),
        torque: range_map(
            f32::from(torque_raw),
            0.0,
            SMALL_BITS_MAX,
            -limits.torque,
            limits.torque,
        ),
        mos_temp_c: f32::from(bytes[6]),
        rotor_temp_c: f32::from(bytes[7]),
    }
}

/// Unpack a MIT command. `position` comes back in motor coordinates, i.e.
/// without the zero offset: the sender already applied it.
pub fn decode_mit(bytes: &[u8; 8], limits: DmLimits) -> MitCommand {
    let position_raw = (u16::from(bytes[0]) << 8) | u16::from(bytes[1]);
    let velocity_raw = (u16::from(bytes[2]) << 4) | ((u16::from(bytes[3]) & 0xF0) >> 4);
    let kp_raw = ((u16::from(bytes[3]) & 0x0F) << 8) | u16::from(bytes[4]);
    let kd_raw = (u16::from(bytes[5]) << 4) | ((u16::from(bytes[6]) & 0xF0) >> 4);
    let torque_raw = ((u16::from(bytes[6]) & 0x0F) << 8) | u16::from(bytes[7]);

    MitCommand {
        position: range_map(
            f32::from(position_raw),
            0.0,
            POSITION_BITS_MAX,
            -limits.position,
            limits.position,
        ),
        velocity: range_map(
            f32::from(velocity_raw),
            0.0,
            SMALL_BITS_MAX,
            -limits.velocity,
            limits.velocity,
        ),
        kp: range_map(f32::from(kp_raw), 0.0, SMALL_BITS_MAX, 0.0, limits.kp),
        kd: range_map(f32::from(kd_raw), 0.0, SMALL_BITS_MAX, 0.0, limits.kd),
        torque: range_map(
            f32::from(torque_raw),
            0.0,
            SMALL_BITS_MAX,
            -limits.torque,
            limits.torque,
        ),
    }
}

/// Pack a feedback frame. Values are in motor coordinates (no zero offset), the
/// inverse of [`decode_feedback`] with `zero_offset = 0`.
pub fn encode_feedback(feedback: &DmFeedback, limits: DmLimits) -> [u8; 8] {
    let position = range_map(
        feedback.position.clamp(-limits.position, limits.position),
        -limits.position,
        limits.position,
        0.0,
        POSITION_BITS_MAX,
    ) as u16;
    let velocity = range_map(
        feedback.velocity.clamp(-limits.velocity, limits.velocity),
        -limits.velocity,
        limits.velocity,
        0.0,
        SMALL_BITS_MAX,
    ) as u16;
    let torque = range_map(
        feedback.torque.clamp(-limits.torque, limits.torque),
        -limits.torque,
        limits.torque,
        0.0,
        SMALL_BITS_MAX,
    ) as u16;
    let error = feedback.error.unwrap_or(DmError::Enabled).code();

    [
        error << 4,
        (position >> 8) as u8,
        position as u8,
        (velocity >> 4) as u8,
        (((velocity & 0x0F) << 4) | (torque >> 8)) as u8,
        torque as u8,
        feedback.mos_temp_c.clamp(0.0, 255.0) as u8,
        feedback.rotor_temp_c.clamp(0.0, 255.0) as u8,
    ]
}

/// Lumped joint-space motor model.
///
/// `I * q̈ = τ + τ_ext − d * q̇ − τ_fric`, with `τ` produced by the on-board
/// MIT controller (`kp`, `kd` and feed-forward torque). The inertia, damping
/// and friction figures are budget estimates for a geared joint, not vendor
/// data; the MuJoCo model supersedes them once physics is enabled.
#[derive(Debug, Clone, PartialEq)]
pub struct DmMotor {
    id: u16,
    model: DmModel,
    limits: DmLimits,
    zero_offset: f32,
    enabled: bool,
    position: f32,
    velocity: f32,
    torque: f32,
    inertia: f32,
    damping: f32,
    friction: f32,
    temperature_c: f32,
}

impl DmMotor {
    pub fn new(id: u16, model: DmModel, zero_offset: f32) -> Self {
        let (inertia, damping, friction) = match model {
            DmModel::Dm4340p48v => (0.0025, 0.05, 0.15),
            DmModel::Dm10010l48v => (0.01, 0.08, 0.30),
        };
        Self {
            id,
            model,
            limits: model.limits(),
            zero_offset,
            enabled: false,
            position: 0.0,
            velocity: 0.0,
            torque: 0.0,
            inertia,
            damping,
            friction,
            temperature_c: 25.0,
        }
    }

    pub fn id(&self) -> u16 {
        self.id
    }

    /// Feedback CAN id: `motor_id + master_id_offset`.
    pub fn feedback_id(&self, master_id_offset: u16) -> u16 {
        self.id + master_id_offset
    }

    pub fn model(&self) -> DmModel {
        self.model
    }

    pub fn limits(&self) -> DmLimits {
        self.limits
    }

    pub fn zero_offset(&self) -> f32 {
        self.zero_offset
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
        if !enabled {
            self.torque = 0.0;
        }
    }

    pub fn position(&self) -> f32 {
        self.position
    }

    pub fn velocity(&self) -> f32 {
        self.velocity
    }

    pub fn torque(&self) -> f32 {
        self.torque
    }

    pub fn temperature_c(&self) -> f32 {
        self.temperature_c
    }

    /// Report the measured state, for a model that is not integrating its own
    /// dynamics (the bridge feeds it from the physics backend every tick).
    pub fn set_state(&mut self, position: f32, velocity: f32, torque: f32) {
        self.position = position;
        self.velocity = velocity;
        self.torque = torque;
    }

    /// Override the reported temperature (fault injection and tests).
    pub fn set_temperature_c(&mut self, temperature_c: f32) {
        self.temperature_c = temperature_c;
    }

    /// Pack a joint-space command into the MIT frame.
    pub fn encode_command(&self, command: &MitCommand) -> [u8; 8] {
        let shifted = MitCommand {
            position: command.position - self.zero_offset,
            ..*command
        };
        encode_mit(&shifted, self.limits)
    }

    /// Unpack a command frame into joint coordinates (zero offset added back).
    pub fn decode_command(&self, bytes: &[u8; 8]) -> MitCommand {
        let command = decode_mit(bytes, self.limits);
        MitCommand {
            position: command.position + self.zero_offset,
            ..command
        }
    }

    /// Pack the motor's current state as the feedback frame the driver reads.
    pub fn encode_feedback(&self) -> [u8; 8] {
        let feedback = self.feedback();
        encode_feedback(
            &DmFeedback {
                position: feedback.position - self.zero_offset,
                ..feedback
            },
            self.limits,
        )
    }

    /// Decode a feedback frame into joint coordinates.
    pub fn decode(&self, bytes: &[u8; 8]) -> DmFeedback {
        decode_feedback(bytes, self.limits, self.zero_offset)
    }

    /// Advance the motor by `dt` seconds under `command` and an external load.
    ///
    /// Returns the feedback frame the real motor would put on the bus.
    pub fn step(&mut self, dt: f32, command: &MitCommand, external_torque: f32) -> DmFeedback {
        if dt <= 0.0 || !dt.is_finite() {
            return self.feedback();
        }
        if !self.enabled {
            // Unpowered: the joint coasts to rest under damping and friction.
            // Coulomb friction must not push a stationary joint, and it must
            // not reverse the motion once it has stopped.
            let friction = if self.velocity.abs() > 1e-3 {
                self.friction * self.velocity.signum()
            } else {
                0.0
            };
            let deceleration = self.damping * self.velocity + friction;
            let next = self.velocity - deceleration / self.inertia * dt;
            self.velocity = if self.velocity * next <= 0.0 {
                0.0
            } else {
                next
            };
            self.position += self.velocity * dt;
            self.torque = 0.0;
            return self.feedback();
        }

        let target = command.position - self.zero_offset;
        let torque = command.kp * (target - self.position)
            + command.kd * (command.velocity - self.velocity)
            + command.torque;
        self.torque = torque.clamp(-self.limits.torque, self.limits.torque);

        let friction = self.friction * (self.velocity / 0.01).tanh();
        let acceleration =
            (self.torque + external_torque - self.damping * self.velocity - friction)
                / self.inertia;
        self.velocity += acceleration * dt;
        self.position += self.velocity * dt;
        self.feedback()
    }

    pub fn feedback(&self) -> DmFeedback {
        DmFeedback {
            error: Some(if self.enabled {
                DmError::Enabled
            } else {
                DmError::Disabled
            }),
            position: self.position + self.zero_offset,
            velocity: self.velocity,
            torque: self.torque,
            mos_temp_c: self.temperature_c,
            rotor_temp_c: self.temperature_c,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMITS_4340: DmLimits = DmModel::Dm4340p48v.limits();

    #[test]
    fn model_indices_match_robot_yaml() {
        assert_eq!(DmModel::Dm4340p48v.index(), 0);
        assert_eq!(DmModel::Dm10010l48v.index(), 1);
        assert_eq!(DmModel::from_index(1).unwrap(), DmModel::Dm10010l48v);
        assert!(DmModel::from_index(2).is_err());
        assert_eq!(DmModel::Dm10010l48v.limits().torque, 200.0);
        assert_eq!(DmModel::Dm4340p48v.limits().torque, 28.0);
    }

    #[test]
    fn zero_command_packs_to_midscale() {
        let bytes = encode_mit(&MitCommand::default(), LIMITS_4340);
        assert_eq!(bytes, [0x7F, 0xFF, 0x7F, 0xF0, 0x00, 0x00, 0x07, 0xFF]);
    }

    #[test]
    fn packs_a_full_mit_command() {
        let command = MitCommand {
            position: 1.0,
            velocity: 2.0,
            kp: 100.0,
            kd: 3.0,
            torque: 5.0,
        };
        let bytes = encode_mit(&command, LIMITS_4340);
        assert_eq!(bytes, [0x8A, 0x3C, 0x8C, 0xC3, 0x33, 0x99, 0x99, 0x6D]);
    }

    #[test]
    fn decodes_zero_feedback() {
        let bytes = [0x00, 0x7F, 0xFF, 0x7F, 0xF7, 0xFF, 0x1E, 0x28];
        let feedback = decode_feedback(&bytes, LIMITS_4340, 0.0);
        assert_eq!(feedback.error, Some(DmError::Disabled));
        assert!(feedback.position.abs() < 1e-3, "{feedback:?}");
        assert!(feedback.velocity.abs() < 1e-2, "{feedback:?}");
        assert!(feedback.torque.abs() < 1e-2, "{feedback:?}");
        assert_eq!(feedback.mos_temp_c, 30.0);
        assert_eq!(feedback.rotor_temp_c, 40.0);
    }

    #[test]
    fn decodes_fault_codes() {
        let mut bytes = [0u8; 8];
        for (code, expected) in [
            (0x0Au8, DmError::OverCurrent),
            (0x0B, DmError::MosOverTemp),
            (0x0C, DmError::CoilOverTemp),
            (0x0D, DmError::LostConnection),
            (0x0E, DmError::OverLoad),
            (0x08, DmError::OverVoltage),
            (0x09, DmError::UnderVoltage),
        ] {
            bytes[0] = code << 4;
            let feedback = decode_feedback(&bytes, LIMITS_4340, 0.0);
            assert_eq!(feedback.error, Some(expected));
            assert!(feedback.is_fault(), "{expected:?} must count as a fault");
        }
        bytes[0] = 0x01 << 4;
        assert!(!decode_feedback(&bytes, LIMITS_4340, 0.0).is_fault());
    }

    #[test]
    fn round_trips_position_through_the_wire() {
        let limits = DmModel::Dm10010l48v.limits();
        for position in [-12.0, -1.0, 0.0, 0.5, 6.0, 12.4] {
            let command = MitCommand {
                position,
                ..MitCommand::default()
            };
            let bytes = encode_mit(&command, limits);
            // The command frame carries position in its first two bytes.
            let raw = (u16::from(bytes[0]) << 8) | u16::from(bytes[1]);
            let decoded = range_map(
                f32::from(raw),
                0.0,
                POSITION_BITS_MAX,
                -limits.position,
                limits.position,
            );
            assert!(
                (decoded - position).abs() < 0.001,
                "position {position} decoded as {decoded}"
            );
        }
    }

    #[test]
    fn zero_offset_shifts_both_directions() {
        let motor = DmMotor::new(13, DmModel::Dm4340p48v, 2.093);
        assert!((motor.feedback().position - 2.093).abs() < 1e-6);

        let command = MitCommand {
            position: 2.093,
            kp: 100.0,
            kd: 1.0,
            ..MitCommand::default()
        };
        let bytes = motor.encode_command(&command);
        // Joint 2.093 rad with a 2.093 offset is motor zero, i.e. midscale.
        assert_eq!(bytes[0], 0x7F);
        assert_eq!(bytes[1], 0xFF);
    }

    #[test]
    fn disabled_motor_does_not_produce_torque() {
        let mut motor = DmMotor::new(1, DmModel::Dm4340p48v, 0.0);
        let command = MitCommand {
            position: 1.0,
            kp: 100.0,
            ..MitCommand::default()
        };
        let feedback = motor.step(0.001, &command, 0.0);
        assert_eq!(feedback.error, Some(DmError::Disabled));
        assert_eq!(feedback.torque, 0.0);
        assert_eq!(feedback.position, 0.0);
    }

    #[test]
    fn enabled_motor_tracks_a_position_target() {
        let mut motor = DmMotor::new(1, DmModel::Dm10010l48v, 0.0);
        motor.set_enabled(true);
        let command = MitCommand {
            position: 0.5,
            kp: 200.0,
            kd: 4.0,
            ..MitCommand::default()
        };
        for _ in 0..2000 {
            motor.step(0.001, &command, 0.0);
        }
        assert!(
            (motor.position() - 0.5).abs() < 0.01,
            "settled at {} rad",
            motor.position()
        );
        assert!(motor.torque().abs() < 5.0);
    }

    #[test]
    fn torque_is_clamped_to_the_model_limit() {
        let mut motor = DmMotor::new(1, DmModel::Dm4340p48v, 0.0);
        motor.set_enabled(true);
        let command = MitCommand {
            position: 12.0,
            kp: 500.0,
            ..MitCommand::default()
        };
        motor.step(0.001, &command, 0.0);
        assert!((motor.torque() - 28.0).abs() < 1e-3);
    }

    #[test]
    fn feedback_id_uses_the_master_offset() {
        let motor = DmMotor::new(23, DmModel::Dm10010l48v, 0.0);
        assert_eq!(motor.feedback_id(16), 39);
    }

    #[test]
    fn mit_commands_round_trip_through_the_wire() {
        let limits = DmModel::Dm10010l48v.limits();
        let command = MitCommand {
            position: 0.8,
            velocity: -1.5,
            kp: 120.0,
            kd: 2.5,
            torque: -3.0,
        };
        let decoded = decode_mit(&encode_mit(&command, limits), limits);
        assert!((decoded.position - command.position).abs() < 1e-3);
        assert!((decoded.velocity - command.velocity).abs() < 0.02);
        assert!((decoded.kp - command.kp).abs() < 0.3);
        assert!((decoded.kd - command.kd).abs() < 0.01);
        assert!((decoded.torque - command.torque).abs() < 0.1);
    }

    #[test]
    fn feedback_round_trips_through_the_wire() {
        let limits = DmModel::Dm4340p48v.limits();
        let feedback = DmFeedback {
            error: Some(DmError::Enabled),
            position: -0.42,
            velocity: 2.5,
            torque: -6.0,
            mos_temp_c: 41.0,
            rotor_temp_c: 47.0,
        };
        let decoded = decode_feedback(&encode_feedback(&feedback, limits), limits, 0.0);
        assert_eq!(decoded.error, Some(DmError::Enabled));
        assert!((decoded.position - feedback.position).abs() < 1e-3);
        assert!((decoded.velocity - feedback.velocity).abs() < 0.02);
        assert!((decoded.torque - feedback.torque).abs() < 0.02);
        assert_eq!(decoded.mos_temp_c, 41.0);
        assert_eq!(decoded.rotor_temp_c, 47.0);
    }

    #[test]
    fn a_motor_packs_its_own_state_with_the_offset_applied() {
        let motor = DmMotor::new(13, DmModel::Dm4340p48v, 2.093);
        // The joint frame sits at the offset, so the wire carries motor zero.
        let wire = decode_feedback(&motor.encode_feedback(), motor.limits(), 0.0);
        assert!(wire.position.abs() < 1e-3, "{wire:?}");
        // The driver adds the offset back and recovers the joint position.
        let joint = decode_feedback(&motor.encode_feedback(), motor.limits(), 2.093);
        assert!((joint.position - 2.093).abs() < 1e-3, "{joint:?}");
    }

    #[test]
    fn decode_command_adds_the_zero_offset_back() {
        let motor = DmMotor::new(1, DmModel::Dm4340p48v, 1.5);
        let command = MitCommand {
            position: 1.7,
            kp: 100.0,
            ..MitCommand::default()
        };
        let decoded = motor.decode_command(&motor.encode_command(&command));
        assert!((decoded.position - command.position).abs() < 1e-3);
    }

    #[test]
    fn control_frames_match_the_reference_driver() {
        for (frame, tail) in [
            (CMD_ENABLE, 0xFC),
            (CMD_DISABLE, 0xFD),
            (CMD_SET_ZERO, 0xFE),
            (CMD_CLEAR_ERROR, 0xFB),
        ] {
            assert_eq!(&frame[..7], &[0xFF; 7]);
            assert_eq!(frame[7], tail);
        }
    }

    #[test]
    fn every_error_code_round_trips_and_is_named() {
        for error in [
            DmError::Disabled,
            DmError::Enabled,
            DmError::OverVoltage,
            DmError::UnderVoltage,
            DmError::OverCurrent,
            DmError::MosOverTemp,
            DmError::CoilOverTemp,
            DmError::LostConnection,
            DmError::OverLoad,
            DmError::Unknown(0x42),
        ] {
            assert_eq!(DmError::from_code(error.code()), error);
            assert!(!error.as_str().is_empty());
        }
        assert_eq!(DmError::Unknown(0x42).as_str(), "unknown");
        assert_eq!(DmError::from_code(0x42), DmError::Unknown(0x42));
        assert!(!DmError::Enabled.is_fault());
        assert!(!DmError::Disabled.is_fault());
        assert!(DmError::OverLoad.is_fault());

        assert_eq!(DmModel::Dm4340p48v.name(), "DM4340P_48V");
        assert_eq!(DmModel::Dm10010l48v.name(), "DM10010L_48V");
    }

    #[test]
    fn a_motor_reports_its_state_and_coasts_when_disabled() {
        let mut motor = DmMotor::new(3, DmModel::Dm4340p48v, 0.25);
        assert_eq!(motor.id(), 3);
        assert_eq!(motor.model(), DmModel::Dm4340p48v);
        assert_eq!(motor.limits(), DmModel::Dm4340p48v.limits());
        assert_eq!(motor.zero_offset(), 0.25);
        assert!(!motor.is_enabled());
        assert_eq!(motor.temperature_c(), 25.0);

        motor.set_state(0.1, 0.2, 0.3);
        assert_eq!(motor.position(), 0.1);
        assert_eq!(motor.velocity(), 0.2);
        assert_eq!(motor.torque(), 0.3);
        motor.set_temperature_c(60.0);
        assert_eq!(motor.temperature_c(), 60.0);

        // A disabled motor ignores the command and coasts to rest.
        let feedback = motor.step(
            0.01,
            &MitCommand {
                position: 1.0,
                kp: 100.0,
                ..MitCommand::default()
            },
            0.0,
        );
        assert_eq!(feedback.error, Some(DmError::Disabled));
        assert_eq!(motor.torque(), 0.0);
        assert!(
            motor.velocity() <= 0.2,
            "the joint must slow down: {}",
            motor.velocity()
        );

        // A non-positive step reports the state without integrating.
        let before = motor.position();
        let feedback = motor.step(0.0, &MitCommand::default(), 0.0);
        assert_eq!(motor.position(), before);
        assert_eq!(feedback.position, before + 0.25);
        assert!(
            motor
                .step(f32::NAN, &MitCommand::default(), 0.0)
                .position
                .is_finite()
        );

        // Disabling an enabled motor drops the torque immediately.
        motor.set_enabled(true);
        assert!(motor.is_enabled());
        motor.step(
            0.001,
            &MitCommand {
                kp: 100.0,
                position: 1.0,
                ..MitCommand::default()
            },
            0.0,
        );
        motor.set_enabled(false);
        assert_eq!(motor.torque(), 0.0);

        // Feedback survives a round trip through the wire format; both the
        // encoder and the decoder report the joint frame plus the zero offset.
        let expected = motor.feedback();
        let decoded = motor.decode(&motor.encode_feedback());
        assert!(
            (decoded.position - expected.position).abs() < 1e-3,
            "{decoded:?}"
        );
        assert!(
            (decoded.velocity - expected.velocity).abs() < 0.05,
            "{decoded:?}"
        );
        assert_eq!(decoded.mos_temp_c, 60.0);
    }
}
