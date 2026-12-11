//! Hardware bridge: the DM motor models answering on a real bus.
//!
//! In `topic` mode the engine's own policy closes the loop. In `vcan`, `pty`
//! and `tcp` modes the *deploy stack* does: its inference node packs MIT
//! commands onto `can0..3`, and the simulator has to answer like 23 motors
//! would. This type is that answer:
//!
//! * command frames become joint targets for the physics backend;
//! * the measured joint state becomes feedback frames;
//! * the broadcast control frames the driver sends (`enable`, `disable`,
//!   `set zero`, `clear error`) are honoured, because `/init_motors` and
//!   `/set_zeros` are the first two things the deploy stack does;
//! * a motor that has not been addressed for [`OFFLINE_TIMEOUT_US`] is
//!   reported offline, the same 100 ms rule the driver applies to feedback.

use crate::JOINT_COUNT;
use crate::devices::dm_motor::{
    CMD_CLEAR_ERROR, CMD_DISABLE, CMD_ENABLE, CMD_SET_ZERO, DmModel, DmMotor,
};
use crate::protocol::JointState;
use crate::sim::MotorBinding;

use super::frame::CanFrame;

/// Identifier the driver uses for commands addressed to every motor.
pub const BROADCAST_ID: u32 = 0x7FF;

/// A motor with no command for this long counts as offline, matching the
/// driver's own watchdog.
pub const OFFLINE_TIMEOUT_US: u64 = 100_000;

/// One actuated joint as the bus sees it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorSlotSpec {
    /// Index into [`crate::JOINT_NAMES`].
    pub joint: usize,
    /// DM CAN id of the command frame.
    pub id: u16,
    /// CAN channel index `0..CAN_CHANNELS`.
    pub channel: u8,
    pub model: DmModel,
    /// `+1` or `-1`, applied between the joint and the motor frame.
    pub sign: f32,
    /// Encoder zero, rad.
    pub zero_offset: f32,
}

impl MotorSlotSpec {
    pub fn from_binding(joint: usize, binding: &MotorBinding) -> Self {
        Self {
            joint,
            id: binding.id,
            channel: binding.channel,
            model: binding.model,
            sign: binding.sign,
            zero_offset: binding.zero_offset,
        }
    }
}

/// A frame the bridge wants on the bus, with the channel it belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OutboundFrame {
    pub channel: u8,
    pub frame: CanFrame,
}

/// What one received frame did.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Ingest {
    /// Set when the frame was a broadcast control frame.
    pub control: Option<Control>,
    /// Motors that took a position command from this frame.
    pub commands: usize,
    /// Frames with an unknown id, a short payload or an unknown control code.
    pub ignored: usize,
}

/// Broadcast control frames the driver sends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Control {
    /// `/init_motors`: enable every motor.
    Enable,
    /// Disable every motor.
    Disable,
    /// `/set_zeros`: store the current position as zero.
    SetZero,
    /// Clear latched errors (none are latched by the simulator).
    ClearError,
}

impl Control {
    /// Decode a broadcast payload, if it is one.
    pub fn from_payload(data: &[u8; 8]) -> Option<Self> {
        match *data {
            CMD_ENABLE => Some(Control::Enable),
            CMD_DISABLE => Some(Control::Disable),
            CMD_SET_ZERO => Some(Control::SetZero),
            CMD_CLEAR_ERROR => Some(Control::ClearError),
            _ => None,
        }
    }
}

/// One motor on the bus.
#[derive(Debug)]
struct Slot {
    /// Device model: limits, enable state, temperature and the wire codec.
    /// Its own zero offset stays at zero because the bridge applies the
    /// encoder zero and the direction explicitly.
    motor: DmMotor,
    joint: usize,
    channel: u8,
    sign: f32,
    zero: f32,
    last_command_us: u64,
}

/// The 23 motors the deploy stack expects to find.
#[derive(Debug)]
pub struct HardwareBridge {
    slots: Vec<Slot>,
    targets: [f32; JOINT_COUNT],
    master_offset: u16,
    enabled: bool,
    received: u64,
}

impl HardwareBridge {
    /// Build the bridge from the robot's motor bindings.
    ///
    /// `master_offset` is `robot.yaml: motors.master_id_offset`, added to a
    /// motor id to obtain its feedback id.
    pub fn new(specs: impl IntoIterator<Item = MotorSlotSpec>, master_offset: u16) -> Self {
        let slots: Vec<Slot> = specs
            .into_iter()
            .map(|spec| Slot {
                motor: DmMotor::new(spec.id, spec.model, 0.0),
                joint: spec.joint,
                channel: spec.channel,
                sign: if spec.sign < 0.0 { -1.0 } else { 1.0 },
                zero: spec.zero_offset,
                last_command_us: 0,
            })
            .collect();
        Self {
            slots,
            targets: [0.0; JOINT_COUNT],
            master_offset,
            enabled: false,
            received: 0,
        }
    }

    /// Joint position targets decoded from the last commands.
    pub fn targets(&self) -> [f32; JOINT_COUNT] {
        self.targets
    }

    /// True once `/init_motors` has enabled the bus.
    pub fn enabled(&self) -> bool {
        self.enabled
    }

    /// Frames consumed since the bridge was created.
    pub fn received(&self) -> u64 {
        self.received
    }

    /// Motors the bridge answers for.
    pub fn motors(&self) -> usize {
        self.slots.len()
    }

    /// Number of motors with a command inside the watchdog window.
    pub fn online(&self, now_us: u64) -> usize {
        self.slots
            .iter()
            .filter(|slot| slot.last_command_us != 0 && self.fresh(slot, now_us))
            .count()
    }

    /// Joint indices whose motor has gone quiet.
    pub fn offline(&self, now_us: u64) -> Vec<usize> {
        self.slots
            .iter()
            .filter(|slot| slot.last_command_us != 0 && !self.fresh(slot, now_us))
            .map(|slot| slot.joint)
            .collect()
    }

    fn fresh(&self, slot: &Slot, now_us: u64) -> bool {
        now_us.saturating_sub(slot.last_command_us) <= OFFLINE_TIMEOUT_US
    }

    /// Consume one frame from the bus.
    ///
    /// `joints` supplies the current pose, which `set zero` needs: the command
    /// stores whatever position the motor is at as its new zero.
    pub fn ingest(&mut self, frame: &CanFrame, joints: &JointState, now_us: u64) -> Ingest {
        self.received += 1;
        if frame.dlc != 8 {
            return Ingest {
                ignored: 1,
                ..Ingest::default()
            };
        }

        if frame.id == BROADCAST_ID {
            let Some(control) = Control::from_payload(&frame.data) else {
                return Ingest {
                    ignored: 1,
                    ..Ingest::default()
                };
            };
            match control {
                Control::Enable => self.set_enabled(true),
                Control::Disable => self.set_enabled(false),
                Control::SetZero => self.set_zeros(joints),
                Control::ClearError => {}
            }
            return Ingest {
                control: Some(control),
                ..Ingest::default()
            };
        }

        let Some(index) = self.slot_index(frame.id) else {
            return Ingest {
                ignored: 1,
                ..Ingest::default()
            };
        };
        let slot = &mut self.slots[index];
        let command = slot.motor.decode_command(&frame.data);
        // The driver packs `(joint - zero) * sign`, so the wire carries the
        // motor frame and the joint is recovered by inverting that map.
        self.targets[slot.joint] = command.position * slot.sign + slot.zero;
        slot.last_command_us = now_us;
        Ingest {
            commands: 1,
            ..Ingest::default()
        }
    }

    /// Feedback frames for the measured joint state, one per motor.
    pub fn feedback(&mut self, joints: &JointState) -> Vec<OutboundFrame> {
        let mut frames = Vec::with_capacity(self.slots.len());
        for slot in &mut self.slots {
            let joint = slot.joint;
            let position = (joints.position[joint] - slot.zero) * slot.sign;
            let velocity = joints.velocity[joint] * slot.sign;
            let torque = joints.torque[joint] * slot.sign;
            slot.motor.set_state(position, velocity, torque);
            frames.push(OutboundFrame {
                channel: slot.channel,
                frame: CanFrame::new(
                    u32::from(slot.motor.id()) + u32::from(self.master_offset),
                    slot.motor.encode_feedback(),
                    8,
                ),
            });
        }
        frames
    }

    /// Latched error of every motor, for the bring-up status line.
    pub fn faulted(&self) -> Vec<usize> {
        self.slots
            .iter()
            .filter(|slot| {
                slot.motor
                    .feedback()
                    .error
                    .is_some_and(crate::devices::dm_motor::DmError::is_fault)
            })
            .map(|slot| slot.joint)
            .collect()
    }

    /// Encoder zeros currently in force, per joint.
    pub fn zero_offsets(&self) -> [f32; JOINT_COUNT] {
        let mut zeros = [0.0; JOINT_COUNT];
        for slot in &self.slots {
            zeros[slot.joint] = slot.zero;
        }
        zeros
    }

    fn slot_index(&self, id: u32) -> Option<usize> {
        self.slots
            .iter()
            .position(|slot| u32::from(slot.motor.id()) == id)
    }

    fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
        for slot in &mut self.slots {
            slot.motor.set_enabled(enabled);
        }
    }

    fn set_zeros(&mut self, joints: &JointState) {
        for slot in &mut self.slots {
            // The driver expects a disabled motor to refuse the command; the
            // real one stores the zero anyway once it is enabled.
            slot.zero = joints.position[slot.joint];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::devices::dm_motor::DmError;
    use crate::sim::MotorBinding;

    fn specs() -> Vec<MotorSlotSpec> {
        vec![
            MotorSlotSpec {
                joint: 0,
                id: 1,
                channel: 0,
                model: DmModel::Dm10010l48v,
                sign: 1.0,
                zero_offset: 0.0,
            },
            MotorSlotSpec {
                joint: 12,
                id: 13,
                channel: 1,
                model: DmModel::Dm4340p48v,
                sign: -1.0,
                zero_offset: 2.093,
            },
        ]
    }

    fn bridge() -> HardwareBridge {
        HardwareBridge::new(specs(), 16)
    }

    fn joints() -> JointState {
        JointState {
            position: [0.25; JOINT_COUNT],
            velocity: [0.5; JOINT_COUNT],
            torque: [1.0; JOINT_COUNT],
            target: [0.0; JOINT_COUNT],
        }
    }

    fn broadcast(data: [u8; 8]) -> CanFrame {
        CanFrame::new(BROADCAST_ID, data, 8)
    }

    #[test]
    fn a_broadcast_enable_turns_every_motor_on() {
        let mut bridge = bridge();
        assert!(!bridge.enabled());
        let outcome = bridge.ingest(&broadcast(CMD_ENABLE), &joints(), 0);
        assert_eq!(outcome.control, Some(Control::Enable));
        assert!(bridge.enabled());

        let frames = bridge.feedback(&joints());
        assert_eq!(frames.len(), 2);
        for outbound in frames {
            let error = outbound.frame.data[0] >> 4;
            assert_eq!(DmError::from_code(error), DmError::Enabled);
        }

        bridge.ingest(&broadcast(CMD_DISABLE), &joints(), 0);
        assert!(!bridge.enabled());
        let error = bridge.feedback(&joints())[0].frame.data[0] >> 4;
        assert_eq!(DmError::from_code(error), DmError::Disabled);
    }

    #[test]
    fn set_zero_makes_the_current_pose_read_zero() {
        let mut bridge = bridge();
        bridge.ingest(&broadcast(CMD_ENABLE), &joints(), 0);
        let outcome = bridge.ingest(&broadcast(CMD_SET_ZERO), &joints(), 0);
        assert_eq!(outcome.control, Some(Control::SetZero));
        assert_eq!(bridge.zero_offsets()[0], 0.25);
        assert_eq!(bridge.zero_offsets()[12], 0.25);

        for outbound in bridge.feedback(&joints()) {
            // Byte 1..3 is the 16-bit position, midscale at motor zero.
            let raw = (u16::from(outbound.frame.data[1]) << 8) | u16::from(outbound.frame.data[2]);
            assert!(
                raw.abs_diff(0x7FFF) <= 1,
                "position raw {raw} is not midscale"
            );
        }
    }

    #[test]
    fn a_command_frame_sets_the_joint_target() {
        let mut bridge = bridge();
        let motor = DmMotor::new(13, DmModel::Dm4340p48v, 2.093);
        // The driver packs the joint frame, so encode through the device model.
        let command = crate::devices::dm_motor::MitCommand {
            position: 1.9,
            kp: 100.0,
            ..Default::default()
        };
        let frame = CanFrame::new(13, motor.encode_command(&command), 8);
        let outcome = bridge.ingest(&frame, &joints(), 1_000);
        assert_eq!(outcome.commands, 1);
        // `encode_command` put `1.9 - 2.093` on the wire; the bridge applies
        // sign -1 and adds the slot's zero back.
        let packed = 1.9 - 2.093;
        assert!((bridge.targets()[12] - (-packed + 2.093)).abs() < 1e-3);
    }

    #[test]
    fn feedback_frames_round_trip_through_the_driver_decoder() {
        let mut bridge = bridge();
        bridge.ingest(&broadcast(CMD_ENABLE), &joints(), 0);
        let frames = bridge.feedback(&joints());
        assert_eq!(frames[0].channel, 0);
        assert_eq!(frames[0].frame.id, 1 + 16);
        assert_eq!(frames[1].frame.id, 13 + 16);
        assert_eq!(frames[1].channel, 1);

        let decoded = crate::devices::dm_motor::decode_feedback(
            &frames[1].frame.data,
            DmModel::Dm4340p48v.limits(),
            2.093,
        );
        // The driver adds the zero back and the robot layer applies the sign,
        // so the two steps together recover the joint position.
        let motor = decoded.position - 2.093;
        let joint = -motor + 2.093;
        assert!((joint - 0.25).abs() < 1e-3, "decoded joint {joint}");
        assert!((decoded.velocity + 0.5).abs() < 0.02);
    }

    #[test]
    fn a_motor_goes_offline_after_one_hundred_milliseconds() {
        let mut bridge = bridge();
        let motor = DmMotor::new(1, DmModel::Dm10010l48v, 0.0);
        let frame = CanFrame::new(1, motor.encode_command(&Default::default()), 8);
        bridge.ingest(&frame, &joints(), 1_000_000);

        assert_eq!(bridge.online(1_050_000), 1);
        assert!(bridge.offline(1_050_000).is_empty());
        assert_eq!(
            bridge.online(1_100_000),
            1,
            "exactly 100 ms is still online"
        );
        assert_eq!(bridge.online(1_100_001), 0);
        assert_eq!(bridge.offline(1_100_001), vec![0]);
    }

    #[test]
    fn unknown_ids_and_short_frames_are_ignored() {
        let mut bridge = bridge();
        let unknown = CanFrame::new(99, [0u8; 8], 8);
        assert_eq!(bridge.ingest(&unknown, &joints(), 0).ignored, 1);

        let short = CanFrame::new(1, [0u8; 8], 4);
        assert_eq!(bridge.ingest(&short, &joints(), 0).ignored, 1);

        let mystery = broadcast([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00]);
        assert_eq!(bridge.ingest(&mystery, &joints(), 0).ignored, 1);
        assert!(!bridge.enabled());
    }

    #[test]
    fn clear_error_is_accepted_and_changes_nothing() {
        let mut bridge = bridge();
        let outcome = bridge.ingest(&broadcast(CMD_CLEAR_ERROR), &joints(), 0);
        assert_eq!(outcome.control, Some(Control::ClearError));
        assert!(!bridge.enabled());
        assert!(bridge.faulted().is_empty());
    }

    #[test]
    fn a_slot_spec_mirrors_the_hardware_binding() {
        let binding = MotorBinding {
            id: 7,
            channel: 2,
            model: DmModel::Dm4340p48v,
            sign: -1.0,
            zero_offset: 0.5,
            close_chain: true,
        };
        let slot = MotorSlotSpec::from_binding(5, &binding);
        assert_eq!(slot.joint, 5);
        assert_eq!(slot.id, 7);
        assert_eq!(slot.channel, 2);
        assert_eq!(slot.model, DmModel::Dm4340p48v);
        assert_eq!(slot.sign, -1.0);
        assert_eq!(slot.zero_offset, 0.5);
    }

    #[test]
    fn the_bridge_reports_its_motors_and_watchdog() {
        let mut bridge = bridge();
        assert_eq!(bridge.motors(), 2);
        assert_eq!(bridge.received(), 0);
        assert_eq!(bridge.online(0), 0);
        assert!(bridge.offline(0).is_empty(), "no command was ever sent");
        assert!(bridge.faulted().is_empty());
        assert_eq!(bridge.zero_offsets()[12], 2.093);
        assert_eq!(bridge.targets(), [0.0; JOINT_COUNT]);

        // A command brings the motor online until the watchdog expires.
        let command = CanFrame::from_payload(1, &[0u8; 8]);
        let outcome = bridge.ingest(&command, &joints(), 1_000);
        assert_eq!(outcome.commands, 1);
        assert_eq!(bridge.online(1_000), 1);
        assert_eq!(bridge.received(), 1);
        assert_eq!(bridge.offline(1_000), Vec::<usize>::new());
        assert_eq!(
            bridge.offline(1_000 + OFFLINE_TIMEOUT_US + 1),
            vec![0],
            "only the commanded motor can go quiet"
        );
    }
}
