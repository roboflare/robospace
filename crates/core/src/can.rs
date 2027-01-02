//! CAN frame bridge between the simulated RDK X5 and the joint controller.
//!
//! A frame is 12 bytes: channel, flags, id (u16 le), 8 data bytes. The guest
//! relay speaks this to `127.0.0.1:can_port`. Tests call [`CanBridge::inject`]
//! directly.

use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use crate::dm::{self, DmLimits, MitCommand};
use crate::joints::JOINT_COUNT;
use crate::model::{default_motor_bindings, MotorBinding};

pub const FRAME_LEN: usize = 12;

/// Switched 48 V below this is treated as the open-switch 0 V rail.
pub const MOTOR_RAIL_LIVE_V: f64 = 1.0;

#[derive(Debug, Clone, Copy)]
pub struct CanFrame {
    pub channel: u8,
    pub id: u16,
    pub data: [u8; 8],
}

#[derive(Debug, Clone)]
pub struct JointCommand {
    pub command: MitCommand,
    pub from_board: bool,
}

pub struct CanBridge {
    bindings: Vec<MotorBinding>,
    lookup: HashMap<(u8, u16), usize>,
    commands: Mutex<HashMap<usize, JointCommand>>,
    err: Mutex<Vec<u8>>,
    temps: Mutex<Vec<(f32, f32)>>,
    rail_down: AtomicBool,
    feedback: Mutex<Vec<u8>>,
    generation: AtomicU64,
    unmatched: AtomicU64,
    stop: AtomicBool,
    #[cfg(test)]
    fail_writes: AtomicBool,
}

impl CanBridge {
    pub fn new() -> Arc<Self> {
        Self::from_bindings(default_motor_bindings())
    }

    pub fn from_bindings(bindings: Vec<MotorBinding>) -> Arc<Self> {
        let lookup = bindings
            .iter()
            .map(|binding| ((binding.channel, binding.can_id), binding.index))
            .collect();
        Arc::new(Self {
            bindings,
            lookup,
            commands: Mutex::new(HashMap::new()),
            err: Mutex::new(vec![dm::ERR_DISABLED; JOINT_COUNT]),
            temps: Mutex::new(vec![
                (
                    f32::from(dm::IDLE_MOS_TEMP_C),
                    f32::from(dm::IDLE_ROTOR_TEMP_C)
                );
                JOINT_COUNT
            ]),
            rail_down: AtomicBool::new(false),
            feedback: Mutex::new(Vec::new()),
            generation: AtomicU64::new(0),
            unmatched: AtomicU64::new(0),
            stop: AtomicBool::new(false),
            #[cfg(test)]
            fail_writes: AtomicBool::new(false),
        })
    }

    pub fn inject(&self, channel: u8, id: u16, data: [u8; 8]) {
        self.apply(CanFrame { channel, id, data });
    }

    pub fn stage_for_test(&self, index: usize, command: MitCommand, from_board: bool) {
        self.commands.lock().expect("can commands").insert(
            index,
            JointCommand {
                command,
                from_board,
            },
        );
    }

    pub fn apply(&self, frame: CanFrame) {
        let Some(&index) = self.lookup.get(&(frame.channel, frame.id)) else {
            self.unmatched.fetch_add(1, Ordering::Relaxed);
            return;
        };
        if frame.data == dm::CMD_ENABLE {
            self.enable(index);
            return;
        }
        if frame.data == dm::CMD_DISABLE {
            self.disable(index);
            return;
        }
        if frame.data == dm::CMD_CLEAR_ERROR {
            self.clear_error(index);
            return;
        }
        if dm::is_service_frame(&frame.data) {
            return;
        }
        if !self.ready(index) {
            return;
        }
        let command = dm::decode_mit(&frame.data, DmLimits::for_joint(index));
        self.commands.lock().expect("can commands").insert(
            index,
            JointCommand {
                command,
                from_board: true,
            },
        );
    }

    pub fn command(&self, index: usize) -> Option<JointCommand> {
        self.commands
            .lock()
            .expect("can commands")
            .get(&index)
            .cloned()
    }

    pub fn err(&self, index: usize) -> u8 {
        self.err
            .lock()
            .expect("can err")
            .get(index)
            .copied()
            .unwrap_or(dm::ERR_DISABLED)
    }

    pub fn ready(&self, index: usize) -> bool {
        self.err(index) == dm::ERR_ENABLED
    }

    pub fn taken(&self, index: usize) -> bool {
        self.ready(index)
            && self
                .command(index)
                .map(|command| command.from_board)
                .unwrap_or(false)
    }

    /// Record whether the motor 48 V rail is known to be down.
    ///
    /// `None` means the voltage is unknown, so the previous rail state stays.
    /// A live rail does not clear a latched undervoltage; `0xFB` does that.
    pub fn note_motor_rail(&self, voltage_v: Option<f64>) {
        let Some(voltage) = voltage_v else {
            return;
        };
        if voltage < MOTOR_RAIL_LIVE_V {
            self.rail_down.store(true, Ordering::Relaxed);
            self.trip_undervoltage();
        } else {
            self.rail_down.store(false, Ordering::Relaxed);
        }
    }

    pub fn feedback_bytes(&self) -> Vec<u8> {
        self.feedback.lock().expect("can feedback").clone()
    }

    pub fn publish_feedback(&self, positions: &[f32], velocities: &[f32], torques: &[f32]) {
        let mut bytes = Vec::with_capacity(self.bindings.len() * FRAME_LEN);
        let mut temps = self.temps.lock().expect("can temps");
        for binding in &self.bindings {
            let index = binding.index;
            let limits = DmLimits::for_joint(index);
            let torque = torques.get(index).copied().unwrap_or(0.0);
            let slot = &mut temps[index];
            *slot = dm::step_temps(slot.0, slot.1, torque);
            let (mos, rotor) = *slot;
            let data = dm::encode_feedback_temps(
                positions.get(index).copied().unwrap_or(0.0),
                velocities.get(index).copied().unwrap_or(0.0),
                torque,
                limits,
                binding.can_id,
                self.err(index),
                (dm::temp_byte(mos), dm::temp_byte(rotor)),
            );
            bytes.push(binding.channel);
            bytes.push(0);
            bytes.extend_from_slice(&binding.master_id.to_le_bytes());
            bytes.extend_from_slice(&data);
        }
        drop(temps);
        *self.feedback.lock().expect("can feedback") = bytes;
        self.generation.fetch_add(1, Ordering::Relaxed);
    }

    pub fn peak_temps(&self) -> (u8, u8) {
        let temps = self.temps.lock().expect("can temps");
        let mut mos = f32::from(dm::IDLE_MOS_TEMP_C);
        let mut rotor = f32::from(dm::IDLE_ROTOR_TEMP_C);
        for (joint_mos, joint_rotor) in temps.iter() {
            mos = mos.max(*joint_mos);
            rotor = rotor.max(*joint_rotor);
        }
        (dm::temp_byte(mos), dm::temp_byte(rotor))
    }

    pub fn unmatched(&self) -> u64 {
        self.unmatched.load(Ordering::Relaxed)
    }

    pub fn listen(self: &Arc<Self>, host: &str, port: u16) -> Option<JoinHandle<()>> {
        let listener = TcpListener::bind((host, port)).ok()?;
        listener.set_nonblocking(false).ok()?;
        let bridge = Arc::clone(self);
        Some(thread::spawn(move || {
            while !bridge.stop.load(Ordering::Relaxed) {
                let Ok((stream, _)) = listener.accept() else {
                    break;
                };
                let _ = stream.set_nodelay(true);
                let bridge = Arc::clone(&bridge);
                thread::spawn(move || client(stream, bridge));
            }
        }))
    }

    pub fn shutdown(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }

    fn enable(&self, index: usize) {
        if self.err(index) >= dm::ERR_UNDERVOLTAGE {
            return;
        }
        self.set_err(index, dm::ERR_ENABLED);
    }

    fn disable(&self, index: usize) {
        if self.err(index) >= dm::ERR_UNDERVOLTAGE {
            return;
        }
        self.set_err(index, dm::ERR_DISABLED);
        self.drop_command(index);
    }

    fn clear_error(&self, index: usize) {
        if self.rail_down.load(Ordering::Relaxed) {
            self.set_err(index, dm::ERR_UNDERVOLTAGE);
        } else {
            self.set_err(index, dm::ERR_DISABLED);
        }
        self.drop_command(index);
    }

    fn trip_undervoltage(&self) {
        let mut err = self.err.lock().expect("can err");
        for slot in err.iter_mut() {
            *slot = dm::ERR_UNDERVOLTAGE;
        }
        drop(err);
        self.commands.lock().expect("can commands").clear();
    }

    fn set_err(&self, index: usize, value: u8) {
        if let Some(slot) = self.err.lock().expect("can err").get_mut(index) {
            *slot = value;
        }
    }

    fn drop_command(&self, index: usize) {
        self.commands.lock().expect("can commands").remove(&index);
    }
}

fn client(mut stream: TcpStream, bridge: Arc<CanBridge>) {
    let _ = stream.set_read_timeout(Some(Duration::from_millis(20)));
    let mut seen = 0u64;
    let mut buf = [0u8; FRAME_LEN];
    while !bridge.stop.load(Ordering::Relaxed) {
        match stream.read_exact(&mut buf) {
            Ok(()) => {
                let id = u16::from_le_bytes([buf[2], buf[3]]);
                let mut data = [0u8; 8];
                data.copy_from_slice(&buf[4..12]);
                bridge.apply(CanFrame {
                    channel: buf[0],
                    id,
                    data,
                });
            }
            Err(error)
                if error.kind() == std::io::ErrorKind::WouldBlock
                    || error.kind() == std::io::ErrorKind::TimedOut => {}
            Err(_) => break,
        }
        let generation = bridge.generation.load(Ordering::Relaxed);
        if generation != seen {
            let bytes = bridge.feedback.lock().expect("can feedback").clone();
            let failed = stream.write_all(&bytes).is_err();
            #[cfg(test)]
            let failed = failed || bridge.fail_writes.load(Ordering::Relaxed);
            if failed {
                break;
            }
            seen = generation;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dm::{CMD_CLEAR_ERROR, CMD_DISABLE, CMD_ENABLE, CMD_SET_ZERO};
    use crate::joints::{motor_id, JOINT_COUNT};
    use std::io::{Read, Write};
    use std::net::{TcpListener, TcpStream};
    use std::thread;
    use std::time::Duration;

    #[test]
    fn service_frames_drive_enable_and_a_client_round_trips() {
        let bridge = CanBridge::new();
        assert_eq!(bridge.err(0), dm::ERR_DISABLED);
        bridge.inject(0, 99, CMD_ENABLE);
        bridge.inject(0, 99, CMD_DISABLE);
        bridge.inject(0, 99, CMD_SET_ZERO);
        bridge.inject(0, 99, CMD_CLEAR_ERROR);
        bridge.inject(0, 99, [1, 2, 3, 4, 5, 6, 7, 8]);
        assert!(bridge.command(0).is_none());
        bridge.inject(0, motor_id(3), [1, 2, 3, 4, 5, 6, 7, 8]);
        assert!(!bridge.taken(3));
        bridge.inject(0, motor_id(3), CMD_SET_ZERO);
        bridge.inject(0, motor_id(3), CMD_ENABLE);
        assert_eq!(bridge.err(3), dm::ERR_ENABLED);
        assert!(!bridge.taken(3));
        bridge.inject(0, motor_id(3), [1, 2, 3, 4, 5, 6, 7, 8]);
        assert!(bridge.taken(3));
        bridge.inject(1, motor_id(3), [1, 2, 3, 4, 5, 6, 7, 8]);
        assert!(bridge.taken(3));
        assert!(!bridge.taken(9));
        bridge.inject(1, motor_id(9), CMD_ENABLE);
        bridge.inject(1, motor_id(9), [1, 2, 3, 4, 5, 6, 7, 8]);
        assert!(bridge.taken(9));
        bridge.inject(1, motor_id(9), CMD_DISABLE);
        assert_eq!(bridge.err(9), dm::ERR_DISABLED);
        assert!(!bridge.taken(9));
        bridge.stage_for_test(
            1,
            MitCommand {
                position: 0.0,
                velocity: 0.0,
                kp: 0.0,
                kd: 0.0,
                torque: 0.0,
            },
            false,
        );
        assert!(!bridge.taken(1));
        bridge.note_motor_rail(None);
        assert_eq!(bridge.err(3), dm::ERR_ENABLED);
        bridge.note_motor_rail(Some(48.0));
        assert_eq!(bridge.err(3), dm::ERR_ENABLED);
        bridge.note_motor_rail(Some(0.0));
        assert_eq!(bridge.err(3), dm::ERR_UNDERVOLTAGE);
        assert!(!bridge.taken(3));
        bridge.inject(0, motor_id(3), CMD_ENABLE);
        assert_eq!(bridge.err(3), dm::ERR_UNDERVOLTAGE);
        bridge.inject(0, motor_id(3), CMD_DISABLE);
        assert_eq!(bridge.err(3), dm::ERR_UNDERVOLTAGE);
        bridge.inject(0, motor_id(3), [1, 2, 3, 4, 5, 6, 7, 8]);
        assert!(!bridge.taken(3));
        bridge.inject(0, motor_id(3), CMD_CLEAR_ERROR);
        assert_eq!(bridge.err(3), dm::ERR_UNDERVOLTAGE);
        bridge.note_motor_rail(Some(48.0));
        assert_eq!(bridge.err(3), dm::ERR_UNDERVOLTAGE);
        bridge.inject(0, motor_id(3), CMD_CLEAR_ERROR);
        assert_eq!(bridge.err(3), dm::ERR_DISABLED);
        assert_eq!(bridge.err(99), dm::ERR_DISABLED);
        bridge.set_err(99, dm::ERR_ENABLED);

        let held = TcpListener::bind("0.0.0.0:0").unwrap();
        let busy = held.local_addr().unwrap().port();
        assert!(CanBridge::new().listen("127.0.0.1", busy).is_none());
        let unmatched = CanBridge::new();
        unmatched.inject(0, 0x7FF, [0; 8]);
        assert_eq!(unmatched.unmatched(), 1);
        drop(held);

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        drop(listener);
        let bridge = CanBridge::new();
        let handle = bridge.listen("127.0.0.1", port).unwrap();
        bridge.publish_feedback(
            &[0.2; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
        );
        let frames = bridge.feedback_bytes();
        assert_eq!(frames.len(), JOINT_COUNT * FRAME_LEN);
        assert_eq!(frames[0], 0);
        assert_eq!(u16::from_le_bytes([frames[2], frames[3]]), 17);
        assert_eq!(frames[4], 0x01);
        let right_knee = 9 * FRAME_LEN;
        assert_eq!(frames[right_knee], 1);
        assert_eq!(
            u16::from_le_bytes([frames[right_knee + 2], frames[right_knee + 3]]),
            26
        );
        let right_elbow = 22 * FRAME_LEN;
        assert_eq!(frames[right_elbow], 3);
        assert_eq!(
            u16::from_le_bytes([frames[right_elbow + 2], frames[right_elbow + 3]]),
            39
        );
        assert_eq!(frames[right_elbow + 4] & 0x0F, 7);
        assert_eq!(frames[10], dm::IDLE_MOS_TEMP_C);
        assert_eq!(frames[11], dm::IDLE_ROTOR_TEMP_C);
        bridge.publish_feedback(
            &[0.2; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
            &[40.0; JOINT_COUNT],
        );
        let hot = bridge.feedback_bytes();
        assert!(hot[10] > dm::IDLE_MOS_TEMP_C, "mos {}", hot[10]);
        assert!(hot[11] > dm::IDLE_ROTOR_TEMP_C, "rotor {}", hot[11]);
        let peak = bridge.peak_temps();
        assert!(peak.0 > dm::IDLE_MOS_TEMP_C && peak.1 > dm::IDLE_ROTOR_TEMP_C);
        let mut socket = TcpStream::connect(("127.0.0.1", port)).unwrap();
        socket
            .set_read_timeout(Some(Duration::from_millis(200)))
            .unwrap();
        thread::sleep(Duration::from_millis(40));
        let mut buf = [0u8; FRAME_LEN];
        let _ = socket.read(&mut buf);
        let _ = socket.write_all(&[0, 0, 4, 0, 1, 2, 3, 4, 5, 6, 7, 8]);
        thread::sleep(Duration::from_millis(40));
        bridge
            .fail_writes
            .store(true, std::sync::atomic::Ordering::Relaxed);
        bridge.publish_feedback(
            &[0.3; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
        );
        thread::sleep(Duration::from_millis(40));
        drop(socket);
        bridge.shutdown();
        let _ = TcpStream::connect(("127.0.0.1", port));
        let _ = handle.join();
    }
}
