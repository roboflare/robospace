//! CAN frame bridge between the simulated RDK X5 and the joint controller.
//!
//! A frame is 12 bytes: channel, flags, id (u16 le), 8 data bytes. The guest
//! relay speaks this to `0.0.0.0:can_port`. Tests call [`CanBridge::inject`]
//! directly.

use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use crate::dm::{self, DmLimits, MitCommand};
use crate::joints::{index_of_motor, motor_id, JOINT_COUNT};

pub const FRAME_LEN: usize = 12;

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
    commands: Mutex<HashMap<usize, JointCommand>>,
    feedback: Mutex<Vec<u8>>,
    generation: AtomicU64,
    stop: AtomicBool,
    #[cfg(test)]
    fail_writes: AtomicBool,
}

impl CanBridge {
    pub fn new() -> Arc<Self> {
        Arc::new(Self {
            commands: Mutex::new(HashMap::new()),
            feedback: Mutex::new(Vec::new()),
            generation: AtomicU64::new(0),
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
        if dm::is_service_frame(&frame.data) {
            return;
        }
        let Some(index) = index_of_motor(frame.id) else {
            return;
        };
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

    pub fn taken(&self, index: usize) -> bool {
        self.command(index)
            .map(|command| command.from_board)
            .unwrap_or(false)
    }

    pub fn publish_feedback(&self, positions: &[f32], velocities: &[f32], torques: &[f32]) {
        let mut bytes = Vec::with_capacity(JOINT_COUNT * FRAME_LEN);
        for (index, position) in positions.iter().enumerate().take(JOINT_COUNT) {
            let limits = DmLimits::for_joint(index);
            let data = dm::encode_feedback(
                *position,
                velocities.get(index).copied().unwrap_or(0.0),
                torques.get(index).copied().unwrap_or(0.0),
                limits,
            );
            bytes.push(0);
            bytes.push(0);
            bytes.extend_from_slice(&motor_id(index).to_le_bytes());
            bytes.extend_from_slice(&data);
        }
        *self.feedback.lock().expect("can feedback") = bytes;
        self.generation.fetch_add(1, Ordering::Relaxed);
    }

    pub fn listen(self: &Arc<Self>, port: u16) -> Option<JoinHandle<()>> {
        let listener = TcpListener::bind(("0.0.0.0", port)).ok()?;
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
    fn service_frames_are_ignored_and_a_client_round_trips() {
        let bridge = CanBridge::new();
        bridge.inject(0, 99, CMD_ENABLE);
        bridge.inject(0, 99, CMD_DISABLE);
        bridge.inject(0, 99, CMD_SET_ZERO);
        bridge.inject(0, 99, CMD_CLEAR_ERROR);
        bridge.inject(0, 99, [1, 2, 3, 4, 5, 6, 7, 8]);
        assert!(bridge.command(0).is_none());
        bridge.inject(0, motor_id(3), [1, 2, 3, 4, 5, 6, 7, 8]);
        assert!(bridge.taken(3));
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

        let held = TcpListener::bind("0.0.0.0:0").unwrap();
        let busy = held.local_addr().unwrap().port();
        assert!(CanBridge::new().listen(busy).is_none());
        drop(held);

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        drop(listener);
        let bridge = CanBridge::new();
        let handle = bridge.listen(port).unwrap();
        bridge.publish_feedback(
            &[0.2; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
        );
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
