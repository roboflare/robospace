//! TCP relay agent for a real RDK X5.
//!
//! The simulator runs on a workstation; the robot's deploy stack talks to
//! SocketCAN interfaces and a serial IMU. This agent sits on the robot and
//! bridges the two: frames the simulator produces are replayed on the real
//! interfaces, and frames the deploy stack sends come back over TCP.
//!
//! [`Transport`] is the only platform-specific part, so the relay loop and the
//! loopback check run (and are tested) on every platform.

use std::collections::VecDeque;
use std::io;
use std::net::{TcpListener, TcpStream};
use std::sync::mpsc::{self, TryRecvError};
use std::thread;
use std::time::Duration;

use robospace_core::bus::tcp;
pub use robospace_core::bus::{CanFrame, RELAY_VERSION, RelayMessage};

#[cfg(target_os = "linux")]
pub mod linux;

/// The hardware side of the relay.
pub trait Transport {
    /// Put one frame on `channel` (`0..4`, i.e. `can0..3`).
    fn send_can(&mut self, channel: u8, frame: &CanFrame) -> io::Result<()>;
    /// Frames the deploy stack has sent since the last call.
    fn recv_can(&mut self) -> io::Result<Vec<(u8, CanFrame)>>;
    /// Bytes for the IMU serial port.
    fn send_imu(&mut self, bytes: &[u8]) -> io::Result<()>;
}

/// Run the relay until the simulator disconnects.
///
/// A reader thread owns the read half, so the loop can poll the hardware on a
/// short interval instead of blocking on either side.
pub fn relay(stream: TcpStream, transport: &mut dyn Transport) -> io::Result<()> {
    stream.set_nodelay(true)?;
    let mut writer = stream.try_clone()?;
    let mut reader_stream = stream;
    let (sender, receiver) = mpsc::channel();

    let reader = thread::spawn(move || {
        // `Err` and a clean end of stream both end the session.
        while let Ok(Some(message)) = tcp::read_message(&mut reader_stream) {
            if sender.send(message).is_err() {
                break;
            }
        }
    });

    loop {
        for (channel, frame) in transport.recv_can()? {
            tcp::write_message(&mut writer, &RelayMessage::Can { channel, frame })?;
        }

        loop {
            match receiver.try_recv() {
                Ok(RelayMessage::Can { channel, frame }) => transport.send_can(channel, &frame)?,
                Ok(RelayMessage::Imu { bytes }) => transport.send_imu(&bytes)?,
                Ok(RelayMessage::Ping { seq }) => {
                    tcp::write_message(&mut writer, &RelayMessage::Pong { seq })?;
                }
                Ok(RelayMessage::Hello { .. }) | Ok(RelayMessage::Pong { .. }) => {}
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    let _ = reader.join();
                    return Ok(());
                }
            }
        }

        thread::sleep(Duration::from_millis(1));
    }
}

/// In-process round trip: a mock hardware side, the real relay and a socket.
///
/// This is what `robospace-agent --loopback` runs and what the test asserts, so
/// the acceptance check does not need a robot.
pub fn loopback() -> io::Result<()> {
    let listener = TcpListener::bind("127.0.0.1:0")?;
    let address = listener.local_addr()?;

    let command = CanFrame::from_payload(0x13, &[1, 2, 3, 4, 5, 6, 7, 8]);
    let feedback = CanFrame::from_payload(0x13 + 16, &[0x11, 0x7F, 0xFF, 0, 0, 0, 25, 25]);

    let mut transport = MockTransport::default();
    transport.outbox.push_back((1, feedback));

    let client_command = command;
    let client_feedback = feedback;
    thread::scope(|scope| -> io::Result<()> {
        scope.spawn(move || -> io::Result<()> {
            let mut stream = TcpStream::connect(address)?;
            tcp::write_message(
                &mut stream,
                &RelayMessage::Can {
                    channel: 0,
                    frame: client_command,
                },
            )?;
            loop {
                match tcp::read_message(&mut stream)? {
                    Some(RelayMessage::Can { channel, frame }) => {
                        if (channel, frame) != (1, client_feedback) {
                            return Err(io::Error::other("the relay returned the wrong frame"));
                        }
                        return Ok(());
                    }
                    Some(_) => continue,
                    None => return Err(io::Error::other("the relay closed early")),
                }
            }
        });

        let (stream, _) = listener.accept()?;
        relay(stream, &mut transport)
    })?;

    if transport.sent != vec![(0, command)] {
        return Err(io::Error::other(
            "the relay did not deliver the command to the hardware side",
        ));
    }
    Ok(())
}

/// Hardware stand-in for [`loopback`] and the relay test.
#[derive(Debug, Default)]
pub struct MockTransport {
    /// Frames the "deploy stack" would send.
    pub outbox: VecDeque<(u8, CanFrame)>,
    /// Frames the relay delivered to the hardware.
    pub sent: Vec<(u8, CanFrame)>,
    /// Bytes written to the "serial port".
    pub imu: Vec<u8>,
}

impl Transport for MockTransport {
    fn send_can(&mut self, channel: u8, frame: &CanFrame) -> io::Result<()> {
        self.sent.push((channel, *frame));
        Ok(())
    }

    fn recv_can(&mut self) -> io::Result<Vec<(u8, CanFrame)>> {
        Ok(self.outbox.drain(..).collect())
    }

    fn send_imu(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.imu.extend_from_slice(bytes);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_frame_crosses_the_relay_both_ways() {
        loopback().expect("the relay must round trip");
    }

    #[test]
    fn the_mock_transport_records_what_the_relay_sends() {
        let mut transport = MockTransport::default();
        let frame = CanFrame::from_payload(1, &[9, 9]);
        transport.send_can(2, &frame).expect("send");
        transport.send_imu(&[0x5A, 0xA5]).expect("imu");
        assert_eq!(transport.sent, vec![(2, frame)]);
        assert_eq!(transport.imu, vec![0x5A, 0xA5]);
    }

    /// The agent's relay against the server half `sim up --mode tcp` runs: a
    /// command frame from the deploy stack must become a joint target, and the
    /// measured state must come back as feedback frames.
    #[test]
    fn the_relay_drives_the_hardware_bridge() {
        use robospace_core::JOINT_COUNT;
        use robospace_core::bus::bridge::{HardwareBridge, MotorSlotSpec};
        use robospace_core::devices::dm_motor::{DmModel, DmMotor, MitCommand};
        use robospace_core::protocol::JointState;

        let listener = robospace_core::bus::RelayServer::bind("127.0.0.1:0").expect("bind");
        let address = listener.local_addr().expect("address");
        let model = DmModel::Dm10010l48v;

        let command = DmMotor::new(1, model, 0.0).encode_command(&MitCommand {
            position: 0.2,
            ..Default::default()
        });

        let client = thread::spawn(move || {
            let mut transport = MockTransport::default();
            transport
                .outbox
                .push_back((0, CanFrame::new(1, command, 8)));
            let stream = TcpStream::connect(address).expect("connect");
            relay(stream, &mut transport).expect("relay");
            transport
        });

        let mut bridge = HardwareBridge::new(
            [MotorSlotSpec {
                joint: 0,
                id: 1,
                channel: 0,
                model,
                sign: 1.0,
                zero_offset: 0.0,
            }],
            16,
        );
        let joints = JointState {
            position: [0.3; JOINT_COUNT],
            ..Default::default()
        };

        let mut connection = listener.accept().expect("accept");
        match connection.recv().expect("recv") {
            Some(RelayMessage::Can { channel, frame }) => {
                assert_eq!(channel, 0);
                bridge.ingest(&frame, &joints, 0);
            }
            other => panic!("expected a CAN command, got {other:?}"),
        }
        assert!((bridge.targets()[0] - 0.2).abs() < 1e-3);
        for outbound in bridge.feedback(&joints) {
            connection
                .send(&RelayMessage::Can {
                    channel: outbound.channel,
                    frame: outbound.frame,
                })
                .expect("feedback");
        }
        drop(connection);

        let transport = client.join().expect("client thread");
        assert_eq!(transport.sent.len(), 1, "one feedback frame");
        let (channel, frame) = transport.sent[0];
        assert_eq!(channel, 0);
        assert_eq!(frame.id, 1 + 16, "feedback id carries the master offset");
    }

    fn relay_with_client(
        client: impl FnOnce(TcpStream) -> io::Result<()> + Send + 'static,
        transport: &mut dyn Transport,
    ) -> io::Result<()> {
        let listener = TcpListener::bind("127.0.0.1:0")?;
        let address = listener.local_addr()?;
        thread::scope(|scope| {
            let client = scope.spawn(move || {
                let stream = TcpStream::connect(address)?;
                client(stream)
            });
            let (stream, _) = listener.accept()?;
            let result = relay(stream, transport);
            client.join().expect("client thread")?;
            result
        })
    }

    #[derive(Debug, Clone, Copy)]
    enum FailAt {
        RecvCan,
        SendCan,
        SendImu,
    }

    #[derive(Debug, Default)]
    struct FailingTransport {
        fail_at: Option<FailAt>,
        attempts: Vec<&'static str>,
    }

    impl FailingTransport {
        fn new(fail_at: FailAt) -> Self {
            Self {
                fail_at: Some(fail_at),
                ..Self::default()
            }
        }
    }

    impl Transport for FailingTransport {
        fn send_can(&mut self, _channel: u8, _frame: &CanFrame) -> io::Result<()> {
            self.attempts.push("send_can");
            if matches!(self.fail_at, Some(FailAt::SendCan)) {
                Err(io::Error::other("send_can failed"))
            } else {
                Ok(())
            }
        }

        fn recv_can(&mut self) -> io::Result<Vec<(u8, CanFrame)>> {
            self.attempts.push("recv_can");
            if matches!(self.fail_at, Some(FailAt::RecvCan)) {
                Err(io::Error::other("recv_can failed"))
            } else {
                Ok(Vec::new())
            }
        }

        fn send_imu(&mut self, _bytes: &[u8]) -> io::Result<()> {
            self.attempts.push("send_imu");
            if matches!(self.fail_at, Some(FailAt::SendImu)) {
                Err(io::Error::other("send_imu failed"))
            } else {
                Ok(())
            }
        }
    }

    #[test]
    fn a_ping_round_trips_without_touching_the_transport() {
        let mut transport = MockTransport::default();
        relay_with_client(
            |mut stream| {
                tcp::write_message(&mut stream, &RelayMessage::Ping { seq: 42 })?;
                match tcp::read_message(&mut stream)? {
                    Some(RelayMessage::Pong { seq }) => assert_eq!(seq, 42),
                    other => panic!("expected a pong, got {other:?}"),
                }
                Ok(())
            },
            &mut transport,
        )
        .expect("the relay must answer a ping");

        assert!(transport.sent.is_empty());
        assert!(transport.imu.is_empty());
    }

    #[test]
    fn hello_and_pong_messages_are_ignored() {
        let mut transport = MockTransport::default();
        relay_with_client(
            |mut stream| {
                tcp::write_message(
                    &mut stream,
                    &RelayMessage::Hello {
                        version: RELAY_VERSION,
                        can: vec!["can0".to_string()],
                        imu: None,
                    },
                )?;
                tcp::write_message(&mut stream, &RelayMessage::Pong { seq: 1 })?;
                tcp::write_message(&mut stream, &RelayMessage::Ping { seq: 2 })?;
                match tcp::read_message(&mut stream)? {
                    Some(RelayMessage::Pong { seq }) => assert_eq!(seq, 2),
                    other => panic!("expected the ping to be answered, got {other:?}"),
                }
                Ok(())
            },
            &mut transport,
        )
        .expect("the relay must keep running after ignored messages");

        assert!(transport.sent.is_empty());
        assert!(transport.imu.is_empty());
        assert!(transport.outbox.is_empty());
    }

    #[test]
    fn recv_can_errors_stop_the_relay() {
        let mut transport = FailingTransport::new(FailAt::RecvCan);
        let error = relay_with_client(|_| Ok(()), &mut transport)
            .expect_err("the hardware error must be propagated");
        assert!(error.to_string().contains("recv_can failed"), "{error}");
        assert!(transport.attempts.contains(&"recv_can"));
    }

    #[test]
    fn send_can_errors_are_propagated() {
        let mut transport = FailingTransport::new(FailAt::SendCan);
        let frame = CanFrame::from_payload(0x13, &[1, 2]);
        let error = relay_with_client(
            move |mut stream| {
                tcp::write_message(&mut stream, &RelayMessage::Can { channel: 0, frame })
            },
            &mut transport,
        )
        .expect_err("the hardware error must reach the caller");
        assert!(error.to_string().contains("send_can failed"), "{error}");
        assert!(transport.attempts.contains(&"send_can"));
    }

    #[test]
    fn the_reader_stops_after_the_relay_has_exited() {
        // The first frame makes the relay fail; the second arrives after its
        // receiver was dropped, exercising the reader thread's exit path.
        let mut transport = FailingTransport::new(FailAt::SendCan);
        let message = RelayMessage::Can {
            channel: 0,
            frame: CanFrame::from_payload(0x13, &[1]),
        };
        let error = relay_with_client(
            move |mut stream| {
                tcp::write_message(&mut stream, &message)?;
                thread::sleep(Duration::from_millis(100));
                tcp::write_message(&mut stream, &message)?;
                Ok(())
            },
            &mut transport,
        )
        .expect_err("the first send_can still fails");
        assert!(error.to_string().contains("send_can failed"), "{error}");
    }

    #[test]
    fn send_imu_errors_are_propagated() {
        let mut transport = FailingTransport::new(FailAt::SendImu);
        let error = relay_with_client(
            |mut stream| {
                tcp::write_message(
                    &mut stream,
                    &RelayMessage::Imu {
                        bytes: vec![0x5A, 0xA5],
                    },
                )
            },
            &mut transport,
        )
        .expect_err("the hardware error must be propagated");
        assert!(error.to_string().contains("send_imu failed"), "{error}");
        assert!(transport.attempts.contains(&"send_imu"));
    }
}
