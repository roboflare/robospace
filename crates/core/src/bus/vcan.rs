//! SocketCAN link: the simulator's DM motors on a real `canN` interface.
//!
//! On a workstation those interfaces are `vcan` devices, so the unmodified
//! deploy stack sees ordinary SocketCAN traffic. WSL2 has no `vcan` module, so
//! this path is exercised on a Linux host; when the interface is missing the
//! error carries the three commands that create it.

use socketcan::{CanSocket, EmbeddedFrame, ExtendedId, Frame, Id, Socket, StandardId};

use super::frame::CanFrame;
use crate::{Error, Result};

/// One SocketCAN interface.
#[derive(Debug)]
pub struct VcanBus {
    name: String,
    socket: CanSocket,
}

impl VcanBus {
    /// Open `interface` and switch it to non-blocking.
    pub fn open(interface: &str, bitrate: u32) -> Result<Self> {
        let socket = CanSocket::open(interface).map_err(|error| {
            Error::Bus(format!(
                "opening {interface}: {error}\n{}",
                setup_script(interface, bitrate)
            ))
        })?;
        socket
            .set_nonblocking(true)
            .map_err(|error| Error::Bus(format!("{interface}: {error}")))?;
        Ok(Self {
            name: interface.to_string(),
            socket,
        })
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    /// Queue one frame; `EAGAIN` means the socket buffer is full, which the
    /// caller may treat as a dropped frame.
    pub fn send(&self, frame: &CanFrame) -> Result<bool> {
        let id: Option<Id> = match frame.id {
            0..=0x7FF => StandardId::new(frame.id as u16).map(Id::Standard),
            other => ExtendedId::new(other).map(Id::Extended),
        };
        let Some(id) = id else {
            return Err(Error::Bus(format!(
                "CAN id 0x{:X} does not fit the 29-bit format",
                frame.id
            )));
        };
        let wire = socketcan::CanFrame::new(id, frame.payload())
            .ok_or_else(|| Error::Bus("frame rejected by socketcan".to_string()))?;
        match self.socket.write_frame(&wire) {
            Ok(()) => Ok(true),
            Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => Ok(false),
            Err(error) => Err(Error::Bus(format!("{}: {error}", self.name))),
        }
    }

    /// Drain everything the deploy stack has sent since the last call.
    pub fn receive(&self) -> Result<Vec<CanFrame>> {
        let mut frames = Vec::new();
        loop {
            match self.socket.read_frame() {
                Ok(wire) => frames.push(convert(&wire)),
                Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(error) => return Err(Error::Bus(format!("{}: {error}", self.name))),
            }
        }
        Ok(frames)
    }
}

fn convert(wire: &socketcan::CanFrame) -> CanFrame {
    let mut data = [0u8; 8];
    let payload = wire.data();
    let length = payload.len().min(8);
    data[..length].copy_from_slice(&payload[..length]);
    CanFrame::new(wire.raw_id(), data, length as u8)
}

/// The three commands that create a virtual CAN interface.
///
/// Kept as a script so `doctor` and the error message cannot drift apart.
pub fn setup_script(interface: &str, bitrate: u32) -> String {
    format!(
        "create it with:\n  sudo modprobe vcan\n  \
         sudo ip link add dev {interface} type vcan\n  \
         sudo ip link set {interface} up type can bitrate {bitrate}"
    )
}

#[cfg(test)]
mod tests {
    use std::os::fd::OwnedFd;
    use std::os::unix::net::UnixDatagram;
    use std::path::PathBuf;
    use std::time::{SystemTime, UNIX_EPOCH};

    use super::*;

    #[test]
    fn the_setup_script_names_the_interface_and_bitrate() {
        let script = setup_script("can2", 1_000_000);
        assert!(script.contains("modprobe vcan"));
        assert!(script.contains("ip link add dev can2 type vcan"));
        assert!(script.contains("bitrate 1000000"));
    }

    #[test]
    fn a_missing_interface_explains_how_to_create_it() {
        // Deliberately not `can0`: this must fail on every machine.
        let error = VcanBus::open("robospace-missing0", 1_000_000)
            .expect_err("no such interface")
            .to_string();
        assert!(error.contains("modprobe vcan"), "{error}");
    }

    #[test]
    fn frames_convert_both_ways() {
        let frame = CanFrame::from_payload(0x13, &[1, 2, 3, 4, 5, 6, 7, 8]);
        assert_eq!(frame.id, 0x13);
        assert!(frame.dlc == 8);
        assert_eq!(frame.payload(), &[1, 2, 3, 4, 5, 6, 7, 8]);
    }

    #[test]
    fn a_wire_frame_converts_to_the_bus_frame() {
        let standard = socketcan::CanFrame::new(
            Id::Standard(StandardId::new(0x13).unwrap()),
            &[1, 2, 3, 4, 5, 6, 7, 8],
        )
        .unwrap();
        let frame = convert(&standard);
        assert_eq!(frame.id, 0x13);
        assert_eq!(frame.dlc, 8);
        assert_eq!(frame.payload(), &[1, 2, 3, 4, 5, 6, 7, 8]);

        let extended = socketcan::CanFrame::new(
            Id::Extended(ExtendedId::new(0x1FFF_FFFF).unwrap()),
            &[9, 10],
        )
        .unwrap();
        let frame = convert(&extended);
        assert_eq!(frame.id, 0x1FFF_FFFF);
        assert_eq!(frame.dlc, 2);
        assert_eq!(frame.payload(), &[9, 10]);
    }

    fn fake_socket() -> CanSocket {
        // CanSocket::from only takes ownership of the descriptor; a regular
        // file is enough for the validation and error paths.
        let fd: OwnedFd = std::fs::File::open("/dev/null")
            .expect("an ordinary file")
            .into();
        CanSocket::from(fd)
    }

    fn socket_path(label: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .expect("a monotonic clock")
            .as_nanos();
        std::env::temp_dir().join(format!(
            "robospace-vcan-{label}-{}-{nanos}.sock",
            std::process::id()
        ))
    }

    fn datagram_socket() -> (CanSocket, UnixDatagram) {
        let local_path = socket_path("local");
        let peer_path = socket_path("peer");
        let local = UnixDatagram::bind(&local_path).expect("bind the CAN-side socket");
        let peer = UnixDatagram::bind(&peer_path).expect("bind the peer socket");
        local.connect(&peer_path).expect("connect the CAN side");
        peer.connect(&local_path).expect("connect the peer");
        std::fs::remove_file(&local_path).expect("remove the local socket path");
        std::fs::remove_file(&peer_path).expect("remove the peer socket path");

        local.set_nonblocking(true).expect("non-blocking reads");
        let fd: OwnedFd = local.into();
        (CanSocket::from(fd), peer)
    }

    fn can_frame_bytes(id: u32, payload: &[u8]) -> [u8; 16] {
        let mut bytes = [0u8; 16];
        let wire_id = if id > 0x7FF { id | 0x8000_0000 } else { id };
        bytes[..4].copy_from_slice(&wire_id.to_ne_bytes());
        bytes[4] = payload.len().min(8) as u8;
        for (slot, byte) in bytes[8..].iter_mut().zip(payload.iter().take(8)) {
            *slot = *byte;
        }
        bytes
    }

    #[test]
    fn a_directly_constructed_bus_remembers_its_interface_name() {
        let bus = VcanBus {
            name: "can-test".to_string(),
            socket: fake_socket(),
        };
        assert_eq!(bus.name(), "can-test");
    }

    #[test]
    fn an_unrepresentable_id_is_rejected_before_the_socket_is_used() {
        let bus = VcanBus {
            name: "can-test".to_string(),
            socket: fake_socket(),
        };
        let frame = CanFrame::new(0x2000_0000, [0; 8], 0);
        let error = bus.send(&frame).expect_err("a 32-bit id cannot fit CAN");
        let text = error.to_string();
        assert!(text.contains("does not fit the 29-bit format"), "{text}");
        assert!(text.contains("0x20000000"), "{text}");
    }

    #[test]
    fn representable_frames_are_written_to_the_socket() {
        let (socket, peer) = datagram_socket();
        let bus = VcanBus {
            name: "can-test".to_string(),
            socket,
        };

        assert!(bus.send(&CanFrame::from_payload(0x13, &[1, 2])).unwrap());
        assert!(
            bus.send(&CanFrame::from_payload(0x1FFF_FFFF, &[3]))
                .unwrap()
        );

        let mut bytes = [0u8; 16];
        peer.recv(&mut bytes).expect("standard frame");
        assert_eq!(u32::from_ne_bytes(bytes[..4].try_into().unwrap()), 0x13);
        assert_eq!(bytes[4], 2);
        assert_eq!(&bytes[8..10], &[1, 2]);

        peer.recv(&mut bytes).expect("extended frame");
        let wire_id = u32::from_ne_bytes(bytes[..4].try_into().unwrap());
        assert_eq!(wire_id & 0x1FFF_FFFF, 0x1FFF_FFFF);
        assert_ne!(wire_id & 0x8000_0000, 0, "the extended-id flag must be set");
        assert_eq!(bytes[4], 1);
        assert_eq!(bytes[8], 3);
    }

    #[test]
    fn receive_decodes_frames_and_stops_when_the_socket_is_empty() {
        let (socket, peer) = datagram_socket();
        let bus = VcanBus {
            name: "can-test".to_string(),
            socket,
        };
        peer.send(&can_frame_bytes(0x13, &[1, 2]))
            .expect("standard frame");
        peer.send(&can_frame_bytes(0x1FFF_FFFF, &[3, 4, 5]))
            .expect("extended frame");

        let frames = bus.receive().expect("drain the socket");
        assert_eq!(frames.len(), 2);
        assert_eq!(frames[0].id, 0x13);
        assert_eq!(frames[0].payload(), &[1, 2]);
        assert_eq!(frames[1].id, 0x1FFF_FFFF);
        assert_eq!(frames[1].payload(), &[3, 4, 5]);
        assert!(bus.receive().expect("an empty socket").is_empty());
    }

    #[test]
    fn socket_errors_name_the_interface() {
        let bus = VcanBus {
            name: "can-test".to_string(),
            socket: fake_socket(),
        };
        let frame = CanFrame::from_payload(0x13, &[1]);
        let send_error = bus
            .send(&frame)
            .expect_err("a regular file is not a socket");
        assert!(send_error.to_string().contains("can-test"), "{send_error}");
        let receive_error = bus.receive().expect_err("a regular file is not a socket");
        assert!(
            receive_error.to_string().contains("can-test"),
            "{receive_error}"
        );
    }
}
