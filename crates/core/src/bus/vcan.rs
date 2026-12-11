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
}
