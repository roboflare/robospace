//! Real hardware side of the relay: SocketCAN interfaces and the IMU serial
//! port. Linux only, because that is what the RDK X5 runs.

use std::fs::File;
use std::io::{self, Write};
use std::path::Path;

use nix::fcntl::OFlag;
use nix::sys::termios::{
    BaudRate, SetArg, cfmakeraw, cfsetispeed, cfsetospeed, tcgetattr, tcsetattr,
};
use robospace_core::bus::CanFrame;
use socketcan::{CanSocket, EmbeddedFrame, ExtendedId, Frame, Id, Socket, StandardId};

use crate::Transport;

/// SocketCAN plus the IMU serial port.
#[derive(Debug)]
pub struct HardwareTransport {
    /// Channel index and its socket, in `can0..3` order.
    cans: Vec<(u8, CanSocket)>,
    serial: Option<File>,
}

impl HardwareTransport {
    /// Open every named interface and, optionally, the IMU serial port.
    pub fn open(can: &[String], imu: Option<&Path>, baud: u32) -> Result<Self, String> {
        let mut cans = Vec::with_capacity(can.len());
        for (index, interface) in can.iter().enumerate() {
            let socket = CanSocket::open(interface).map_err(|error| {
                format!(
                    "opening {interface}: {error}\n{}",
                    robospace_core::bus::vcan::setup_script(interface, 1_000_000)
                )
            })?;
            socket
                .set_nonblocking(true)
                .map_err(|error| format!("{interface}: {error}"))?;
            cans.push((index as u8, socket));
        }
        let serial = match imu {
            Some(path) => Some(open_serial(path, baud)?),
            None => None,
        };
        Ok(Self { cans, serial })
    }
}

impl Transport for HardwareTransport {
    fn send_can(&mut self, channel: u8, frame: &CanFrame) -> io::Result<()> {
        let Some((_, socket)) = self.cans.iter().find(|(index, _)| *index == channel) else {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                format!("no CAN interface for channel {channel}"),
            ));
        };
        let id: Option<Id> = match frame.id {
            0..=0x7FF => StandardId::new(frame.id as u16).map(Id::Standard),
            other => ExtendedId::new(other).map(Id::Extended),
        };
        let Some(id) = id else {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("CAN id 0x{:X} is not representable", frame.id),
            ));
        };
        let wire = socketcan::CanFrame::new(id, frame.payload())
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "frame rejected"))?;
        match socket.write_frame(&wire) {
            Ok(()) => Ok(()),
            Err(error) if error.kind() == io::ErrorKind::WouldBlock => Ok(()),
            Err(error) => Err(error),
        }
    }

    fn recv_can(&mut self) -> io::Result<Vec<(u8, CanFrame)>> {
        let mut frames = Vec::new();
        for (index, socket) in &self.cans {
            loop {
                match socket.read_frame() {
                    Ok(wire) => {
                        let mut data = [0u8; 8];
                        let payload = wire.data();
                        let length = payload.len().min(8);
                        data[..length].copy_from_slice(&payload[..length]);
                        frames.push((*index, CanFrame::new(wire.raw_id(), data, length as u8)));
                    }
                    Err(error) if error.kind() == io::ErrorKind::WouldBlock => break,
                    Err(error) => return Err(error),
                }
            }
        }
        Ok(frames)
    }

    fn send_imu(&mut self, bytes: &[u8]) -> io::Result<()> {
        match &mut self.serial {
            Some(serial) => serial.write_all(bytes),
            None => Ok(()),
        }
    }
}

/// Open the IMU port in raw mode at `baud`.
fn open_serial(path: &Path, baud: u32) -> Result<File, String> {
    let fd = nix::fcntl::open(
        path,
        OFlag::O_RDWR | OFlag::O_NOCTTY | OFlag::O_NONBLOCK,
        nix::sys::stat::Mode::empty(),
    )
    .map_err(|error| format!("opening {}: {error}", path.display()))?;
    let file = File::from(fd);

    let mut termios = tcgetattr(&file).map_err(|error| format!("{}: {error}", path.display()))?;
    cfmakeraw(&mut termios);
    let speed = baud_rate(baud)?;
    cfsetispeed(&mut termios, speed).map_err(|error| format!("{}: {error}", path.display()))?;
    cfsetospeed(&mut termios, speed).map_err(|error| format!("{}: {error}", path.display()))?;
    tcsetattr(&file, SetArg::TCSANOW, &termios)
        .map_err(|error| format!("{}: {error}", path.display()))?;
    Ok(file)
}

fn baud_rate(baud: u32) -> Result<BaudRate, String> {
    match baud {
        115_200 => Ok(BaudRate::B115200),
        460_800 => Ok(BaudRate::B460800),
        921_600 => Ok(BaudRate::B921600),
        1_000_000 => Ok(BaudRate::B1000000),
        2_000_000 => Ok(BaudRate::B2000000),
        other => Err(format!(
            "unsupported baud rate {other}; the HIPNUC IMU runs at 921600"
        )),
    }
}
