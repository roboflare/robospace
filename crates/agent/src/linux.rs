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

#[cfg(test)]
mod tests {
    use std::fs::{self, File};
    use std::io::Read;
    use std::os::fd::{AsRawFd, OwnedFd};
    use std::os::unix::net::UnixDatagram;
    use std::path::PathBuf;
    use std::time::{SystemTime, UNIX_EPOCH};

    use nix::pty::openpty;
    use nix::sys::termios::{cfgetispeed, cfgetospeed};
    use socketcan::CanSocket;

    use super::*;

    fn pty_slave_path(slave: &OwnedFd) -> PathBuf {
        let link = format!("/proc/self/fd/{}", slave.as_raw_fd());
        fs::read_link(&link).expect("the PTY slave must have a path")
    }

    fn pty_pair() -> (File, File, PathBuf) {
        let pair = openpty(None, None).expect("a PTY pair");
        let path = pty_slave_path(&pair.slave);
        let master = File::from(pair.master);
        let slave = File::from(pair.slave);
        (master, slave, path)
    }

    fn socket_path(label: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .expect("a monotonic clock")
            .as_nanos();
        std::env::temp_dir().join(format!(
            "robospace-agent-{label}-{}-{nanos}.sock",
            std::process::id()
        ))
    }

    fn datagram_socket() -> (CanSocket, UnixDatagram) {
        let local_path = socket_path("can-local");
        let peer_path = socket_path("can-peer");
        let local = UnixDatagram::bind(&local_path).expect("bind the CAN-side socket");
        let peer = UnixDatagram::bind(&peer_path).expect("bind the peer socket");
        local.connect(&peer_path).expect("connect the CAN side");
        peer.connect(&local_path).expect("connect the peer");
        fs::remove_file(&local_path).expect("remove the local socket path");
        fs::remove_file(&peer_path).expect("remove the peer socket path");

        local.set_nonblocking(true).expect("non-blocking CAN reads");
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
    fn baud_rates_cover_every_supported_speed() {
        let supported = [
            (115_200, BaudRate::B115200),
            (460_800, BaudRate::B460800),
            (921_600, BaudRate::B921600),
            (1_000_000, BaudRate::B1000000),
            (2_000_000, BaudRate::B2000000),
        ];
        for (baud, expected) in supported {
            assert_eq!(baud_rate(baud).expect("a supported baud rate"), expected);
        }
    }

    #[test]
    fn an_unsupported_baud_rate_names_the_imu_speed() {
        let error = baud_rate(9_600).expect_err("9600 is not supported");
        assert!(error.contains("unsupported baud rate 9600"), "{error}");
        assert!(error.contains("921600"), "{error}");
    }

    #[test]
    fn open_serial_rejects_an_unsupported_baud_rate() {
        let (_master, _slave, path) = pty_pair();
        let error = open_serial(&path, 9_600).expect_err("the baud rate must be validated");
        assert!(error.contains("unsupported baud rate 9600"), "{error}");
    }

    #[test]
    fn open_serial_configures_a_pty_at_a_supported_baud_rate() {
        let (_master, _slave, path) = pty_pair();
        let file = open_serial(&path, 921_600).expect("configure the PTY");
        let termios = tcgetattr(&file).expect("read back the termios");
        assert_eq!(cfgetispeed(&termios), BaudRate::B921600);
        assert_eq!(cfgetospeed(&termios), BaudRate::B921600);
    }

    #[test]
    fn a_transport_without_channels_or_serial_has_nothing_to_do() {
        let mut transport = HardwareTransport {
            cans: Vec::new(),
            serial: None,
        };
        assert!(transport.recv_can().expect("no CAN sockets").is_empty());
        transport.send_imu(&[1, 2, 3]).expect("no serial port");

        let frame = CanFrame::from_payload(0x13, &[1]);
        let error = transport
            .send_can(2, &frame)
            .expect_err("there is no interface for channel 2");
        assert_eq!(error.kind(), io::ErrorKind::NotFound);
        assert!(error.to_string().contains("channel 2"), "{error}");
    }

    #[test]
    fn send_can_rejects_an_unrepresentable_identifier() {
        // A regular file can stand in for the socket: id validation happens
        // before the first write, so no CAN device or CAP_NET_ADMIN is needed.
        let fd: OwnedFd = File::open("/dev/null").expect("an ordinary file").into();
        let mut transport = HardwareTransport {
            cans: vec![(0, CanSocket::from(fd))],
            serial: None,
        };
        let frame = CanFrame::new(0x2000_0000, [0; 8], 0);
        let error = transport
            .send_can(0, &frame)
            .expect_err("a 32-bit id cannot fit the extended format");
        assert_eq!(error.kind(), io::ErrorKind::InvalidInput);
        assert!(error.to_string().contains("0x20000000"), "{error}");
    }

    #[test]
    fn send_can_writes_representable_ids_to_the_socket() {
        let (socket, peer) = datagram_socket();
        let mut transport = HardwareTransport {
            cans: vec![(0, socket)],
            serial: None,
        };
        let standard = CanFrame::from_payload(0x13, &[1, 2]);
        let extended = CanFrame::from_payload(0x1FFF_FFFF, &[3]);

        transport.send_can(0, &standard).expect("standard id");
        transport.send_can(0, &extended).expect("extended id");

        let mut bytes = [0u8; 16];
        peer.recv(&mut bytes).expect("standard frame on the peer");
        assert_eq!(u32::from_ne_bytes(bytes[..4].try_into().unwrap()), 0x13);
        assert_eq!(bytes[4], 2);
        assert_eq!(&bytes[8..10], &[1, 2]);

        peer.recv(&mut bytes).expect("extended frame on the peer");
        let wire_id = u32::from_ne_bytes(bytes[..4].try_into().unwrap());
        assert_eq!(wire_id & 0x1FFF_FFFF, 0x1FFF_FFFF);
        assert_ne!(wire_id & 0x8000_0000, 0, "the extended-id flag must be set");
        assert_eq!(bytes[4], 1);
        assert_eq!(bytes[8], 3);
    }

    #[test]
    fn recv_can_decodes_frames_and_stops_when_the_socket_is_empty() {
        let (socket, peer) = datagram_socket();
        let mut transport = HardwareTransport {
            cans: vec![(3, socket)],
            serial: None,
        };
        peer.send(&can_frame_bytes(0x13, &[1, 2]))
            .expect("standard frame");
        peer.send(&can_frame_bytes(0x1FFF_FFFF, &[3, 4, 5]))
            .expect("extended frame");

        let frames = transport.recv_can().expect("drain both frames");
        assert_eq!(frames.len(), 2);
        assert_eq!(frames[0].0, 3);
        assert_eq!(frames[0].1, CanFrame::from_payload(0x13, &[1, 2]));
        assert_eq!(frames[1].0, 3);
        assert_eq!(frames[1].1, CanFrame::from_payload(0x1FFF_FFFF, &[3, 4, 5]));
        assert!(transport.recv_can().expect("socket is empty").is_empty());
    }

    #[test]
    fn send_can_reports_socket_write_errors() {
        let fd: OwnedFd = File::open("/dev/null").expect("an ordinary file").into();
        let mut transport = HardwareTransport {
            cans: vec![(0, CanSocket::from(fd))],
            serial: None,
        };
        let frame = CanFrame::from_payload(0x13, &[1]);
        let error = transport
            .send_can(0, &frame)
            .expect_err("a read-only file cannot accept a frame");
        assert!(error.raw_os_error().is_some());
    }

    #[test]
    fn recv_can_reports_socket_read_errors() {
        let fd: OwnedFd = File::open("/dev/null").expect("an ordinary file").into();
        let mut transport = HardwareTransport {
            cans: vec![(0, CanSocket::from(fd))],
            serial: None,
        };
        let error = transport
            .recv_can()
            .expect_err("a regular file is not a CAN socket");
        assert!(error.raw_os_error().is_some());
    }

    #[test]
    fn open_serial_reports_a_non_tty_path() {
        let error = open_serial(Path::new("/dev/null"), 921_600)
            .expect_err("termios is unavailable on a regular file");
        assert!(error.contains("/dev/null"), "{error}");
        assert!(!error.contains("unsupported baud rate"), "{error}");
    }

    #[test]
    fn open_accepts_no_channels_and_writes_to_the_pty_serial() {
        let (mut master, _slave, path) = pty_pair();
        let mut transport =
            HardwareTransport::open(&[], Some(&path), 921_600).expect("open without CAN");
        transport
            .send_imu(b"ping")
            .expect("write to the serial port");

        let mut buffer = [0u8; 4];
        master
            .read_exact(&mut buffer)
            .expect("read from the PTY master");
        assert_eq!(&buffer, b"ping");
    }

    #[test]
    fn open_without_a_serial_leaves_the_transport_serial_free() {
        let mut transport = HardwareTransport::open(&[], None, 921_600).expect("open");
        assert!(transport.serial.is_none());
        assert!(transport.recv_can().expect("no CAN sockets").is_empty());
        transport.send_imu(b"ignored").expect("no serial port");
    }
}
