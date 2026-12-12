//! Pseudo-terminal serial link carrying HIPNUC frames.
//!
//! The deploy stack opens `imu_interface: /dev/ttyUSB0` and configures it for
//! 921600 baud. A PTY gives it a real character device instead: the simulator
//! owns the master side and writes [`crate::devices::hipnuc_imu::Hi81`] frames,
//! the driver reads them from `/dev/pts/N`. Baud is irrelevant on a PTY, but
//! the driver's termios call succeeds, which is what matters.

use std::fs::File;
use std::io::{Read, Write};
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};

use nix::fcntl::{FcntlArg, OFlag, fcntl};
use nix::pty::openpty;
use nix::sys::termios::{SetArg, cfmakeraw, tcgetattr, tcsetattr};

use crate::{Error, Result};

/// One PTY pair: the master we write to and the slave path the driver opens.
#[derive(Debug)]
pub struct PtySerial {
    master: File,
    /// Kept open so the master does not see `EIO` while nobody has opened the
    /// slave yet; the path is only valid while this handle lives.
    _slave: File,
    slave_path: PathBuf,
    /// Tail of a frame the kernel only partly accepted. It is finished before
    /// another frame starts, so two frames never interleave in the stream.
    pending: Vec<u8>,
}

impl PtySerial {
    /// Allocate a new PTY pair.
    pub fn open() -> Result<Self> {
        let pair = openpty(None, None).map_err(|error| Error::Bus(format!("openpty: {error}")))?;
        let slave_path = link_target(&pair.slave)?;
        // The slave starts in canonical mode, which would hold a binary frame
        // until a newline that HIPNUC never sends. Raw mode makes the PTY a
        // byte pipe, which is what a serial driver expects anyway.
        let mut termios = tcgetattr(&pair.slave)
            .map_err(|error| Error::Bus(format!("reading the PTY termios: {error}")))?;
        cfmakeraw(&mut termios);
        tcsetattr(&pair.slave, SetArg::TCSANOW, &termios)
            .map_err(|error| Error::Bus(format!("configuring the PTY: {error}")))?;
        let master = File::from(pair.master);
        let slave = File::from(pair.slave);
        // A stalled reader must not block the simulation loop, so the master
        // is non-blocking and a full buffer simply drops the frame.
        set_nonblocking(&master)?;
        Ok(Self {
            master,
            _slave: slave,
            slave_path,
            pending: Vec::new(),
        })
    }

    /// `/dev/pts/N`, the value to put in `imu_interface`.
    pub fn slave_path(&self) -> &Path {
        &self.slave_path
    }

    /// Write one frame.
    ///
    /// Returns `false` when the reader is not draining fast enough. A frame the
    /// kernel only partly accepted is finished on a later call before another
    /// one starts, so the byte stream never carries two interleaved frames;
    /// only the very last frame can be seen half-written.
    pub fn write_frame(&mut self, bytes: &[u8]) -> Result<bool> {
        if !self.pending.is_empty() {
            self.drain_pending()?;
            if !self.pending.is_empty() {
                return Ok(false);
            }
        }
        match self.master.write(bytes) {
            Ok(written) if written == bytes.len() => Ok(true),
            Ok(written) => {
                self.pending.extend_from_slice(&bytes[written..]);
                Ok(false)
            }
            Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => Ok(false),
            // A PTY with no slave open reports EIO; that is not fatal for a
            // bring-up loop that may start before the deploy stack does.
            Err(error) if error.raw_os_error() == Some(libc_eio()) => Ok(false),
            Err(error) => Err(Error::Bus(format!("writing to the PTY: {error}"))),
        }
    }

    /// Push the tail of the frame that a full buffer cut short.
    fn drain_pending(&mut self) -> Result<()> {
        let mut written = 0;
        while written < self.pending.len() {
            match self.master.write(&self.pending[written..]) {
                Ok(0) => break,
                Ok(count) => written += count,
                Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(error) if error.raw_os_error() == Some(libc_eio()) => break,
                Err(error) => return Err(Error::Bus(format!("writing to the PTY: {error}"))),
            }
        }
        self.pending.drain(..written);
        Ok(())
    }

    /// Read whatever the driver wrote back, for the IMU ack path and tests.
    pub fn read(&mut self, buffer: &mut [u8]) -> Result<usize> {
        match self.master.read(buffer) {
            Ok(read) => Ok(read),
            Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => Ok(0),
            Err(error) if error.raw_os_error() == Some(libc_eio()) => Ok(0),
            Err(error) => Err(Error::Bus(format!("reading the PTY: {error}"))),
        }
    }
}

/// `EIO` without pulling `libc` in as a direct dependency.
const fn libc_eio() -> i32 {
    5
}

fn set_nonblocking(file: &File) -> Result<()> {
    let flags = fcntl(file, FcntlArg::F_GETFL)
        .map_err(|error| Error::Bus(format!("reading the PTY flags: {error}")))?;
    let flags = OFlag::from_bits_truncate(flags) | OFlag::O_NONBLOCK;
    fcntl(file, FcntlArg::F_SETFL(flags))
        .map_err(|error| Error::Bus(format!("setting O_NONBLOCK on the PTY: {error}")))?;
    Ok(())
}

fn link_target(fd: &impl AsRawFd) -> Result<PathBuf> {
    let link = format!("/proc/self/fd/{}", fd.as_raw_fd());
    std::fs::read_link(&link).map_err(|error| Error::io(&link, error))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::devices::hipnuc_imu::{Hi81, HipnucParser};
    use crate::protocol::ImuSample;

    fn sample() -> ImuSample {
        ImuSample {
            orientation: [0.0, 0.0, 0.0, 1.0],
            gyro: [0.01, -0.02, 0.03],
            accel: [0.0, 0.0, 9.81],
            temperature_c: 27.0,
        }
    }

    #[test]
    fn allocates_a_slave_path_the_driver_can_open() {
        let pty = PtySerial::open().expect("a PTY pair");
        let path = pty.slave_path().to_string_lossy().to_string();
        assert!(path.starts_with("/dev/pts/"), "unexpected path {path}");
        assert!(Path::new(&path).exists(), "{path} does not exist");
    }

    #[test]
    fn frames_written_to_the_master_arrive_on_the_slave() {
        let mut pty = PtySerial::open().expect("a PTY pair");
        let path = pty.slave_path().to_path_buf();
        let bytes = Hi81::from_sample(&sample()).encode();
        assert!(pty.write_frame(&bytes).expect("write"));

        let mut reader = File::open(&path).expect("opening the slave");
        let mut buffer = vec![0u8; bytes.len()];
        reader.read_exact(&mut buffer).expect("reading the frame");

        let mut parser = HipnucParser::new();
        let frames = parser.push(&buffer);
        assert_eq!(frames.len(), 1);
        assert_eq!(parser.crc_errors, 0);
        assert!((frames[0].sample().accel[2] - 9.81).abs() < 0.01);
    }

    #[test]
    fn a_write_with_no_reader_does_not_block_or_fail() {
        let mut pty = PtySerial::open().expect("a PTY pair");
        let bytes = Hi81::from_sample(&sample()).encode();
        // The slave is held open by the pair itself, so this succeeds; fill the
        // buffer to prove the non-blocking path returns instead of hanging.
        for _ in 0..2_000 {
            let _ = pty.write_frame(&bytes).expect("no hard error");
        }
    }

    #[test]
    fn a_full_buffer_never_splits_a_frame() {
        let mut pty = PtySerial::open().expect("a PTY pair");
        let path = pty.slave_path().to_path_buf();
        let bytes = Hi81::from_sample(&sample()).encode();
        // Overrun the kernel buffer, which makes one write come back short.
        for _ in 0..4_000 {
            let _ = pty.write_frame(&bytes).expect("no hard error");
        }

        let reader = File::open(&path).expect("opening the slave");
        set_nonblocking(&reader).expect("non-blocking slave");
        let mut stream = Vec::new();
        let mut buffer = [0u8; 4096];
        loop {
            match (&reader).read(&mut buffer) {
                Ok(0) => break,
                Ok(count) => stream.extend_from_slice(&buffer[..count]),
                Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(error) => panic!("reading the slave: {error}"),
            }
        }

        assert!(
            stream.len() > bytes.len() * 4,
            "only {} bytes",
            stream.len()
        );
        let mut offset = 0;
        while offset + bytes.len() <= stream.len() {
            assert_eq!(
                &stream[offset..offset + 2],
                &[0x5A, 0xA5],
                "a frame starts unaligned at byte {offset}"
            );
            offset += bytes.len();
        }
    }

    #[test]
    fn the_master_reads_what_the_driver_writes() {
        let mut pty = PtySerial::open().expect("a PTY pair");
        let mut buffer = [0u8; 16];
        // Nothing has been written yet, so the non-blocking read returns zero.
        assert_eq!(pty.read(&mut buffer).expect("read"), 0);

        let path = pty.slave_path().to_path_buf();
        let mut writer = File::options()
            .write(true)
            .open(&path)
            .expect("opening the slave for writing");
        writer.write_all(b"hello").expect("write");
        writer.flush().expect("flush");

        let count = pty.read(&mut buffer).expect("read");
        assert_eq!(&buffer[..count], b"hello");
    }

    struct BadFd;

    impl AsRawFd for BadFd {
        fn as_raw_fd(&self) -> std::os::fd::RawFd {
            -1
        }
    }

    fn pty_with_master(master: File) -> PtySerial {
        PtySerial {
            master,
            _slave: File::open("/dev/null").expect("a dummy slave"),
            slave_path: PathBuf::from("/dev/null"),
            pending: Vec::new(),
        }
    }

    #[test]
    fn eio_matches_the_linux_errno() {
        assert_eq!(libc_eio(), 5);
    }

    #[test]
    fn link_target_reports_a_bad_descriptor() {
        let error = link_target(&BadFd).expect_err("fd -1 has no symlink");
        assert!(error.to_string().contains("/proc/self/fd/-1"), "{error}");
    }

    #[test]
    fn closing_the_slave_keeps_the_master_non_fatal() {
        let mut pty = PtySerial::open().expect("a PTY pair");
        let slave = std::mem::replace(&mut pty._slave, File::open("/dev/null").expect("dummy"));
        drop(slave);

        // Linux may report EIO here, while other kernels accept the write into
        // the PTY buffer; neither outcome may become a hard bus error.
        let _ = pty
            .write_frame(&[1, 2, 3])
            .expect("a closed slave is not fatal");
        pty.pending = vec![4, 5];
        let _ = pty.write_frame(&[6]).expect("pending writes are not fatal");

        let mut buffer = [0u8; 4];
        let read = pty.read(&mut buffer).expect("a closed slave is not fatal");
        assert!(read <= buffer.len());
    }

    #[test]
    fn write_and_read_errors_are_reported() {
        let mut writer = pty_with_master(File::open("/dev/null").expect("a read-only master"));
        let error = writer
            .write_frame(&[1])
            .expect_err("write to a read-only fd");
        assert!(error.to_string().contains("writing to the PTY"), "{error}");
        writer.pending = vec![2];
        let error = writer
            .write_frame(&[3])
            .expect_err("drain to a read-only fd");
        assert!(error.to_string().contains("writing to the PTY"), "{error}");

        let mut reader = pty_with_master(File::create("/dev/null").expect("a write-only master"));
        let error = reader
            .read(&mut [0u8; 4])
            .expect_err("read from a write-only fd");
        assert!(error.to_string().contains("reading the PTY"), "{error}");
    }
}
