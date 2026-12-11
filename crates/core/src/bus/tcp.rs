//! TCP relay between the simulator and `robospace-agent`.
//!
//! On a workstation the deploy stack talks SocketCAN and a serial port; on the
//! RDK X5 it talks to the real hardware. `robospace-agent` sits on the robot
//! and this module sits on the workstation, so the same frames cross a network
//! instead of a cable.
//!
//! Framing is a four-byte big-endian length followed by a `postcard` body, so a
//! reader can skip a message it does not understand instead of desynchronising.

use std::io::{self, Read, Write};
use std::net::{TcpListener, TcpStream, ToSocketAddrs};

use serde::{Deserialize, Serialize};

use super::frame::CanFrame;
use crate::{Error, Result};

/// Wire version; bumped when [`RelayMessage`] changes shape.
pub const RELAY_VERSION: u16 = 1;

/// Largest message accepted, to bound a malicious or corrupt length prefix.
pub const MAX_MESSAGE: usize = 64 * 1024;

/// One message on the relay link.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum RelayMessage {
    /// First message from the agent: what it carries.
    Hello {
        version: u16,
        can: Vec<String>,
        imu: Option<String>,
    },
    /// One CAN frame on a channel index (0..4, matching `can0..3`).
    Can {
        channel: u8,
        frame: CanFrame,
    },
    /// Raw HIPNUC bytes for the IMU serial port.
    Imu {
        bytes: Vec<u8>,
    },
    /// Keepalive and the loopback check.
    Ping {
        seq: u64,
    },
    Pong {
        seq: u64,
    },
}

impl RelayMessage {
    /// Length-prefixed postcard body.
    pub fn encode(&self) -> Result<Vec<u8>> {
        let body = postcard::to_allocvec(self)
            .map_err(|error| Error::Bus(format!("encoding a relay message: {error}")))?;
        let mut out = Vec::with_capacity(body.len() + 4);
        out.extend_from_slice(&(body.len() as u32).to_be_bytes());
        out.extend_from_slice(&body);
        Ok(out)
    }

    /// Decode a body previously read with its length prefix.
    pub fn decode(body: &[u8]) -> Result<Self> {
        postcard::from_bytes(body)
            .map_err(|error| Error::Bus(format!("decoding a relay message: {error}")))
    }
}

/// Write one message, flushing the stream.
pub fn write_message(stream: &mut TcpStream, message: &RelayMessage) -> io::Result<()> {
    let bytes = message
        .encode()
        .map_err(|error| io::Error::new(io::ErrorKind::InvalidData, error.to_string()))?;
    stream.write_all(&bytes)?;
    stream.flush()
}

/// Read one message; `None` on a clean end of stream.
pub fn read_message(stream: &mut TcpStream) -> io::Result<Option<RelayMessage>> {
    let mut length = [0u8; 4];
    match stream.read_exact(&mut length) {
        Ok(()) => {}
        Err(error) if error.kind() == io::ErrorKind::UnexpectedEof => return Ok(None),
        Err(error) => return Err(error),
    }
    let length = u32::from_be_bytes(length) as usize;
    if length > MAX_MESSAGE {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("relay message of {length} bytes exceeds the {MAX_MESSAGE} byte limit"),
        ));
    }
    let mut body = vec![0u8; length];
    stream.read_exact(&mut body)?;
    RelayMessage::decode(&body)
        .map(Some)
        .map_err(|error| io::Error::new(io::ErrorKind::InvalidData, error.to_string()))
}

/// Listener side of the relay, used by `sim up --mode tcp`.
#[derive(Debug)]
pub struct RelayServer {
    listener: TcpListener,
}

impl RelayServer {
    /// Bind a relay listener.
    pub fn bind(address: impl ToSocketAddrs) -> Result<Self> {
        let listener = TcpListener::bind(address)
            .map_err(|error| Error::Bus(format!("binding the relay listener: {error}")))?;
        Ok(Self { listener })
    }

    /// The address actually bound, with the port resolved.
    pub fn local_addr(&self) -> Result<std::net::SocketAddr> {
        self.listener
            .local_addr()
            .map_err(|error| Error::Bus(format!("reading the relay address: {error}")))
    }

    /// Wait for the agent, with no timeout: `sim up` is a bring-up tool.
    pub fn accept(&self) -> Result<RelayConnection> {
        let (stream, peer) = self
            .listener
            .accept()
            .map_err(|error| Error::Bus(format!("accepting the agent: {error}")))?;
        stream
            .set_nodelay(true)
            .map_err(|error| Error::Bus(format!("{peer}: {error}")))?;
        Ok(RelayConnection { stream, peer })
    }
}

/// One accepted agent connection.
#[derive(Debug)]
pub struct RelayConnection {
    stream: TcpStream,
    peer: std::net::SocketAddr,
}

impl RelayConnection {
    pub fn peer(&self) -> std::net::SocketAddr {
        self.peer
    }

    /// A second handle on the same socket.
    ///
    /// `sim up` keeps the writer on the simulation thread and hands the reader
    /// to a thread that blocks on [`RelayConnection::recv`], so neither side
    /// stalls the 1 kHz physics loop.
    pub fn try_clone(&self) -> Result<Self> {
        let stream = self
            .stream
            .try_clone()
            .map_err(|error| Error::Bus(format!("cloning the relay socket: {error}")))?;
        Ok(Self {
            stream,
            peer: self.peer,
        })
    }

    pub fn send(&mut self, message: &RelayMessage) -> Result<()> {
        write_message(&mut self.stream, message)
            .map_err(|error| Error::Bus(format!("relay send: {error}")))
    }

    /// Read one message; `Ok(None)` means the agent went away.
    pub fn recv(&mut self) -> Result<Option<RelayMessage>> {
        read_message(&mut self.stream)
            .map_err(|error| Error::Bus(format!("relay receive: {error}")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener as StdListener;
    use std::thread;

    #[test]
    fn messages_round_trip_through_postcard() {
        let message = RelayMessage::Can {
            channel: 2,
            frame: CanFrame::from_payload(0x13, &[1, 2, 3, 4]),
        };
        let bytes = message.encode().expect("encode");
        assert_eq!(&bytes[..4], &(bytes.len() as u32 - 4).to_be_bytes());
        assert_eq!(RelayMessage::decode(&bytes[4..]).expect("decode"), message);
    }

    #[test]
    fn a_corrupt_body_is_rejected() {
        assert!(RelayMessage::decode(&[0xFF, 0xFF, 0xFF]).is_err());
    }

    #[test]
    fn a_message_crosses_a_real_socket() {
        let listener = StdListener::bind("127.0.0.1:0").expect("bind");
        let address = listener.local_addr().expect("addr");
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().expect("accept");
            let message = read_message(&mut stream).expect("read").expect("message");
            write_message(&mut stream, &message).expect("echo");
        });

        let mut stream = TcpStream::connect(address).expect("connect");
        let message = RelayMessage::Imu {
            bytes: vec![0x5A, 0xA5, 0x68],
        };
        write_message(&mut stream, &message).expect("write");
        let echoed = read_message(&mut stream).expect("read").expect("message");
        assert_eq!(echoed, message);
        server.join().expect("server thread");
    }

    #[test]
    fn a_cloned_connection_reads_while_the_original_writes() {
        let listener = StdListener::bind("127.0.0.1:0").expect("bind");
        let address = listener.local_addr().expect("addr");
        let server = thread::spawn(move || {
            let (stream, peer) = listener.accept().expect("accept");
            let mut writer = RelayConnection { stream, peer };
            let mut reader = writer.try_clone().expect("clone");
            let reading = thread::spawn(move || reader.recv());
            let received = reading.join().expect("reader thread").expect("read");
            writer
                .send(&RelayMessage::Pong { seq: 7 })
                .expect("reply on the original handle");
            received
        });

        let mut client = TcpStream::connect(address).expect("connect");
        write_message(&mut client, &RelayMessage::Ping { seq: 7 }).expect("write");
        let received = server.join().expect("server thread");
        assert_eq!(received, Some(RelayMessage::Ping { seq: 7 }));
        assert_eq!(
            read_message(&mut client).expect("read"),
            Some(RelayMessage::Pong { seq: 7 })
        );
    }

    #[test]
    fn a_clean_close_reads_as_none() {
        let listener = StdListener::bind("127.0.0.1:0").expect("bind");
        let address = listener.local_addr().expect("addr");
        let server = thread::spawn(move || {
            let (stream, _) = listener.accept().expect("accept");
            drop(stream);
        });
        let mut stream = TcpStream::connect(address).expect("connect");
        assert_eq!(read_message(&mut stream).expect("read"), None);
        server.join().expect("server thread");
    }

    #[test]
    fn the_server_accepts_an_agent_and_relays_a_message() {
        let server = RelayServer::bind("127.0.0.1:0").expect("bind");
        let address = server.local_addr().expect("addr");
        assert_eq!(address.ip().to_string(), "127.0.0.1");

        let handle = thread::spawn(move || {
            let mut connection = server.accept().expect("accept");
            assert!(connection.peer().ip().is_loopback());
            let message = connection.recv().expect("recv").expect("message");
            connection.send(&message).expect("echo");
            message
        });

        let mut client = TcpStream::connect(address).expect("connect");
        let message = RelayMessage::Ping { seq: 11 };
        write_message(&mut client, &message).expect("write");
        let echoed = read_message(&mut client).expect("read").expect("echo");
        assert_eq!(echoed, message);
        assert_eq!(handle.join().expect("thread"), message);
    }

    #[test]
    fn an_oversized_length_prefix_is_rejected() {
        let listener = StdListener::bind("127.0.0.1:0").expect("bind");
        let address = listener.local_addr().expect("addr");
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().expect("accept");
            stream
                .write_all(&(MAX_MESSAGE as u32 + 1).to_be_bytes())
                .expect("length");
        });

        let mut stream = TcpStream::connect(address).expect("connect");
        let error = read_message(&mut stream).expect_err("oversized");
        assert_eq!(error.kind(), io::ErrorKind::InvalidData);
        assert!(error.to_string().contains("exceeds"), "{error}");
        server.join().expect("thread");
    }

    #[test]
    fn a_corrupt_body_is_rejected_by_the_reader() {
        let listener = StdListener::bind("127.0.0.1:0").expect("bind");
        let address = listener.local_addr().expect("addr");
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().expect("accept");
            stream.write_all(&3u32.to_be_bytes()).expect("length");
            stream.write_all(&[0xFF, 0xFF, 0xFF]).expect("body");
        });

        let mut stream = TcpStream::connect(address).expect("connect");
        let error = read_message(&mut stream).expect_err("corrupt");
        assert_eq!(error.kind(), io::ErrorKind::InvalidData);
        server.join().expect("thread");
    }

    #[test]
    fn binding_an_unusable_address_is_reported() {
        let error = RelayServer::bind("256.256.256.256:0")
            .unwrap_err()
            .to_string();
        assert!(error.contains("binding the relay listener"), "{error}");
    }
}
