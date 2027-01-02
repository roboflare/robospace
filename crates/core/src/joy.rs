//! Xbox pad bridge between the operator and the simulated RDK X5.
//!
//! A frame is 14 bytes: 11 button bits in a little-endian `u16`, then six
//! little-endian `i16` axes in Linux xpad order. Tests call [`JoyBridge::inject`].

use std::fs::{self, File, OpenOptions};
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

pub const BUTTON_COUNT: usize = 11;
pub const AXIS_COUNT: usize = 6;
pub const FRAME_LEN: usize = 14;
pub const IDLE_TIMEOUT: Duration = Duration::from_secs(2);
const JS_EVENT_LEN: usize = 8;
const JS_EVENT_BUTTON: u8 = 0x01;
const JS_EVENT_AXIS: u8 = 0x02;
const JS_EVENT_INIT: u8 = 0x80;
#[cfg(target_os = "linux")]
const O_NONBLOCK: i32 = 0x800;

/// Linux xpad / SDL Xbox layout used by Humble `joy_node`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct JoyFrame {
    pub buttons: [u8; BUTTON_COUNT],
    pub axes: [i16; AXIS_COUNT],
}

impl JoyFrame {
    pub fn idle() -> Self {
        Self {
            buttons: [0; BUTTON_COUNT],
            axes: [0, 0, -32767, 0, 0, -32767],
        }
    }

    pub fn encode(self) -> [u8; FRAME_LEN] {
        let mut bytes = [0u8; FRAME_LEN];
        let mut bits = 0u16;
        for (index, button) in self.buttons.iter().enumerate() {
            if *button != 0 {
                bits |= 1 << index;
            }
        }
        bytes[0..2].copy_from_slice(&bits.to_le_bytes());
        for (index, axis) in self.axes.iter().enumerate() {
            let start = 2 + index * 2;
            bytes[start..start + 2].copy_from_slice(&axis.to_le_bytes());
        }
        bytes
    }

    pub fn decode(bytes: &[u8; FRAME_LEN]) -> Self {
        let bits = u16::from_le_bytes([bytes[0], bytes[1]]);
        let mut buttons = [0u8; BUTTON_COUNT];
        for (index, button) in buttons.iter_mut().enumerate() {
            *button = u8::from(bits & (1 << index) != 0);
        }
        let mut axes = [0i16; AXIS_COUNT];
        for (index, axis) in axes.iter_mut().enumerate() {
            let start = 2 + index * 2;
            *axis = i16::from_le_bytes([bytes[start], bytes[start + 1]]);
        }
        Self { buttons, axes }
    }

    pub fn from_lists(buttons: &[u8], axes: &[i16]) -> Option<Self> {
        if buttons.len() != BUTTON_COUNT || axes.len() != AXIS_COUNT {
            return None;
        }
        let mut frame = Self::idle();
        for (index, button) in buttons.iter().enumerate() {
            frame.buttons[index] = u8::from(*button != 0);
        }
        frame.axes.copy_from_slice(axes);
        Some(frame)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct JoyState {
    pub connected: bool,
    pub source: String,
    pub buttons: Vec<u8>,
    pub axes: Vec<i16>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Source {
    None,
    Page,
    Host,
}

impl Source {
    fn as_str(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Page => "page",
            Self::Host => "host",
        }
    }
}

struct Inner {
    frame: JoyFrame,
    source: Source,
    updated: Option<Instant>,
    host: JoyFrame,
}

pub struct JoyBridge {
    inner: Mutex<Inner>,
    stop: AtomicBool,
    js_dir: Mutex<PathBuf>,
    #[cfg(test)]
    fail_writes: AtomicBool,
}

impl JoyBridge {
    pub fn new() -> Arc<Self> {
        Arc::new(Self {
            inner: Mutex::new(Inner {
                frame: JoyFrame::idle(),
                source: Source::None,
                updated: None,
                host: JoyFrame::idle(),
            }),
            stop: AtomicBool::new(false),
            js_dir: Mutex::new(default_js_dir()),
            #[cfg(test)]
            fail_writes: AtomicBool::new(false),
        })
    }

    pub fn inject(&self, frame: JoyFrame) {
        self.store(frame, Source::Page);
    }

    pub fn inject_host(&self, frame: JoyFrame) {
        let mut inner = self.inner.lock().expect("joy");
        inner.host = frame;
        if page_fresh(&inner) {
            return;
        }
        inner.frame = frame;
        inner.source = Source::Host;
        inner.updated = Some(Instant::now());
    }

    pub fn current(&self) -> JoyFrame {
        let inner = self.inner.lock().expect("joy");
        if live(&inner) {
            inner.frame
        } else {
            JoyFrame::idle()
        }
    }

    pub fn state(&self) -> JoyState {
        let inner = self.inner.lock().expect("joy");
        let connected = live(&inner);
        let frame = if connected {
            inner.frame
        } else {
            JoyFrame::idle()
        };
        JoyState {
            connected,
            source: if connected {
                inner.source.as_str().into()
            } else {
                Source::None.as_str().into()
            },
            buttons: frame.buttons.to_vec(),
            axes: frame.axes.to_vec(),
        }
    }

    pub fn listen(self: &Arc<Self>, host: &str, port: u16) -> Option<JoinHandle<()>> {
        let listener = TcpListener::bind((host, port)).ok()?;
        let bridge = Arc::clone(self);
        Some(thread::spawn(move || {
            let poller = {
                let bridge = Arc::clone(&bridge);
                thread::spawn(move || poll_host_loop(bridge))
            };
            while !bridge.stop.load(Ordering::Relaxed) {
                let _ = listener.set_nonblocking(true);
                match listener.accept() {
                    Ok((stream, _)) => {
                        let _ = stream.set_nodelay(true);
                        let _ = stream.set_nonblocking(false);
                        let _ = stream.set_write_timeout(Some(Duration::from_millis(50)));
                        let bridge = Arc::clone(&bridge);
                        thread::spawn(move || client(stream, bridge));
                    }
                    Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(20));
                    }
                    Err(_) => break,
                }
            }
            let _ = poller.join();
        }))
    }

    pub fn shutdown(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }

    pub fn host_device(&self) -> Option<PathBuf> {
        first_js_device(&self.js_dir.lock().expect("joy dir"))
    }

    #[cfg(test)]
    pub fn set_js_dir_for_test(&self, path: PathBuf) {
        *self.js_dir.lock().expect("joy dir") = path;
    }

    #[cfg(test)]
    pub fn poll_host_for_test(&self) {
        poll_host(self);
    }

    fn store(&self, frame: JoyFrame, source: Source) {
        let mut inner = self.inner.lock().expect("joy");
        inner.frame = frame;
        inner.source = source;
        inner.updated = Some(Instant::now());
    }
}

fn live(inner: &Inner) -> bool {
    inner
        .updated
        .is_some_and(|stamp| stamp.elapsed() < IDLE_TIMEOUT)
}

fn page_fresh(inner: &Inner) -> bool {
    inner.source == Source::Page && live(inner)
}

fn default_js_dir() -> PathBuf {
    PathBuf::from("/dev/input")
}

fn first_js_device(dir: &Path) -> Option<PathBuf> {
    let mut names: Vec<_> = fs::read_dir(dir)
        .ok()?
        .filter_map(|entry| entry.ok())
        .map(|entry| entry.path())
        .filter(|path| {
            path.file_name()
                .and_then(|name| name.to_str())
                .is_some_and(|name| name.starts_with("js"))
        })
        .collect();
    names.sort();
    names.into_iter().next()
}

fn open_js(path: &Path) -> Option<File> {
    let mut options = OpenOptions::new();
    options.read(true);
    #[cfg(target_os = "linux")]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.custom_flags(O_NONBLOCK);
    }
    options.open(path).ok()
}

fn poll_host_loop(bridge: Arc<JoyBridge>) {
    while !bridge.stop.load(Ordering::Relaxed) {
        poll_host(&bridge);
        thread::sleep(Duration::from_millis(20));
    }
}

fn poll_host(bridge: &JoyBridge) {
    {
        let inner = bridge.inner.lock().expect("joy");
        if page_fresh(&inner) {
            return;
        }
    }
    let dir = bridge.js_dir.lock().expect("joy dir").clone();
    let Some(path) = first_js_device(&dir) else {
        return;
    };
    let Some(mut file) = open_js(&path) else {
        return;
    };
    let mut host = bridge.inner.lock().expect("joy").host;
    let mut buf = [0u8; JS_EVENT_LEN];
    loop {
        match file.read(&mut buf) {
            Ok(JS_EVENT_LEN) => apply_js_event(&mut host, &buf),
            Ok(0) => break,
            Ok(_) => break,
            Err(error)
                if error.kind() == std::io::ErrorKind::WouldBlock
                    || error.kind() == std::io::ErrorKind::TimedOut =>
            {
                break;
            }
            Err(_) => return,
        }
    }
    bridge.inject_host(host);
}

fn apply_js_event(frame: &mut JoyFrame, buf: &[u8; JS_EVENT_LEN]) {
    let value = i16::from_le_bytes([buf[4], buf[5]]);
    let kind = buf[6] & !JS_EVENT_INIT;
    let number = buf[7] as usize;
    if kind == JS_EVENT_BUTTON && number < BUTTON_COUNT {
        frame.buttons[number] = u8::from(value != 0);
    } else if kind == JS_EVENT_AXIS && number < AXIS_COUNT {
        frame.axes[number] = value;
    }
}

fn client(mut stream: TcpStream, bridge: Arc<JoyBridge>) {
    while !bridge.stop.load(Ordering::Relaxed) {
        let bytes = bridge.current().encode();
        let failed = stream.write_all(&bytes).is_err();
        #[cfg(test)]
        let failed = failed || bridge.fail_writes.load(Ordering::Relaxed);
        if failed {
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;
    use std::net::TcpListener;
    use std::thread;
    use std::time::Duration;

    fn temp(name: &str) -> PathBuf {
        let path = std::env::temp_dir().join(format!(
            "robospace-joy-{name}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir_all(&path).unwrap();
        path
    }

    fn js_event(kind: u8, number: u8, value: i16) -> [u8; 8] {
        let mut buf = [0u8; 8];
        buf[4..6].copy_from_slice(&value.to_le_bytes());
        buf[6] = kind;
        buf[7] = number;
        buf
    }

    #[test]
    fn frames_round_trip_and_idle_after_the_timeout() {
        let idle = JoyFrame::idle();
        assert_eq!(JoyFrame::decode(&idle.encode()), idle);
        assert!(JoyFrame::from_lists(&[0; 10], &[0; 6]).is_none());
        assert!(JoyFrame::from_lists(&[0; 11], &[0; 5]).is_none());
        let mut buttons = [0u8; 11];
        buttons[2] = 1;
        let frame = JoyFrame::from_lists(&buttons, &[1, 2, 3, 4, 5, 6]).unwrap();
        assert_eq!(frame.buttons[2], 1);
        assert_eq!(JoyFrame::decode(&frame.encode()), frame);

        let bridge = JoyBridge::new();
        assert!(!bridge.state().connected);
        assert_eq!(bridge.state().source, "none");
        bridge.inject(frame);
        assert!(bridge.state().connected);
        assert_eq!(bridge.state().source, "page");
        assert_eq!(bridge.current().buttons[2], 1);
        thread::sleep(Duration::from_millis(250));
        assert!(bridge.state().connected);
        assert_eq!(bridge.state().source, "page");
        thread::sleep(Duration::from_millis(1900));
        assert!(!bridge.state().connected);
        assert_eq!(bridge.current(), JoyFrame::idle());

        let mut host = JoyFrame::idle();
        host.buttons[0] = 1;
        bridge.inject(frame);
        bridge.inject_host(host);
        assert_eq!(bridge.state().source, "page");
        thread::sleep(Duration::from_millis(2100));
        bridge.inject_host(host);
        assert_eq!(bridge.state().source, "host");
        assert_eq!(bridge.current().buttons[0], 1);
    }

    #[test]
    fn host_js_reader_covers_missing_short_and_live_devices() {
        let bridge = JoyBridge::new();
        let missing = temp("missing-dir").join("nope");
        bridge.set_js_dir_for_test(missing);
        assert!(bridge.host_device().is_none());
        bridge.poll_host_for_test();
        assert!(!bridge.state().connected);

        let empty = temp("empty");
        fs::write(empty.join("event0"), b"x").unwrap();
        bridge.set_js_dir_for_test(empty);
        assert!(bridge.host_device().is_none());
        bridge.poll_host_for_test();

        let blocked = temp("blocked");
        fs::create_dir(blocked.join("js0")).unwrap();
        bridge.set_js_dir_for_test(blocked);
        assert!(bridge.host_device().is_some());
        bridge.poll_host_for_test();

        let dangling = temp("dangling");
        std::os::unix::fs::symlink("/no/such/robospace-js", dangling.join("js0")).unwrap();
        bridge.set_js_dir_for_test(dangling);
        assert!(bridge.host_device().is_some());
        bridge.poll_host_for_test();

        let fifo_dir = temp("fifo");
        let fifo = fifo_dir.join("js0");
        let status = std::process::Command::new("mkfifo")
            .arg(&fifo)
            .status()
            .unwrap();
        assert!(status.success());
        #[cfg(target_os = "linux")]
        let writer = {
            use std::os::unix::fs::OpenOptionsExt;
            let reader = OpenOptions::new()
                .read(true)
                .custom_flags(O_NONBLOCK)
                .open(&fifo)
                .unwrap();
            let writer = OpenOptions::new()
                .write(true)
                .custom_flags(O_NONBLOCK)
                .open(&fifo)
                .unwrap();
            drop(reader);
            writer
        };
        bridge.set_js_dir_for_test(fifo_dir);
        bridge.poll_host_for_test();
        #[cfg(target_os = "linux")]
        drop(writer);

        let live = temp("live");
        let mut bytes = Vec::new();
        bytes.extend_from_slice(&js_event(JS_EVENT_BUTTON | JS_EVENT_INIT, 2, 1));
        bytes.extend_from_slice(&js_event(JS_EVENT_AXIS, 0, 1234));
        bytes.extend_from_slice(&js_event(JS_EVENT_BUTTON, 99, 1));
        bytes.extend_from_slice(&js_event(JS_EVENT_AXIS, 99, 7));
        bytes.extend_from_slice(&js_event(0x03, 0, 1));
        fs::write(live.join("js0"), &bytes).unwrap();
        fs::write(live.join("js1"), js_event(JS_EVENT_BUTTON, 0, 1)).unwrap();
        let short = temp("short-read");
        let mut partial = bytes.clone();
        partial.extend_from_slice(&[1, 2, 3]);
        fs::write(short.join("js0"), partial).unwrap();
        let short_bridge = JoyBridge::new();
        short_bridge.set_js_dir_for_test(short);
        short_bridge.poll_host_for_test();
        assert_eq!(short_bridge.current().buttons[2], 1);
        bridge.set_js_dir_for_test(live);
        assert!(bridge
            .host_device()
            .unwrap()
            .file_name()
            .unwrap()
            .to_str()
            .unwrap()
            .starts_with("js"));
        bridge.poll_host_for_test();
        assert_eq!(bridge.state().source, "host");
        assert_eq!(bridge.current().buttons[2], 1);
        assert_eq!(bridge.current().axes[0], 1234);

        let page = JoyFrame::from_lists(&[1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], &[0; 6]).unwrap();
        bridge.inject(page);
        bridge.poll_host_for_test();
        assert_eq!(bridge.state().source, "page");

        let mut short = JoyFrame::idle();
        apply_js_event(&mut short, &js_event(JS_EVENT_BUTTON, 1, 0));
        assert_eq!(short.buttons[1], 0);
    }

    #[test]
    fn tcp_clients_receive_frames_and_a_busy_port_is_skipped() {
        let held = TcpListener::bind("0.0.0.0:0").unwrap();
        let busy = held.local_addr().unwrap().port();
        assert!(JoyBridge::new().listen("127.0.0.1", busy).is_none());
        drop(held);

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        drop(listener);
        let bridge = JoyBridge::new();
        let handle = bridge.listen("127.0.0.1", port).unwrap();
        let mut buttons = [0u8; 11];
        buttons[2] = 1;
        bridge.inject(JoyFrame::from_lists(&buttons, &[0, 0, -32767, 100, 0, -32767]).unwrap());
        let mut socket = TcpStream::connect(("127.0.0.1", port)).unwrap();
        socket
            .set_read_timeout(Some(Duration::from_millis(400)))
            .unwrap();
        let mut buf = [0u8; FRAME_LEN];
        socket.read_exact(&mut buf).unwrap();
        let decoded = JoyFrame::decode(&buf);
        assert_eq!(decoded.buttons[2], 1);
        assert_eq!(decoded.axes[3], 100);
        bridge
            .fail_writes
            .store(true, std::sync::atomic::Ordering::Relaxed);
        thread::sleep(Duration::from_millis(40));
        drop(socket);
        bridge.shutdown();
        let _ = TcpStream::connect(("127.0.0.1", port));
        let _ = handle.join();
    }
}
