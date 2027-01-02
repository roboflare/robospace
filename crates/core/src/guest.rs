//! QEMU `virt` guest that stands in for the RDK X5 Ubuntu userspace.
//!
//! The guest is not the vendor 6.1.83 image. It is an aarch64 Ubuntu 22.04
//! cloud image. Programs see `can0`–`can3`, `/dev/ttyUSB0` and a virtual Xbox
//! pad because QEMU attaches Kvaser PCI CAN controllers and the cloud-init
//! script inside the image bridges those SocketCAN links to the host.

use std::cell::RefCell;
use std::ffi::OsString;
use std::fs;
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

use crate::error::{Error, Result};
use crate::model::GuestConfig;

const IMAGE_URL: &str =
    "https://cloud-images.ubuntu.com/jammy/current/jammy-server-cloudimg-arm64.img";

/// Ubuntu cloud images ship a 2.2 GiB virtual disk. After cloud-init packages
/// that root is full, so `board up` grows the qcow2 before QEMU starts.
const GUEST_DISK_BYTES: u64 = 16 * 1024 * 1024 * 1024;

thread_local! {
    static BOARD_ROOT: RefCell<Option<PathBuf>> = const { RefCell::new(None) };
    static PATH_OVERRIDE: RefCell<Option<OsString>> = const { RefCell::new(None) };
    static FIRMWARE_OVERRIDE: RefCell<Option<PathBuf>> = const { RefCell::new(None) };
    static IMAGE_URL_OVERRIDE: RefCell<Option<String>> = const { RefCell::new(None) };
    static KILL_OVERRIDE: RefCell<Option<PathBuf>> = const { RefCell::new(None) };
    static PROC_OVERRIDE: RefCell<Option<PathBuf>> = const { RefCell::new(None) };
}

static PATH_GLOBAL: Mutex<Option<OsString>> = Mutex::new(None);

fn lock_path() -> MutexGuard<'static, Option<OsString>> {
    PATH_GLOBAL
        .lock()
        .unwrap_or_else(|poison| poison.into_inner())
}

pub fn set_board_root_for_test(path: Option<PathBuf>) {
    BOARD_ROOT.with(|slot| *slot.borrow_mut() = path);
}

pub fn set_path_override_for_test(path: Option<OsString>) {
    PATH_OVERRIDE.with(|slot| *slot.borrow_mut() = path);
}

/// Visible to the engine thread, which does not share the test thread's local path.
pub fn set_path_override_global_for_test(path: Option<OsString>) {
    *lock_path() = path;
}

pub fn set_firmware_override_for_test(path: Option<PathBuf>) {
    FIRMWARE_OVERRIDE.with(|slot| *slot.borrow_mut() = path);
}

pub fn set_image_url_for_test(url: Option<String>) {
    IMAGE_URL_OVERRIDE.with(|slot| *slot.borrow_mut() = url);
}

pub fn set_kill_bin_for_test(path: Option<PathBuf>) {
    KILL_OVERRIDE.with(|slot| *slot.borrow_mut() = path);
}

pub fn set_proc_root_for_test(path: Option<PathBuf>) {
    PROC_OVERRIDE.with(|slot| *slot.borrow_mut() = path);
}

fn kill_bin() -> PathBuf {
    KILL_OVERRIDE
        .with(|slot| slot.borrow().clone())
        .unwrap_or_else(|| PathBuf::from("/bin/kill"))
}

fn signal_pid(pid: u32, stop: bool) -> Result<()> {
    let flag = if stop { "-STOP" } else { "-CONT" };
    let status = Command::new(kill_bin())
        .args([flag, &pid.to_string()])
        .status()
        .map_err(|error| Error::Board(format!("guest signal: {error}")))?;
    if status.success() {
        Ok(())
    } else {
        Err(Error::Board(format!("guest signal {flag} failed")))
    }
}

pub fn home_from(home: Option<OsString>) -> PathBuf {
    home.map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("."))
}

pub fn board_cache() -> PathBuf {
    if let Some(root) = BOARD_ROOT.with(|slot| slot.borrow().clone()) {
        return root;
    }
    home_from(std::env::var_os("HOME")).join(".cache/robospace/board")
}

pub fn image_path() -> PathBuf {
    board_cache().join("jammy-server-cloudimg-arm64.img")
}

pub fn key_path() -> PathBuf {
    board_cache().join("id_ed25519")
}

pub struct QemuRequest<'a> {
    pub guest: &'a GuestConfig,
    pub image: &'a Path,
    pub firmware: &'a Path,
    pub seed: &'a Path,
    pub accel: &'a str,
}

pub fn qemu_argv(request: &QemuRequest<'_>) -> Vec<String> {
    let mut argv = vec![
        "qemu-system-aarch64".into(),
        "-machine".into(),
        "virt".into(),
    ];
    // `-accel` takes one name. `kvm:tcg` is only valid on `-machine accel=`.
    for name in request.accel.split(':').filter(|name| !name.is_empty()) {
        argv.push("-accel".into());
        argv.push(name.to_string());
    }
    argv.extend([
        "-cpu".into(),
        request.guest.cpu.clone(),
        "-smp".into(),
        "4".into(),
        "-m".into(),
        request.guest.memory_mb.to_string(),
        "-bios".into(),
        request.firmware.display().to_string(),
        "-drive".into(),
        format!(
            "if=none,file={},format=qcow2,id=hd0",
            request.image.display()
        ),
        "-device".into(),
        "virtio-blk-device,drive=hd0".into(),
        "-drive".into(),
        format!(
            "if=none,file={},format=raw,id=cidata",
            request.seed.display()
        ),
        "-device".into(),
        "virtio-blk-device,drive=cidata".into(),
        "-netdev".into(),
        format!("user,id=net0,hostfwd=tcp::{}-:22", request.guest.ssh_port),
        "-device".into(),
        "virtio-net-device,netdev=net0".into(),
    ]);
    // Four Kvaser PCI CAN controllers so the guest sees `can0`–`can3` as
    // kind `can`. `ip link show type can` ignores the vcan links this
    // guest used before. Each controller sits on its own QEMU CAN bus.
    // Frames still reach the plant through the guest SocketCAN relay.
    for index in 0..4 {
        argv.push("-object".into());
        argv.push(format!("can-bus,id=canbus{index}"));
    }
    for index in 0..4 {
        argv.push("-device".into());
        argv.push(format!("kvaser_pci,canbus=canbus{index}"));
    }
    argv.extend([
        "-display".into(),
        "none".into(),
        "-serial".into(),
        "stdio".into(),
        "-monitor".into(),
        "none".into(),
    ]);
    argv
}

pub fn firmware_path() -> Option<PathBuf> {
    if let Some(path) = FIRMWARE_OVERRIDE.with(|slot| slot.borrow().clone()) {
        return path.is_file().then_some(path);
    }
    [
        "/usr/share/AAVMF/AAVMF_CODE.fd",
        "/usr/share/qemu-efi-aarch64/QEMU_EFI.fd",
        "/usr/share/AAVMF/AAVMF_CODE.ms.fd",
    ]
    .into_iter()
    .map(PathBuf::from)
    .find(|path| path.is_file())
}

pub fn accel_name(kvm: bool) -> &'static str {
    if kvm {
        "kvm:tcg"
    } else {
        "tcg"
    }
}

pub fn select_cpu(requested: &str, help: &str) -> String {
    let listed = |name: &str| {
        help.lines()
            .any(|line| line.split_whitespace().any(|word| word == name))
    };
    if listed(requested) {
        return requested.to_string();
    }
    for fallback in ["cortex-a72", "cortex-a53", "max"] {
        if listed(fallback) {
            return fallback.to_string();
        }
    }
    requested.to_string()
}

fn cpu_help(qemu: &Path) -> Result<String> {
    let output = Command::new(qemu)
        .args(["-cpu", "help"])
        .output()
        .map_err(|error| Error::Board(format!("failed to start qemu-system-aarch64: {error}")))?;
    let mut text = String::from_utf8_lossy(&output.stdout).into_owned();
    text.push_str(&String::from_utf8_lossy(&output.stderr));
    Ok(text)
}

/// Doctor text for the configured guest CPU and the model QEMU will actually run.
pub fn cpu_doctor_line(requested: &str) -> String {
    match tool("qemu-system-aarch64") {
        Ok(qemu) => {
            let help = cpu_help(&qemu).unwrap_or_default();
            let selected = select_cpu(requested, &help);
            if selected == requested {
                format!("guest cpu: {requested}")
            } else {
                format!("guest cpu: configured {requested}, qemu uses {selected}")
            }
        }
        Err(_) => format!("guest cpu: configured {requested}; qemu-system-aarch64 missing"),
    }
}

fn image_url() -> String {
    IMAGE_URL_OVERRIDE
        .with(|slot| slot.borrow().clone())
        .unwrap_or_else(|| IMAGE_URL.to_string())
}

fn parse_virtual_size(info: &str) -> Option<u64> {
    let rest = info.split_once("\"virtual-size\":")?.1;
    let digits: String = rest
        .chars()
        .skip_while(|ch| ch.is_whitespace())
        .take_while(|ch| ch.is_ascii_digit())
        .collect();
    digits.parse().ok()
}

fn proc_root() -> PathBuf {
    PROC_OVERRIDE
        .with(|slot| slot.borrow().clone())
        .unwrap_or_else(|| PathBuf::from("/proc"))
}

fn pid_alive(pid: u32) -> bool {
    // `kill -0` still succeeds for a zombie, so read `/proc/<pid>/stat`.
    fs::read_to_string(format!("/proc/{pid}/stat"))
        .ok()
        .and_then(|stat| {
            stat.rsplit_once(')')
                .and_then(|(_, rest)| rest.split_whitespace().next().map(str::to_owned))
        })
        .is_some_and(|state| state != "Z")
}

fn wait_until_dead(pid: u32) {
    for _ in 0..20 {
        if !pid_alive(pid) {
            return;
        }
        thread::sleep(std::time::Duration::from_millis(50));
    }
}

fn stop_pid(pid: u32) {
    let _ = Command::new(kill_bin())
        .args(["-TERM", &pid.to_string()])
        .status();
    wait_until_dead(pid);
    if pid_alive(pid) {
        let _ = Command::new(kill_bin())
            .args(["-KILL", &pid.to_string()])
            .status();
        wait_until_dead(pid);
    }
}

fn overlay_path() -> PathBuf {
    board_cache().join(format!("guest-{}.qcow2", std::process::id()))
}

fn overlay_owner(text: &str) -> Option<u32> {
    let start = text.find("guest-")?;
    let rest = &text[start + 6..];
    let digits: String = rest.chars().take_while(|ch| ch.is_ascii_digit()).collect();
    if digits.is_empty() || !rest[digits.len()..].starts_with(".qcow2") {
        return None;
    }
    digits.parse().ok()
}

fn stale_guest_pids() -> Vec<u32> {
    let ours = overlay_path();
    let ours = ours.to_string_lossy();
    let mut pids = Vec::new();
    let Ok(entries) = fs::read_dir(proc_root()) else {
        return pids;
    };
    for entry in entries.flatten() {
        let Some(pid) = entry
            .file_name()
            .to_str()
            .and_then(|name| name.parse::<u32>().ok())
        else {
            continue;
        };
        let Ok(bytes) = fs::read(entry.path().join("cmdline")) else {
            continue;
        };
        if bytes.is_empty() {
            continue;
        }
        let text = String::from_utf8_lossy(&bytes).replace('\0', " ");
        if !text.contains("qemu-system-aarch64") {
            continue;
        }
        if text.contains(ours.as_ref()) {
            pids.push(pid);
            continue;
        }
        if let Some(owner) = overlay_owner(&text) {
            if owner != std::process::id() && !pid_alive(owner) {
                pids.push(pid);
            }
        }
    }
    pids
}

/// A killed `serve` can leave QEMU holding this process overlay. Reclaim only
/// that overlay or an overlay whose owner pid is gone, so another live guest
/// that shares the base image keeps running.
fn reclaim_stale_guest() {
    for pid in stale_guest_pids() {
        stop_pid(pid);
    }
}

fn create_overlay(base: &Path, overlay: &Path) -> Result<()> {
    if overlay.exists() {
        fs::remove_file(overlay).map_err(|error| Error::io(overlay, error))?;
    }
    let qemu_img = tool("qemu-img")?;
    let status = Command::new(&qemu_img)
        .args(["create", "-f", "qcow2", "-F", "qcow2", "-b"])
        .arg(base)
        .arg(overlay)
        .status()
        .map_err(|error| Error::Board(format!("qemu-img: {error}")))?;
    if status.success() {
        Ok(())
    } else {
        Err(Error::Board(format!(
            "qemu-img create exited with {status}"
        )))
    }
}

fn guest_disk_bytes(image: &Path) -> Result<u64> {
    let qemu_img = tool("qemu-img")?;
    let output = Command::new(&qemu_img)
        .args(["info", "--output=json"])
        .arg(image)
        .output()
        .map_err(|error| Error::Board(format!("qemu-img: {error}")))?;
    if !output.status.success() {
        let detail = String::from_utf8_lossy(&output.stderr);
        let detail = detail.trim();
        return Err(Error::Board(if detail.is_empty() {
            format!("qemu-img info exited with {}", output.status)
        } else {
            format!("qemu-img info exited with {}: {detail}", output.status)
        }));
    }
    parse_virtual_size(&String::from_utf8_lossy(&output.stdout))
        .ok_or_else(|| Error::Board("qemu-img info did not report a virtual size".into()))
}

fn ensure_guest_disk(image: &Path) -> Result<()> {
    if guest_disk_bytes(image)? >= GUEST_DISK_BYTES {
        return Ok(());
    }
    let qemu_img = tool("qemu-img")?;
    let status = Command::new(&qemu_img)
        .arg("resize")
        .arg(image)
        .arg(GUEST_DISK_BYTES.to_string())
        .status()
        .map_err(|error| Error::Board(format!("qemu-img: {error}")))?;
    if status.success() {
        Ok(())
    } else {
        Err(Error::Board(format!(
            "qemu-img resize exited with {status}"
        )))
    }
}

#[cfg(test)]
thread_local! {
    static SKIP_TOOL: std::cell::Cell<Option<&'static str>> = const { std::cell::Cell::new(None) };
}

fn tool(name: &str) -> Result<PathBuf> {
    #[cfg(test)]
    if SKIP_TOOL.with(|slot| slot.get() == Some(name)) {
        SKIP_TOOL.with(|slot| slot.set(None));
        return Err(Error::Board(format!("missing {name}")));
    }
    which(name).ok_or_else(|| Error::Board(format!("missing {name}")))
}

#[cfg(test)]
fn skip_tool_once(name: &'static str) {
    SKIP_TOOL.with(|slot| slot.set(Some(name)));
}

pub fn missing_tools() -> Vec<String> {
    let mut missing = Vec::new();
    for (bin, package) in [
        ("qemu-system-aarch64", "qemu-system-arm"),
        ("qemu-img", "qemu-utils"),
        ("cloud-localds", "cloud-image-utils"),
        ("ssh", "openssh-client"),
        ("ssh-keygen", "openssh-client"),
    ] {
        if which(bin).is_none() {
            missing.push(format!("{bin} ({package})"));
        }
    }
    if firmware_path().is_none() {
        missing.push("AAVMF firmware (qemu-efi-aarch64)".into());
    }
    if !image_path().is_file() {
        missing.push(format!(
            "Ubuntu image {} (`robospace board fetch`)",
            image_path().display()
        ));
    }
    missing
}

pub fn which(name: &str) -> Option<PathBuf> {
    let paths = PATH_OVERRIDE
        .with(|slot| slot.borrow().clone())
        .or_else(|| lock_path().clone());
    which_in(name, paths.or_else(|| std::env::var_os("PATH")))
}

pub fn which_in(name: &str, paths: Option<OsString>) -> Option<PathBuf> {
    paths.and_then(|paths| {
        std::env::split_paths(&paths).find_map(|dir| {
            let candidate = dir.join(name);
            candidate.is_file().then_some(candidate)
        })
    })
}

pub fn fetch_image() -> Result<PathBuf> {
    let destination = image_path();
    let parent = destination.parent().unwrap_or(Path::new("."));
    fs::create_dir_all(parent).map_err(|error| Error::io(parent, error))?;
    if destination.is_file() {
        return Ok(destination);
    }
    let url = image_url();
    let response = crate::http::get(&url)
        .call()
        .map_err(|error| Error::Board(format!("download {url}: {error}")))?;
    let temporary = destination.with_extension("img.partial");
    let mut file = fs::File::create(&temporary).map_err(|error| Error::io(&temporary, error))?;
    crate::error::adapt_io(
        std::io::copy(&mut response.into_reader(), &mut file).map(|_| ()),
        &temporary,
    )?;
    fs::rename(&temporary, &destination).map_err(|error| Error::io(&destination, error))?;
    Ok(destination)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ConsoleLogin {
    WaitLogin,
    WaitPassword,
    Ready,
}

pub struct GuestProcess {
    child: Child,
    stdin: Option<ChildStdin>,
    pub serial: Arc<Mutex<String>>,
    pub ssh: String,
    login: ConsoleLogin,
}

impl GuestProcess {
    #[allow(clippy::question_mark)]
    pub fn spawn(
        guest: &GuestConfig,
        can_port: u16,
        imu_port: u16,
        joy_port: u16,
        depth_port: u16,
    ) -> Result<Self> {
        let missing = missing_tools();
        if !missing.is_empty() {
            return Err(Error::Board(format!(
                "simulation board is missing: {}",
                missing.join(", ")
            )));
        }
        let image = image_path();
        reclaim_stale_guest();
        ensure_guest_disk(&image)?;
        let overlay = overlay_path();
        create_overlay(&image, &overlay)?;
        let firmware = firmware_path().expect("checked");
        let seed = write_seed(
            can_port,
            imu_port,
            joy_port,
            depth_port,
            guest.can_bitrate,
            guest.imu.baud,
        )?;
        let qemu = match tool("qemu-system-aarch64") {
            Ok(path) => path,
            Err(error) => return Err(error),
        };
        let mut launched = guest.clone();
        launched.cpu = select_cpu(&guest.cpu, &cpu_help(&qemu)?);
        if launched.cpu != guest.cpu {
            eprintln!(
                "qemu-system-aarch64 has no CPU model '{}', using {}",
                guest.cpu, launched.cpu
            );
        }
        let accel = accel_name(Path::new("/dev/kvm").exists());
        let argv = qemu_argv(&QemuRequest {
            guest: &launched,
            image: &overlay,
            firmware: &firmware,
            seed: &seed,
            accel,
        });
        let mut command = Command::new(&qemu);
        command
            .args(&argv[1..])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        let mut child = command.spawn().map_err(|error| {
            Error::Board(format!("failed to start qemu-system-aarch64: {error}"))
        })?;
        let serial = Arc::new(Mutex::new(String::new()));
        pipe_reader(child.stdout.take(), Arc::clone(&serial));
        pipe_reader(child.stderr.take(), Arc::clone(&serial));
        Ok(Self {
            stdin: child.stdin.take(),
            child,
            serial,
            ssh: format!("ubuntu@127.0.0.1:{}", guest.ssh_port),
            login: ConsoleLogin::WaitLogin,
        })
    }

    pub fn running(&mut self) -> bool {
        matches!(self.child.try_wait(), Ok(None))
    }

    pub fn pause(&mut self) -> Result<()> {
        signal_pid(self.child.id(), true)
    }

    pub fn resume(&mut self) -> Result<()> {
        signal_pid(self.child.id(), false)
    }

    pub fn serial_tail(&self) -> String {
        self.serial.lock().expect("serial").clone()
    }

    /// Login detection still needs a plain-text view of the same bytes.
    pub fn serial_plain(&self) -> String {
        sanitize_serial(&self.serial_tail())
    }

    /// True after the serial console has accepted the ubuntu login.
    pub fn console_ready(&self) -> bool {
        matches!(self.login, ConsoleLogin::WaitPassword | ConsoleLogin::Ready)
    }

    pub fn write_serial(&mut self, data: &str) -> Result<()> {
        let stdin = self
            .stdin
            .as_mut()
            .ok_or_else(|| Error::Board("guest serial is closed".into()))?;
        stdin
            .write_all(data.as_bytes())
            .and_then(|()| stdin.flush())
            .map_err(|error| Error::Board(format!("guest serial: {error}")))
    }

    /// After the kernel reaches the serial login prompt, sign in as ubuntu so
    /// the page console is a shell for commands and the motion program.
    pub fn poll_console(&mut self) {
        let serial = self.serial_plain();
        let last = serial
            .trim_end()
            .rsplit('\n')
            .next()
            .unwrap_or("")
            .trim_end();
        match self.login {
            ConsoleLogin::WaitLogin if last.ends_with("login:") => {
                if self.write_serial("ubuntu\n").is_ok() {
                    self.login = ConsoleLogin::WaitPassword;
                }
            }
            ConsoleLogin::WaitPassword if last.to_ascii_lowercase().contains("password:") => {
                if self.write_serial("ubuntu\n").is_ok() {
                    self.login = ConsoleLogin::Ready;
                }
            }
            ConsoleLogin::Ready if last.ends_with("login:") => {
                self.login = ConsoleLogin::WaitLogin;
            }
            _ => {}
        }
    }

    pub fn stop(&mut self) {
        self.stdin.take();
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl Drop for GuestProcess {
    fn drop(&mut self) {
        self.stop();
    }
}

fn pipe_reader<R>(stream: Option<R>, buffer: Arc<Mutex<String>>)
where
    R: Read + Send + 'static,
{
    let Some(mut stream) = stream else {
        return;
    };
    thread::spawn(move || {
        let mut chunk = [0u8; 1024];
        loop {
            match stream.read(&mut chunk) {
                Ok(0) | Err(_) => break,
                Ok(count) => {
                    push_serial(&buffer, &String::from_utf8_lossy(&chunk[..count]));
                }
            }
        }
    });
}

/// Keep enough raw TTY bytes for scrollback, including ANSI sequences.
const SERIAL_MAX: usize = 96_000;
const SERIAL_KEEP: usize = 64_000;

fn push_serial(buffer: &Mutex<String>, chunk: &str) {
    let mut text = buffer.lock().expect("serial");
    text.push_str(chunk);
    if text.len() > SERIAL_MAX {
        let mut drain = text.len() - SERIAL_KEEP;
        while drain < text.len() && !text.is_char_boundary(drain) {
            drain += 1;
        }
        text.drain(..drain);
    }
}

fn sanitize_serial(raw: &str) -> String {
    let mut out = String::new();
    let mut chars = raw.chars().peekable();
    while let Some(ch) = chars.next() {
        match ch {
            '\u{1b}' => {
                if chars.peek() == Some(&'[') {
                    chars.next();
                    for next in chars.by_ref() {
                        if next.is_ascii_alphabetic() {
                            break;
                        }
                    }
                }
            }
            '\r' => {
                if chars.peek() == Some(&'\n') {
                    chars.next();
                    out.push('\n');
                } else if let Some(pos) = out.rfind('\n') {
                    out.truncate(pos + 1);
                } else {
                    out.clear();
                }
            }
            '\u{8}' | '\u{7f}' => {
                out.pop();
            }
            _ => out.push(ch),
        }
    }
    out
}

#[allow(clippy::question_mark)]
fn write_seed(
    can_port: u16,
    imu_port: u16,
    joy_port: u16,
    depth_port: u16,
    can_bitrate: u32,
    imu_baud: u32,
) -> Result<PathBuf> {
    let directory = board_cache();
    if let Err(error) = crate::error::adapt_io(fs::create_dir_all(&directory), &directory) {
        return Err(error);
    }
    if let Err(error) = ensure_key() {
        return Err(error);
    }
    let public = fs::read_to_string(key_path().with_extension("pub"))
        .map_err(|error| Error::io(&key_path().with_extension("pub"), error))?;
    let user_data = directory.join("user-data");
    let meta_data = directory.join("meta-data");
    let seed = directory.join("seed.img");
    let script = include_str!("../../../configs/guest/bootstrap.sh");
    let relay = include_str!("../../../configs/guest/can_relay.py");
    let joy = include_str!("../../../configs/guest/joy_relay.py");
    let depth = include_str!("../../../configs/guest/depth_relay.py");
    fs::write(
        &meta_data,
        format!(
            "instance-id: {}\nlocal-hostname: rdk-x5\n",
            instance_id(script, relay, joy, depth)
        ),
    )
    .map_err(|error| Error::io(&meta_data, error))?;
    let user = format!(
        "#cloud-config\nhostname: rdk-x5\nssh_pwauth: true\nusers:\n  - name: ubuntu\n    sudo: ALL=(ALL) NOPASSWD:ALL\n    shell: /bin/bash\n    lock_passwd: false\n    plain_text_passwd: ubuntu\n    ssh_authorized_keys:\n      - {public}\nbootcmd:\n  - [sh, -c, \"export TMPDIR=/dev/shm; root_src=$(findmnt -n -o SOURCE / || true); case \\\"$root_src\\\" in /dev/vd[a-z][0-9]*) disk=${{root_src%%[0-9]*}}; part=${{root_src##*[!0-9]}}; growpart \\\"$disk\\\" \\\"$part\\\" || true; resize2fs \\\"$root_src\\\" || true;; esac\"]\n  - [sh, -c, \"mkdir -p /etc/apt/apt.conf.d; printf '%s\\\\n' 'APT::Periodic::Enable \\\"0\\\";' 'APT::Periodic::Update-Package-Lists \\\"0\\\";' 'APT::Periodic::Download-Upgradeable-Packages \\\"0\\\";' 'APT::Periodic::Unattended-Upgrade \\\"0\\\";' 'DPkg::Lock::Timeout \\\"1800\\\";' >/etc/apt/apt.conf.d/99robospace-apt; systemctl stop apt-daily.timer apt-daily-upgrade.timer >/dev/null 2>&1 || true; systemctl disable apt-daily.timer apt-daily-upgrade.timer >/dev/null 2>&1 || true; systemctl mask apt-daily.service apt-daily-upgrade.service >/dev/null 2>&1 || true; systemctl stop unattended-upgrades.service >/dev/null 2>&1 || true; systemctl disable unattended-upgrades.service >/dev/null 2>&1 || true\"]\n  - [sh, -c, \"sed -i 's/^LABEL=UEFI/# LABEL=UEFI/' /etc/fstab || true; mkdir -p /etc/systemd/system.conf.d; printf '%s\\\\n' '[Manager]' 'DefaultTimeoutStartSec=300s' 'DefaultDeviceTimeoutSec=300s' >/etc/systemd/system.conf.d/99robospace.conf; systemctl enable --now serial-getty@ttyAMA0 >/dev/null 2>&1 || true\"]\nwrite_files:\n  - path: /var/lib/robospace/bootstrap.sh\n    permissions: \"0755\"\n    encoding: b64\n    content: {script_b64}\n  - path: /var/lib/robospace/can_relay.py\n    permissions: \"0644\"\n    encoding: b64\n    content: {relay_b64}\n  - path: /var/lib/robospace/joy_relay.py\n    permissions: \"0644\"\n    encoding: b64\n    content: {joy_b64}\n  - path: /var/lib/robospace/depth_relay.py\n    permissions: \"0644\"\n    encoding: b64\n    content: {depth_b64}\nruncmd:\n  - [bash, /var/lib/robospace/bootstrap.sh, \"10.0.2.2\", \"{can_port}\", \"{imu_port}\", \"{joy_port}\", \"{can_bitrate}\", \"{imu_baud}\", \"{depth_port}\"]\n",
        public = public.trim(),
        script_b64 = base64(script.as_bytes()),
        relay_b64 = base64(relay.as_bytes()),
        joy_b64 = base64(joy.as_bytes()),
        depth_b64 = base64(depth.as_bytes()),
        can_port = can_port,
        imu_port = imu_port,
        joy_port = joy_port,
        can_bitrate = can_bitrate,
        imu_baud = imu_baud,
        depth_port = depth_port,
    );
    if let Err(error) = crate::error::adapt_io(fs::write(&user_data, user), &user_data) {
        return Err(error);
    }
    let localds = match tool("cloud-localds") {
        Ok(path) => path,
        Err(error) => return Err(error),
    };
    let status = Command::new(&localds)
        .arg(&seed)
        .arg(&user_data)
        .arg(&meta_data)
        .status()
        .map_err(|error| Error::Board(format!("cloud-localds: {error}")))?;
    if !status.success() {
        return Err(Error::Board(format!("cloud-localds exited with {status}")));
    }
    Ok(seed)
}

fn ensure_key() -> Result<()> {
    let path = key_path();
    if path.is_file() {
        return Ok(());
    }
    let parent = path.parent().unwrap_or(Path::new("."));
    fs::create_dir_all(parent).map_err(|error| Error::io(parent, error))?;
    let keygen = tool("ssh-keygen")?;
    let status = Command::new(&keygen)
        .args(["-t", "ed25519", "-N", "", "-f"])
        .arg(&path)
        .status()
        .map_err(|error| Error::Board(format!("ssh-keygen: {error}")))?;
    if status.success() {
        Ok(())
    } else {
        Err(Error::Board(format!("ssh-keygen exited with {status}")))
    }
}

fn instance_id(script: &str, can: &str, joy: &str, depth: &str) -> String {
    use sha2::{Digest, Sha256};
    let mut hasher = Sha256::new();
    hasher.update(script.as_bytes());
    hasher.update(can.as_bytes());
    hasher.update(joy.as_bytes());
    hasher.update(depth.as_bytes());
    let digest = hasher.finalize();
    let mut hex = String::from("rdk-x5-");
    for byte in digest.iter().take(6) {
        hex.push_str(&format!("{byte:02x}"));
    }
    hex
}

fn base64(bytes: &[u8]) -> String {
    const TABLE: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::new();
    for chunk in bytes.chunks(3) {
        let mut buf = [0u8; 3];
        for (index, byte) in chunk.iter().enumerate() {
            buf[index] = *byte;
        }
        let n = (u32::from(buf[0]) << 16) | (u32::from(buf[1]) << 8) | u32::from(buf[2]);
        out.push(TABLE[((n >> 18) & 63) as usize] as char);
        out.push(TABLE[((n >> 12) & 63) as usize] as char);
        if chunk.len() > 1 {
            out.push(TABLE[((n >> 6) & 63) as usize] as char);
        } else {
            out.push('=');
        }
        if chunk.len() > 2 {
            out.push(TABLE[(n & 63) as usize] as char);
        } else {
            out.push('=');
        }
    }
    out
}

/// Match the guest serial TTY to the page console so full-screen tools such as
/// `vi` draw inside the visible rows and columns.
pub fn resize_serial(guest: &GuestConfig, rows: u16, cols: u16) -> Result<()> {
    if !(2..=240).contains(&rows) || !(2..=240).contains(&cols) {
        return Err(Error::Board(
            "serial size needs 2 to 240 rows and columns".into(),
        ));
    }
    ssh_exec(
        guest,
        &format!("stty -F /dev/ttyAMA0 rows {rows} cols {cols}"),
    )
}

fn ssh_wait(
    result: std::io::Result<Option<std::process::ExitStatus>>,
) -> Result<Option<std::process::ExitStatus>> {
    result.map_err(|error| Error::Board(format!("ssh: {error}")))
}

fn ssh_timeout() -> Duration {
    #[cfg(test)]
    {
        Duration::from_millis(400)
    }
    #[cfg(not(test))]
    {
        Duration::from_secs(8)
    }
}

pub fn ssh_exec(guest: &GuestConfig, command: &str) -> Result<()> {
    let ssh = tool("ssh")?;
    let mut child = Command::new(&ssh)
        .args(["-i"])
        .arg(key_path())
        .args(["-p"])
        .arg(guest.ssh_port.to_string())
        .args([
            "-o",
            "StrictHostKeyChecking=no",
            "-o",
            "UserKnownHostsFile=/dev/null",
            "-o",
            "ConnectTimeout=5",
            "-o",
            "BatchMode=yes",
            "-o",
            "ServerAliveInterval=2",
            "-o",
            "ServerAliveCountMax=2",
            "ubuntu@127.0.0.1",
            command,
        ])
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .map_err(|error| Error::Board(format!("ssh: {error}")))?;
    let started = Instant::now();
    loop {
        match ssh_wait(child.try_wait())? {
            Some(status) => {
                if status.success() {
                    return Ok(());
                }
                return Err(Error::Board(format!("ssh exited with {status}")));
            }
            None if started.elapsed() > ssh_timeout() => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(Error::Board("ssh timed out".into()));
            }
            None => thread::sleep(Duration::from_millis(20)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{CanChannel, GuestConfig, ImuPort};

    fn guest() -> GuestConfig {
        GuestConfig {
            ssh_port: 2222,
            cpu: "cortex-a55".into(),
            memory_mb: 2048,
            can_bitrate: 1_000_000,
            can: vec![
                CanChannel {
                    name: "can0".into(),
                    joints: vec![]
                };
                4
            ],
            imu: ImuPort {
                baud: 921_600,
                device: "/dev/ttyUSB0".into(),
                usb: "usb3_2".into(),
                rate_hz: 500,
                source: "test".into(),
            },
        }
    }

    #[test]
    fn qemu_argv_is_an_aarch64_virt_machine() {
        let guest = guest();
        let argv = qemu_argv(&QemuRequest {
            guest: &guest,
            image: Path::new("disk.img"),
            firmware: Path::new("AAVMF_CODE.fd"),
            seed: Path::new("seed.img"),
            accel: "tcg",
        });
        assert_eq!(argv[0], "qemu-system-aarch64");
        let joined = argv.join(" ");
        assert!(joined.contains("-machine virt"));
        assert!(joined.contains("-cpu cortex-a55"));
        assert!(joined.contains("hostfwd=tcp::2222-:22"));
        assert!(joined.contains("-accel tcg"));
        assert!(joined.contains("can-bus,id=canbus0"));
        assert!(joined.contains("can-bus,id=canbus3"));
        assert!(joined.contains("kvaser_pci,canbus=canbus0"));
        assert!(joined.contains("kvaser_pci,canbus=canbus3"));
        let kvm = qemu_argv(&QemuRequest {
            guest: &guest,
            image: Path::new("disk.img"),
            firmware: Path::new("AAVMF_CODE.fd"),
            seed: Path::new("seed.img"),
            accel: "kvm:tcg",
        });
        assert!(kvm
            .windows(2)
            .any(|pair| pair[0] == "-accel" && pair[1] == "kvm"));
        assert!(kvm
            .windows(2)
            .any(|pair| pair[0] == "-accel" && pair[1] == "tcg"));
        assert!(!kvm.iter().any(|arg| arg == "kvm:tcg"));
        let jammy = "  cortex-a15\n  cortex-a53\n  cortex-a72\n  max\n";
        assert_eq!(select_cpu("cortex-a55", jammy), "cortex-a72");
        assert_eq!(
            select_cpu("cortex-a55", "  cortex-a55\n  max\n"),
            "cortex-a55"
        );
        assert_eq!(select_cpu("cortex-a55", ""), "cortex-a55");
    }

    struct Reset;
    impl Drop for Reset {
        fn drop(&mut self) {
            set_board_root_for_test(None);
            set_path_override_for_test(None);
            set_path_override_global_for_test(None);
            set_firmware_override_for_test(None);
            set_image_url_for_test(None);
            set_kill_bin_for_test(None);
            set_proc_root_for_test(None);
        }
    }

    fn temp(name: &str) -> PathBuf {
        let path = std::env::temp_dir().join(format!(
            "robospace-{name}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir_all(&path).unwrap();
        path
    }

    fn executable(dir: &Path, name: &str, body: &str) -> PathBuf {
        let path = dir.join(name);
        fs::write(&path, body).unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mut permissions = fs::metadata(&path).unwrap().permissions();
            permissions.set_mode(0o755);
            fs::set_permissions(&path, permissions).unwrap();
        }
        path
    }

    fn plain(dir: &Path, name: &str) -> PathBuf {
        let path = dir.join(name);
        fs::write(&path, b"x").unwrap();
        path
    }

    #[test]
    fn helpers_cover_both_arms() {
        assert_eq!(home_from(None), PathBuf::from("."));
        assert_eq!(home_from(Some("house".into())), PathBuf::from("house"));
        assert_eq!(accel_name(true), "kvm:tcg");
        assert_eq!(accel_name(false), "tcg");
        assert_eq!(base64(b""), "");
        assert_eq!(base64(b"a"), "YQ==");
        assert_eq!(base64(b"ab"), "YWI=");
        assert_eq!(base64(b"abc"), "YWJj");
        assert_eq!(base64(b"abcd"), "YWJjZA==");
        assert_eq!(
            parse_virtual_size("{\"virtual-size\": 2361393152}"),
            Some(2_361_393_152)
        );
        assert_eq!(parse_virtual_size("{\"format\": \"qcow2\"}"), None);
        assert_eq!(parse_virtual_size("{\"virtual-size\": }"), None);
        let first = instance_id("boot", "can", "joy", "depth");
        let second = instance_id("boot", "can", "joy2", "depth");
        assert!(first.starts_with("rdk-x5-"));
        assert_ne!(first, second);
        assert_eq!(first, instance_id("boot", "can", "joy", "depth"));
        assert_ne!(first, instance_id("boot", "can", "joy", "depth2"));
        assert!(which_in("anything", None).is_none());
        let _ = image_url();
        let _ = std::thread::spawn(|| {
            let _guard = PATH_GLOBAL.lock().unwrap();
            panic!("poison the path lock");
        })
        .join();
        drop(lock_path());
        let pipe_buffer = std::sync::Arc::new(std::sync::Mutex::new(String::new()));
        pipe_reader(None::<std::fs::File>, std::sync::Arc::clone(&pipe_buffer));
        let pipe_path = temp("pipe").join("line.txt");
        fs::write(&pipe_path, b"hello\n").unwrap();
        pipe_reader(
            Some(std::fs::File::open(&pipe_path).unwrap()),
            std::sync::Arc::clone(&pipe_buffer),
        );
        std::thread::sleep(std::time::Duration::from_millis(100));
        assert!(pipe_buffer.lock().unwrap().contains("hello"));
        let buffer = Mutex::new(String::new());
        push_serial(&buffer, "short");
        push_serial(&buffer, &"x".repeat(100_000));
        assert!(buffer.lock().unwrap().len() <= SERIAL_KEEP);
        assert_eq!(
            sanitize_serial("\u{1b}[0;32mOK\u{1b}[0m\r\nlogin:\u{8} "),
            "OK\nlogin "
        );
        assert_eq!(sanitize_serial("aaa\rbbb\r\nccc"), "bbb\nccc");
        assert_eq!(sanitize_serial("keep\nline\rXXXX"), "keep\nXXXX");
        assert_eq!(sanitize_serial("\u{1b}OK"), "OK");
        assert_eq!(sanitize_serial("ab\u{7f}c"), "ac");
        assert!(ssh_wait(Err(std::io::Error::other("ssh")))
            .unwrap_err()
            .to_string()
            .contains("ssh"));
        assert!(ssh_wait(Ok(None)).unwrap().is_none());
        assert_eq!(sanitize_serial("\u{1b}[31"), "");
        assert!(
            sanitize_serial("\u{1b}[32mUbuntu login:\u{1b}[0m").contains("login:"),
            "plain serial still sees a coloured login prompt"
        );
        let script = include_str!("../../../configs/guest/bootstrap.sh");
        assert!(script.contains("stty -F"));
        assert!(script.contains("rows 32 cols 120"));
        assert!(script.contains("Leave a size the page already applied"));
        assert!(script.contains("http.version HTTP/1.1"));
        assert!(script.contains("/etc/gitconfig"));
        assert!(script.contains("TMPDIR=/dev/shm"));
        assert!(script.contains("linux-modules-extra-"));
        assert!(script.contains("kvaser_pci"));
        assert!(script.contains("type can bitrate"));
        assert!(script.contains("txqueuelen 1000"));
        assert!(!script.contains("type vcan"));
        assert!(script.contains("update_initramfs=no"));
        assert!(script.contains("robospace-guest.service"));
        assert!(script.contains("99robospace-apt"));
        assert!(script.contains("unattended-upgrades"));
        assert!(script.contains("DPkg::Lock::Timeout"));
        assert!(script.contains("mirrors.aliyun.com"));
        assert!(script.contains("timeout 180 apt-get"));
        assert!(script.contains("timeout 600 apt-get"));
        assert!(script.contains("LABEL=UEFI"));
        assert!(script.contains("serial-getty@ttyAMA0"));
        assert!(script.contains("kvaser_pci driver missing"));
        assert!(script.contains("apt-daily-upgrade.timer"));
        assert!(script.contains("ros-humble-joy"));
        assert!(script.contains("packages.ros.org/ros2/ubuntu"));
        assert!(script.contains("rosdistro/ros.key"));
        assert!(script.contains("jammy main"));
        let joy = include_str!("../../../configs/guest/joy_relay.py");
        assert!(joy.contains("@llHHi"));
        let depth = include_str!("../../../configs/guest/depth_relay.py");
        assert!(depth.contains("/camera/camera/depth/image_rect_raw"));
        assert!(depth.contains("16UC1"));
        assert!(script.contains("depth_relay.py"));
        assert!(script.contains("DEPTH_PORT"));
        let can = include_str!("../../../configs/guest/can_relay.py");
        assert!(can.contains("sock.bind((name,))"));
        assert!(can.contains("except OSError"));
        let wide = Mutex::new(String::new());
        // 32_000 + '€' + 63_998 = 96_001 bytes, so the drain index lands inside '€'.
        push_serial(
            &wide,
            &format!("{}€{}", "x".repeat(32_000), "y".repeat(63_998)),
        );
        assert!(wide.lock().unwrap().len() <= SERIAL_KEEP);
    }

    #[test]
    fn missing_tools_lists_everything_then_nothing() {
        let _reset = Reset;
        let root = temp("tools");
        set_board_root_for_test(Some(root.clone()));
        set_path_override_for_test(Some(root.join("empty").into()));
        set_firmware_override_for_test(Some(root.join("missing.fd")));
        let missing = missing_tools();
        assert!(missing
            .iter()
            .any(|item| item.contains("qemu-system-aarch64")));
        assert!(missing.iter().any(|item| item.contains("qemu-img")));
        assert!(missing.iter().any(|item| item.contains("AAVMF")));
        assert!(missing.iter().any(|item| item.contains("Ubuntu image")));
        assert!(GuestProcess::spawn(&guest(), 1, 2, 3, 4).is_err());

        let bin = root.join("bin");
        fs::create_dir_all(&bin).unwrap();
        for name in [
            "qemu-system-aarch64",
            "qemu-img",
            "cloud-localds",
            "ssh",
            "ssh-keygen",
        ] {
            executable(&bin, name, "#!/bin/sh\nexit 0\n");
        }
        let firmware = plain(&root, "AAVMF_CODE.fd");
        fs::write(root.join("jammy-server-cloudimg-arm64.img"), b"img").unwrap();
        set_path_override_for_test(Some(bin.into()));
        set_firmware_override_for_test(Some(firmware.clone()));
        assert!(firmware_path().unwrap().is_file());
        assert!(missing_tools().is_empty());
        assert!(which("qemu-system-aarch64").is_some());
    }

    #[test]
    fn fetch_image_hits_cache_download_and_io_errors() {
        let _reset = Reset;
        let root = temp("fetch");
        set_board_root_for_test(Some(root.clone()));
        fs::write(image_path(), b"cached").unwrap();
        assert_eq!(fetch_image().unwrap(), image_path());

        fs::remove_file(image_path()).unwrap();
        let body = b"ubuntu-image";
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buffer = [0u8; 512];
            let _ = std::io::Read::read(&mut stream, &mut buffer);
            let header = format!(
                "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                body.len()
            );
            use std::io::Write;
            stream.write_all(header.as_bytes()).unwrap();
            stream.write_all(body).unwrap();
        });
        set_image_url_for_test(Some(format!("http://{address}/jammy.img")));
        let saved = fetch_image().unwrap();
        server.join().unwrap();
        assert_eq!(fs::read(saved).unwrap(), body);

        set_image_url_for_test(Some("http://127.0.0.1:9/missing.img".into()));
        fs::remove_file(image_path()).unwrap();
        assert!(fetch_image().unwrap_err().to_string().contains("download"));

        let blocked = root.join("not-a-directory");
        fs::write(&blocked, b"file").unwrap();
        set_board_root_for_test(Some(blocked.join("child")));
        assert!(fetch_image().is_err());

        let root = temp("fetch-create");
        set_board_root_for_test(Some(root.clone()));
        let partial = image_path().with_extension("img.partial");
        fs::create_dir_all(&partial).unwrap();
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buffer = [0u8; 256];
            let _ = std::io::Read::read(&mut stream, &mut buffer);
            use std::io::Write;
            stream
                .write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 1\r\nConnection: close\r\n\r\nx")
                .unwrap();
        });
        set_image_url_for_test(Some(format!("http://{address}/jammy.img")));
        assert!(fetch_image().is_err());
        server.join().unwrap();

        let root = temp("fetch-rename");
        set_board_root_for_test(Some(root));
        fs::create_dir_all(image_path()).unwrap();
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buffer = [0u8; 256];
            let _ = std::io::Read::read(&mut stream, &mut buffer);
            use std::io::Write;
            stream
                .write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 1\r\nConnection: close\r\n\r\nx")
                .unwrap();
        });
        set_image_url_for_test(Some(format!("http://{address}/jammy.img")));
        assert!(fetch_image().is_err());
        server.join().unwrap();

        let root = temp("fetch-short");
        set_board_root_for_test(Some(root));
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buffer = [0u8; 256];
            let _ = std::io::Read::read(&mut stream, &mut buffer);
            use std::io::Write;
            stream
                .write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 100\r\nConnection: close\r\n\r\nx")
                .unwrap();
        });
        set_image_url_for_test(Some(format!("http://{address}/jammy.img")));
        assert!(fetch_image().is_err());
        server.join().unwrap();
    }

    fn wait_serial(process: &GuestProcess, needle: &str) {
        let mut found = false;
        for _ in 0..40 {
            if process.serial_tail().contains(needle) {
                found = true;
                break;
            }
            thread::sleep(std::time::Duration::from_millis(25));
        }
        assert!(found, "serial missing {needle}: {}", process.serial_tail());
    }

    fn install_board(name: &str) -> (PathBuf, PathBuf) {
        let root = temp(name);
        let bin = root.join("bin");
        fs::create_dir_all(&bin).unwrap();
        executable(
            &bin,
            "ssh-keygen",
            "#!/bin/sh\nwhile [ \"$1\" != \"-f\" ] && [ $# -gt 0 ]; do shift; done\nshift\ntouch \"$1\"\necho key > \"$1.pub\"\nexit 0\n",
        );
        executable(
            &bin,
            "cloud-localds",
            "#!/bin/sh\ncp \"$2\" \"$1\"\nexit 0\n",
        );
        executable(
            &bin,
            "qemu-img",
            "#!/bin/sh\nif [ \"$1\" = \"info\" ]; then echo '{\"virtual-size\": 2361393152}'; exit 0; fi\nif [ \"$1\" = \"resize\" ]; then echo resized > \"$(dirname \"$0\")/resized\"; exit 0; fi\nif [ \"$1\" = \"create\" ]; then last=\"\"; for arg in \"$@\"; do last=\"$arg\"; done; touch \"$last\"; exit 0; fi\nexit 1\n",
        );
        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nif [ \"$1\" = \"-cpu\" ]; then echo cortex-a72; exit 0; fi\necho stdout-line\nprintf '\\033[32mTTY\\033[0m\\n'\necho 'Ubuntu login:' >&2\nprintf '%7000s\\n' x\nif read -r line; then echo \"got:$line\"; fi\nsleep 2\n",
        );
        executable(
            &bin,
            "ssh",
            "#!/bin/sh\ncode=$(cat \"$(dirname \"$0\")/ssh-code\" 2>/dev/null || echo 0)\nexit \"$code\"\n",
        );
        fs::write(bin.join("ssh-code"), b"0\n").unwrap();
        let firmware = plain(&root, "AAVMF_CODE.fd");
        fs::write(root.join("jammy-server-cloudimg-arm64.img"), b"img").unwrap();
        set_board_root_for_test(Some(root.clone()));
        set_path_override_for_test(Some(bin.clone().into()));
        set_firmware_override_for_test(Some(firmware));
        (root, bin)
    }

    #[test]
    fn guest_spawns_stops_and_ssh_reports_status() {
        let _reset = Reset;
        let (_root, bin) = install_board("guest");
        let config = guest();
        let mut process = GuestProcess::spawn(&config, 8772, 8773, 8774, 8775).unwrap();
        let user = fs::read_to_string(board_cache().join("user-data")).unwrap();
        assert!(user.contains("joy_relay.py"));
        assert!(user.contains("depth_relay.py"));
        assert!(user.contains("\"8774\""));
        assert!(user.contains("\"8775\""));
        assert!(user.contains("\"921600\""));
        assert!(overlay_path().is_file());
        assert!(user.contains("bootcmd:"));
        assert!(user.contains("LABEL=UEFI"));
        assert!(user.contains("serial-getty@ttyAMA0"));
        assert!(user.contains("growpart"));
        assert!(user.contains("TMPDIR=/dev/shm"));
        assert!(user.contains("99robospace-apt"));
        assert!(user.contains("unattended-upgrades"));
        assert!(user.contains("DPkg::Lock::Timeout"));
        assert!(bin.join("resized").is_file());
        let meta = fs::read_to_string(board_cache().join("meta-data")).unwrap();
        assert!(meta.contains("instance-id: rdk-x5-"));
        assert!(!meta.contains("instance-id: rdk-x5\n"));
        assert!(process.running());
        process.pause().unwrap();
        process.pause().unwrap();
        assert!(process.running());
        process.resume().unwrap();
        process.resume().unwrap();
        thread::sleep(std::time::Duration::from_millis(100));
        let tail = process.serial_tail();
        assert!(tail.contains('x'), "serial length {}", tail.len());
        assert!(
            tail.contains("\u{1b}[32mTTY"),
            "raw serial keeps ANSI: {tail}"
        );
        assert!(
            process.serial_plain().contains("TTY"),
            "plain serial {}",
            process.serial_plain()
        );
        process.write_serial("ping\n").unwrap();
        thread::sleep(std::time::Duration::from_millis(150));
        let echoed = process.serial_tail();
        assert!(echoed.contains("got:ping"), "serial {echoed}");
        process.poll_console();
        process.stop();
        assert!(process.write_serial("x").is_err());
        assert!(!process.running());
        drop(process);

        set_kill_bin_for_test(Some(bin.join("missing-kill")));
        let mut paused = GuestProcess::spawn(&config, 8772, 8773, 8774, 8775).unwrap();
        assert!(paused
            .pause()
            .unwrap_err()
            .to_string()
            .contains("guest signal"));
        executable(&bin, "kill-fail", "#!/bin/sh\nexit 1\n");
        set_kill_bin_for_test(Some(bin.join("kill-fail")));
        assert!(paused
            .resume()
            .unwrap_err()
            .to_string()
            .contains("guest signal"));
        set_kill_bin_for_test(None);
        paused.stop();

        assert!(GuestProcess::spawn(&config, 1, 2, 3, 4).is_ok());
        ssh_exec(&config, "true").unwrap();
        fs::write(bin.join("ssh-code"), b"0\n").unwrap();
        resize_serial(&config, 17, 77).unwrap();
        assert!(resize_serial(&config, 1, 77)
            .unwrap_err()
            .to_string()
            .contains("serial size"));
        assert!(resize_serial(&config, 17, 1)
            .unwrap_err()
            .to_string()
            .contains("serial size"));
        assert!(resize_serial(&config, 241, 77).is_err());
        assert!(resize_serial(&config, 17, 241).is_err());
        fs::write(bin.join("ssh-code"), b"1\n").unwrap();
        assert!(ssh_exec(&config, "false").is_err());
        assert!(resize_serial(&config, 17, 77).is_err());
        executable(&bin, "ssh", "#!/bin/sh\nsleep 5\n");
        assert!(ssh_exec(&config, "true")
            .unwrap_err()
            .to_string()
            .contains("timed out"));
        executable(
            &bin,
            "ssh",
            "#!/bin/sh\ncode=$(cat \"$(dirname \"$0\")/ssh-code\" 2>/dev/null || echo 0)\nexit \"$code\"\n",
        );
        assert!(cpu_doctor_line("cortex-a55").contains("qemu uses cortex-a72"));
        assert!(cpu_doctor_line("cortex-a72").contains("guest cpu: cortex-a72"));

        let ssh = bin.join("ssh");
        fs::write(&ssh, b"not a program").unwrap();
        assert!(ssh_exec(&config, "true")
            .unwrap_err()
            .to_string()
            .contains("ssh"));
    }

    #[test]
    fn seed_and_spawn_report_tool_failures() {
        let _reset = Reset;
        let (_root, bin) = install_board("seed");
        fs::write(bin.join("cloud-localds"), b"not a program").unwrap();
        let error = GuestProcess::spawn(&guest(), 1, 2, 3, 4)
            .err()
            .expect("cloud-localds should fail to start");
        assert!(error.to_string().contains("cloud-localds"));
        executable(&bin, "cloud-localds", "#!/bin/sh\nexit 1\n");
        let error = GuestProcess::spawn(&guest(), 1, 2, 3, 4)
            .err()
            .expect("cloud-localds should exit");
        assert!(error.to_string().contains("cloud-localds"));

        executable(
            &bin,
            "cloud-localds",
            "#!/bin/sh\ncp \"$2\" \"$1\"\nexit 0\n",
        );
        fs::write(bin.join("qemu-system-aarch64"), b"not executable").unwrap();
        let error = GuestProcess::spawn(&guest(), 1, 2, 3, 4)
            .err()
            .expect("qemu should fail to start");
        assert!(error.to_string().contains("qemu"));

        fs::remove_file(key_path().with_extension("pub")).unwrap();
        executable(&bin, "qemu-system-aarch64", "#!/bin/sh\nexit 0\n");
        let error = write_seed(1, 2, 3, 4, 1_000_000, 921_600).unwrap_err();
        assert!(error.to_string().contains("pub"));

        let meta = board_cache().join("meta-data");
        let _ = fs::remove_file(&meta);
        fs::create_dir_all(&meta).unwrap();
        fs::write(key_path().with_extension("pub"), b"ssh-ed25519 test\n").unwrap();
        assert!(write_seed(1, 2, 3, 4, 1_000_000, 921_600).is_err());

        let blocked = temp("key-parent");
        let file = blocked.join("file");
        fs::write(&file, b"x").unwrap();
        set_board_root_for_test(Some(file.join("child")));
        assert!(ensure_key().is_err());

        let root = temp("keygen-status");
        set_board_root_for_test(Some(root.clone()));
        let bin = root.join("bin");
        fs::create_dir_all(&bin).unwrap();
        fs::write(bin.join("ssh-keygen"), b"not a program").unwrap();
        set_path_override_for_test(Some(bin.clone().into()));
        assert!(ensure_key().unwrap_err().to_string().contains("ssh-keygen"));
        executable(&bin, "ssh-keygen", "#!/bin/sh\nexit 3\n");
        assert!(ensure_key().unwrap_err().to_string().contains("ssh-keygen"));
        assert!(write_seed(1, 2, 3, 4, 1_000_000, 921_600)
            .unwrap_err()
            .to_string()
            .contains("ssh-keygen"));

        let root = temp("write-seed");
        let bin = root.join("bin");
        fs::create_dir_all(&bin).unwrap();
        executable(
            &bin,
            "ssh-keygen",
            "#!/bin/sh\nwhile [ \"$1\" != \"-f\" ] && [ $# -gt 0 ]; do shift; done\nshift\ntouch \"$1\"\necho key > \"$1.pub\"\nexit 0\n",
        );
        executable(&bin, "cloud-localds", "#!/bin/sh\nexit 0\n");
        executable(&bin, "qemu-system-aarch64", "#!/bin/sh\nexit 0\n");
        executable(&bin, "ssh", "#!/bin/sh\nexit 0\n");
        executable(
            &bin,
            "qemu-img",
            "#!/bin/sh\nif [ \"$1\" = \"info\" ]; then echo '{\"virtual-size\": 17179869184}'; exit 0; fi\nexit 0\n",
        );
        set_path_override_for_test(Some(bin.into()));
        set_board_root_for_test(Some(root.clone()));
        fs::create_dir_all(board_cache().join("user-data")).unwrap();
        assert!(write_seed(1, 2, 3, 4, 1_000_000, 921_600).is_err());
        let _ = fs::remove_dir(board_cache().join("user-data"));
        skip_tool_once("cloud-localds");
        assert!(write_seed(1, 2, 3, 4, 1_000_000, 921_600)
            .unwrap_err()
            .to_string()
            .contains("cloud-localds"));

        let blocked = temp("seed-parent");
        let file = blocked.join("file");
        fs::write(&file, b"x").unwrap();
        set_board_root_for_test(Some(file.join("child")));
        assert!(write_seed(1, 2, 3, 4, 1_000_000, 921_600).is_err());

        set_board_root_for_test(Some(root.clone()));
        set_firmware_override_for_test(Some(plain(&root, "AAVMF_CODE.fd")));
        fs::write(root.join("jammy-server-cloudimg-arm64.img"), b"img").unwrap();
        skip_tool_once("qemu-system-aarch64");
        assert!(tool("qemu-system-aarch64").is_err(), "tool skip failed");
        skip_tool_once("qemu-system-aarch64");
        let skipped = GuestProcess::spawn(&guest(), 1, 2, 3, 4)
            .err()
            .expect("qemu skip");
        assert!(
            skipped.to_string().contains("qemu-system-aarch64"),
            "{skipped}"
        );

        set_path_override_for_test(Some(root.join("missing-bin").into()));
        let _ = fs::remove_file(key_path());
        let _ = fs::remove_file(key_path().with_extension("pub"));
        assert!(ensure_key().unwrap_err().to_string().contains("missing"));
        assert!(ssh_exec(&guest(), "true").is_err());
        assert!(cpu_doctor_line("cortex-a55").contains("qemu-system-aarch64 missing"));
    }

    #[test]
    fn guest_console_logs_in_and_reports_launch_failures() {
        let _reset = Reset;
        let (root, bin) = install_board("console");
        let config = guest();
        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nif [ \"$1\" = \"-cpu\" ]; then echo cortex-a72; exit 0; fi\necho 'login:'\nread user\necho \"got:$user\"\nsleep 2\n",
        );
        let mut process = GuestProcess::spawn(&config, 8774, 8775, 8784, 8794).unwrap();
        wait_serial(&process, "login:");
        process.poll_console();
        wait_serial(&process, "got:ubuntu");
        process.poll_console();
        process.stop();

        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nif [ \"$1\" = \"-cpu\" ]; then echo cortex-a72; exit 0; fi\nprintf '\\033[32mlogin:\\033[0m\\n'\nread user\necho \"got:$user\"\nsleep 2\n",
        );
        let mut coloured = GuestProcess::spawn(&config, 8784, 8785, 8789, 8795).unwrap();
        wait_serial(&coloured, "login:");
        assert!(
            coloured.serial_tail().contains("\u{1b}[32mlogin:"),
            "raw serial {}",
            coloured.serial_tail()
        );
        assert!(
            coloured.serial_plain().contains("login:"),
            "plain serial {}",
            coloured.serial_plain()
        );
        coloured.poll_console();
        wait_serial(&coloured, "got:ubuntu");
        coloured.stop();

        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nif [ \"$1\" = \"-cpu\" ]; then echo cortex-a72; exit 0; fi\necho 'login:'\nread user\necho 'Password:'\nread pass\necho ready\nsleep 0.2\necho 'login:'\nsleep 2\n",
        );
        let mut process = GuestProcess::spawn(&config, 8776, 8777, 8785, 8796).unwrap();
        for _ in 0..12 {
            thread::sleep(std::time::Duration::from_millis(50));
            process.poll_console();
        }
        process.stop();

        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nif [ \"$1\" = \"-cpu\" ]; then echo cortex-a72; exit 0; fi\nexit 0\n",
        );
        let mut dead = GuestProcess::spawn(&config, 8778, 8779, 8786, 8797).unwrap();
        thread::sleep(std::time::Duration::from_millis(80));
        assert!(dead.write_serial("x\n").is_err());

        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nif [ \"$1\" = \"-cpu\" ]; then echo cortex-a72; exit 0; fi\necho 'login:'\nexit 0\n",
        );
        let mut closed_login = GuestProcess::spawn(&config, 8780, 8781, 8787, 8798).unwrap();
        wait_serial(&closed_login, "login:");
        closed_login.poll_console();
        closed_login.stop();

        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nif [ \"$1\" = \"-cpu\" ]; then echo cortex-a72; exit 0; fi\necho 'Password:'\nexit 0\n",
        );
        let mut closed_password = GuestProcess::spawn(&config, 8782, 8783, 8788, 8799).unwrap();
        closed_password.login = ConsoleLogin::WaitPassword;
        wait_serial(&closed_password, "Password:");
        closed_password.poll_console();
        closed_password.stop();

        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nif [ \"$1\" = \"-cpu\" ]; then echo cortex-a72; chmod -x \"$0\"; exit 0; fi\nsleep 2\n",
        );
        let error = GuestProcess::spawn(&config, 1, 2, 3, 4)
            .err()
            .expect("qemu should fail to start")
            .to_string();
        assert!(error.contains("qemu-system-aarch64"), "{error}");
        let _ = root;
    }

    #[test]
    fn guest_disk_grows_only_when_the_cloud_image_is_small() {
        let _reset = Reset;
        let (root, bin) = install_board("disk");
        let image = root.join("jammy-server-cloudimg-arm64.img");
        ensure_guest_disk(&image).unwrap();
        assert!(bin.join("resized").is_file());

        fs::remove_file(bin.join("resized")).unwrap();
        executable(
            &bin,
            "qemu-img",
            "#!/bin/sh\nif [ \"$1\" = \"info\" ]; then echo '{\"virtual-size\": 17179869184}'; exit 0; fi\necho should-not-resize >&2\nexit 1\n",
        );
        ensure_guest_disk(&image).unwrap();
        assert!(!bin.join("resized").is_file());

        executable(&bin, "qemu-img", "#!/bin/sh\nexit 1\n");
        assert!(ensure_guest_disk(&image)
            .unwrap_err()
            .to_string()
            .contains("qemu-img info"));

        executable(
            &bin,
            "qemu-img",
            "#!/bin/sh\necho 'Failed to get shared \"write\" lock' >&2\nexit 1\n",
        );
        let locked = ensure_guest_disk(&image).unwrap_err().to_string();
        assert!(locked.contains("qemu-img info"), "{locked}");
        assert!(locked.contains("write"), "{locked}");

        executable(
            &bin,
            "qemu-img",
            "#!/bin/sh\nif [ \"$1\" = \"info\" ]; then echo '{\"format\": \"qcow2\"}'; exit 0; fi\nexit 1\n",
        );
        assert!(ensure_guest_disk(&image)
            .unwrap_err()
            .to_string()
            .contains("virtual size"));

        executable(
            &bin,
            "qemu-img",
            "#!/bin/sh\nif [ \"$1\" = \"info\" ]; then echo '{\"virtual-size\": 2361393152}'; exit 0; fi\nexit 1\n",
        );
        assert!(ensure_guest_disk(&image)
            .unwrap_err()
            .to_string()
            .contains("qemu-img resize"));

        executable(
            &bin,
            "qemu-img",
            "#!/bin/sh\nif [ \"$1\" = \"info\" ]; then echo '{\"virtual-size\": 2361393152}'; chmod -x \"$0\"; exit 0; fi\nexit 1\n",
        );
        assert!(ensure_guest_disk(&image)
            .unwrap_err()
            .to_string()
            .contains("qemu-img"));

        fs::write(bin.join("qemu-img"), b"not a program").unwrap();
        assert!(ensure_guest_disk(&image)
            .unwrap_err()
            .to_string()
            .contains("qemu-img"));

        set_path_override_for_test(Some(root.join("missing-bin").into()));
        assert!(ensure_guest_disk(&image)
            .unwrap_err()
            .to_string()
            .contains("missing"));
        assert!(guest_disk_bytes(&image)
            .unwrap_err()
            .to_string()
            .contains("missing"));

        let (_overlay_root, overlay_bin) = install_board("overlay");
        let overlay = overlay_path();
        fs::create_dir_all(&overlay).unwrap();
        assert!(create_overlay(&image_path(), &overlay).is_err());
        fs::remove_dir(&overlay).unwrap();
        fs::write(&overlay, b"old").unwrap();
        create_overlay(&image_path(), &overlay).unwrap();
        assert!(overlay.is_file());
        executable(&overlay_bin, "qemu-img", "#!/bin/sh\nexit 1\n");
        assert!(create_overlay(&image_path(), &overlay)
            .unwrap_err()
            .to_string()
            .contains("qemu-img create"));
        fs::write(overlay_bin.join("qemu-img"), b"not a program").unwrap();
        assert!(create_overlay(&image_path(), &overlay)
            .unwrap_err()
            .to_string()
            .contains("qemu-img"));
        set_path_override_for_test(Some(overlay_bin.join("missing").into()));
        assert!(create_overlay(&image_path(), &overlay)
            .unwrap_err()
            .to_string()
            .contains("missing"));
    }

    #[test]
    fn start_reclaims_a_stale_guest_that_holds_the_image() {
        let _reset = Reset;
        let (root, bin) = install_board("stale");
        let image = root.join("jammy-server-cloudimg-arm64.img");
        set_proc_root_for_test(Some(root.join("missing-proc")));
        reclaim_stale_guest();

        let proc = root.join("proc");
        fs::create_dir_all(proc.join("self")).unwrap();
        fs::create_dir_all(proc.join("12")).unwrap();
        fs::create_dir_all(proc.join("13")).unwrap();
        fs::write(proc.join("13").join("cmdline"), b"").unwrap();
        fs::create_dir_all(proc.join("14")).unwrap();
        fs::write(
            proc.join("14").join("cmdline"),
            b"qemu-system-aarch64\0other.img\0",
        )
        .unwrap();
        fs::create_dir_all(proc.join("15")).unwrap();
        fs::write(proc.join("15").join("cmdline"), b"bash\0").unwrap();
        set_proc_root_for_test(Some(proc));
        reclaim_stale_guest();
        set_proc_root_for_test(None);

        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nif [ \"$1\" = \"-cpu\" ]; then echo cortex-a72; exit 0; fi\nsleep 30\n",
        );
        let overlay = overlay_path();
        let mut polite = Command::new(bin.join("qemu-system-aarch64"))
            .arg(format!("file={}", overlay.display()))
            .spawn()
            .unwrap();
        thread::sleep(std::time::Duration::from_millis(50));
        reclaim_stale_guest();
        assert!(wait_child(&mut polite));

        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nif [ \"$1\" = \"-cpu\" ]; then echo cortex-a72; exit 0; fi\ntrap '' TERM\nsleep 30\n",
        );
        let mut stubborn = Command::new(bin.join("qemu-system-aarch64"))
            .arg(format!("file={}", overlay.display()))
            .spawn()
            .unwrap();
        thread::sleep(std::time::Duration::from_millis(50));
        reclaim_stale_guest();
        assert!(wait_child(&mut stubborn));

        let mut leftover = Command::new(bin.join("qemu-system-aarch64"))
            .arg(format!("file={}", overlay.display()))
            .spawn()
            .unwrap();
        thread::sleep(std::time::Duration::from_millis(50));
        set_kill_bin_for_test(Some(root.join("missing-kill")));
        stop_pid(leftover.id());
        set_kill_bin_for_test(None);
        let _ = leftover.kill();
        let _ = leftover.wait();

        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nif [ \"$1\" = \"-cpu\" ]; then echo cortex-a72; exit 0; fi\necho stdout-line\necho 'Ubuntu login:' >&2\nsleep 2\n",
        );
        let mut other = Command::new(bin.join("qemu-system-aarch64"))
            .arg(format!("file={}", image.display()))
            .spawn()
            .unwrap();
        thread::sleep(std::time::Duration::from_millis(50));
        reclaim_stale_guest();
        assert!(!wait_child(&mut other));
        let _ = other.kill();
        let _ = other.wait();

        let mut live_owner = Command::new("sleep").arg("30").spawn().unwrap();
        let live_overlay = board_cache().join(format!("guest-{}.qcow2", live_owner.id()));
        let mut live_guest = Command::new(bin.join("qemu-system-aarch64"))
            .arg(format!("file={}", live_overlay.display()))
            .spawn()
            .unwrap();
        thread::sleep(std::time::Duration::from_millis(50));
        reclaim_stale_guest();
        assert!(!wait_child(&mut live_guest));
        let _ = live_guest.kill();
        let _ = live_guest.wait();
        let _ = live_owner.kill();
        let _ = live_owner.wait();

        let mut dead_owner = Command::new("sleep").arg("30").spawn().unwrap();
        let dead_pid = dead_owner.id();
        let _ = dead_owner.kill();
        let _ = dead_owner.wait();
        let dead_overlay = board_cache().join(format!("guest-{dead_pid}.qcow2"));
        let mut orphan = Command::new(bin.join("qemu-system-aarch64"))
            .arg(format!("file={}", dead_overlay.display()))
            .spawn()
            .unwrap();
        thread::sleep(std::time::Duration::from_millis(50));
        reclaim_stale_guest();
        assert!(wait_child(&mut orphan));

        assert!(overlay_owner("qemu guest-").is_none());
        assert!(overlay_owner("qemu guest-12.img").is_none());
        assert_eq!(overlay_owner("file=guest-42.qcow2"), Some(42));

        let mut stale = Command::new(bin.join("qemu-system-aarch64"))
            .arg(format!("file={}", overlay.display()))
            .spawn()
            .unwrap();
        thread::sleep(std::time::Duration::from_millis(50));
        let mut process = GuestProcess::spawn(&guest(), 8772, 8773, 8774, 8775).unwrap();
        assert!(wait_child(&mut stale));
        process.stop();

        let mut zombie = Command::new("sleep").arg("30").spawn().unwrap();
        let _ = zombie.kill();
        let mut waited = false;
        for _ in 0..20 {
            if waited && !pid_alive(zombie.id()) {
                break;
            }
            waited = true;
            thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(!pid_alive(zombie.id()));
        let _ = zombie.wait();
        assert!(!pid_alive(zombie.id()));
        assert!(!pid_alive(u32::MAX));

        let mut still_running = Command::new("sleep").arg("30").spawn().unwrap();
        assert!(!wait_child(&mut still_running));
        let _ = still_running.kill();
        let _ = still_running.wait();
    }

    fn wait_child(child: &mut std::process::Child) -> bool {
        for _ in 0..50 {
            if child.try_wait().unwrap().is_some() {
                return true;
            }
            thread::sleep(std::time::Duration::from_millis(20));
        }
        false
    }
}
