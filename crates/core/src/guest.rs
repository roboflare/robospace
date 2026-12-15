//! QEMU `virt` guest that stands in for the RDK X5 Ubuntu userspace.
//!
//! The guest is not the vendor 6.1.83 image. It is an aarch64 Ubuntu 22.04
//! cloud image. Programs see `can0`–`can3` and `/dev/ttyUSB0` because the
//! cloud-init script inside the image bridges them to the host.

use std::fs;
use std::io::{BufRead, BufReader};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::{Arc, Mutex};
use std::thread;

use crate::error::{Error, Result};
use crate::model::GuestConfig;

const IMAGE_URL: &str =
    "https://cloud-images.ubuntu.com/jammy/current/jammy-server-cloudimg-arm64.img";

pub fn board_cache() -> PathBuf {
    let home = std::env::var_os("HOME")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("."));
    home.join(".cache/robospace/board")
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
    vec![
        "qemu-system-aarch64".into(),
        "-machine".into(),
        "virt".into(),
        "-accel".into(),
        request.accel.into(),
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
        "-display".into(),
        "none".into(),
        "-serial".into(),
        "stdio".into(),
        "-monitor".into(),
        "none".into(),
    ]
}

pub fn firmware_path() -> Option<PathBuf> {
    [
        "/usr/share/AAVMF/AAVMF_CODE.fd",
        "/usr/share/qemu-efi-aarch64/QEMU_EFI.fd",
        "/usr/share/AAVMF/AAVMF_CODE.ms.fd",
    ]
    .into_iter()
    .map(PathBuf::from)
    .find(|path| path.is_file())
}

pub fn missing_tools() -> Vec<String> {
    let mut missing = Vec::new();
    for (bin, package) in [
        ("qemu-system-aarch64", "qemu-system-arm"),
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
    std::env::var_os("PATH").and_then(|paths| {
        std::env::split_paths(&paths).find_map(|dir| {
            let candidate = dir.join(name);
            candidate.is_file().then_some(candidate)
        })
    })
}

pub fn fetch_image() -> Result<PathBuf> {
    let destination = image_path();
    if let Some(parent) = destination.parent() {
        fs::create_dir_all(parent).map_err(|error| Error::io(parent, error))?;
    }
    if destination.is_file() {
        return Ok(destination);
    }
    let response = ureq::get(IMAGE_URL)
        .call()
        .map_err(|error| Error::Board(format!("download {IMAGE_URL}: {error}")))?;
    let temporary = destination.with_extension("img.partial");
    let mut file = fs::File::create(&temporary).map_err(|error| Error::io(&temporary, error))?;
    std::io::copy(&mut response.into_reader(), &mut file)
        .map_err(|error| Error::io(&temporary, error))?;
    fs::rename(&temporary, &destination).map_err(|error| Error::io(&destination, error))?;
    Ok(destination)
}

pub struct GuestProcess {
    child: Child,
    pub serial: Arc<Mutex<String>>,
    pub ssh: String,
}

impl GuestProcess {
    pub fn spawn(guest: &GuestConfig, can_port: u16, imu_port: u16) -> Result<Self> {
        let missing = missing_tools();
        if !missing.is_empty() {
            return Err(Error::Board(format!(
                "simulation board is missing: {}",
                missing.join(", ")
            )));
        }
        let image = image_path();
        let firmware = firmware_path().expect("checked");
        let seed = write_seed(can_port, imu_port)?;
        let accel = if Path::new("/dev/kvm").exists() {
            "kvm:tcg"
        } else {
            "tcg"
        };
        let argv = qemu_argv(&QemuRequest {
            guest,
            image: &image,
            firmware: &firmware,
            seed: &seed,
            accel,
        });
        let mut command = Command::new(&argv[0]);
        command
            .args(&argv[1..])
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        let mut child = command.spawn().map_err(|error| {
            Error::Board(format!("failed to start qemu-system-aarch64: {error}"))
        })?;
        let serial = Arc::new(Mutex::new(String::new()));
        if let Some(stdout) = child.stdout.take() {
            let buffer = Arc::clone(&serial);
            thread::spawn(move || {
                let reader = BufReader::new(stdout);
                for line in reader.lines().map_while(std::result::Result::ok) {
                    push_serial(&buffer, &line);
                }
            });
        }
        if let Some(stderr) = child.stderr.take() {
            let buffer = Arc::clone(&serial);
            thread::spawn(move || {
                let reader = BufReader::new(stderr);
                for line in reader.lines().map_while(std::result::Result::ok) {
                    push_serial(&buffer, &line);
                }
            });
        }
        Ok(Self {
            child,
            serial,
            ssh: format!("ubuntu@127.0.0.1:{}", guest.ssh_port),
        })
    }

    pub fn running(&mut self) -> bool {
        matches!(self.child.try_wait(), Ok(None))
    }

    pub fn serial_tail(&self) -> String {
        self.serial.lock().expect("serial").clone()
    }

    pub fn stop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl Drop for GuestProcess {
    fn drop(&mut self) {
        self.stop();
    }
}

fn push_serial(buffer: &Mutex<String>, line: &str) {
    let mut text = buffer.lock().expect("serial");
    text.push_str(line);
    text.push('\n');
    if text.len() > 6000 {
        let drain = text.len() - 4000;
        text.drain(..drain);
    }
}

fn write_seed(can_port: u16, imu_port: u16) -> Result<PathBuf> {
    let directory = board_cache();
    fs::create_dir_all(&directory).map_err(|error| Error::io(&directory, error))?;
    ensure_key()?;
    let public = fs::read_to_string(key_path().with_extension("pub"))
        .map_err(|error| Error::io(&key_path().with_extension("pub"), error))?;
    let user_data = directory.join("user-data");
    let meta_data = directory.join("meta-data");
    let seed = directory.join("seed.img");
    fs::write(&meta_data, "instance-id: rdk-x5\nlocal-hostname: rdk-x5\n")
        .map_err(|error| Error::io(&meta_data, error))?;
    let script = include_str!("../../../configs/guest/bootstrap.sh");
    let relay = include_str!("../../../configs/guest/can_relay.py");
    let user = format!(
        "#cloud-config\nhostname: rdk-x5\nssh_pwauth: true\nusers:\n  - name: ubuntu\n    sudo: ALL=(ALL) NOPASSWD:ALL\n    shell: /bin/bash\n    lock_passwd: false\n    plain_text_passwd: ubuntu\n    ssh_authorized_keys:\n      - {public}\nwrite_files:\n  - path: /var/lib/robospace/bootstrap.sh\n    permissions: \"0755\"\n    encoding: b64\n    content: {script_b64}\n  - path: /var/lib/robospace/can_relay.py\n    permissions: \"0644\"\n    encoding: b64\n    content: {relay_b64}\nruncmd:\n  - [bash, /var/lib/robospace/bootstrap.sh, \"10.0.2.2\", \"{can_port}\", \"{imu_port}\"]\n",
        public = public.trim(),
        script_b64 = base64(script.as_bytes()),
        relay_b64 = base64(relay.as_bytes()),
        can_port = can_port,
        imu_port = imu_port,
    );
    fs::write(&user_data, user).map_err(|error| Error::io(&user_data, error))?;
    let status = Command::new("cloud-localds")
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
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent).map_err(|error| Error::io(parent, error))?;
    }
    let status = Command::new("ssh-keygen")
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

pub fn ssh_exec(guest: &GuestConfig, command: &str) -> Result<()> {
    let status = Command::new("ssh")
        .args(["-f", "-i"])
        .arg(key_path())
        .args(["-p"])
        .arg(guest.ssh_port.to_string())
        .args([
            "-o",
            "StrictHostKeyChecking=no",
            "-o",
            "UserKnownHostsFile=/dev/null",
            "ubuntu@127.0.0.1",
            command,
        ])
        .status()
        .map_err(|error| Error::Board(format!("ssh: {error}")))?;
    if status.success() {
        Ok(())
    } else {
        Err(Error::Board(format!("ssh exited with {status}")))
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
    }
}
