use std::cell::Cell;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::Duration;

use clap::{Parser, Subcommand};
use robospace_core::guest;
use robospace_core::model::load_system;
use robospace_core::Engine;

#[derive(Parser)]
#[command(
    name = "robospace",
    about = "RDK X5 circuit simulation and ROBOTO ORIGIN motion"
)]
struct Cli {
    /// System YAML. Defaults to configs/default.yaml.
    #[arg(long, global = true)]
    config: Option<PathBuf>,
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Step the co-simulation for a fixed duration and print a JSON summary.
    Run {
        #[arg(long, default_value_t = 2.0)]
        duration: f64,
    },
    /// Serve the web UI and the snapshot stream.
    Serve {
        /// Listen address. The CLI stays on loopback; the container passes 0.0.0.0.
        #[arg(long, default_value = "127.0.0.1")]
        host: String,
        #[arg(long, default_value_t = 8770)]
        port: u16,
        #[arg(long)]
        web_dir: Option<PathBuf>,
        /// Bridge listen address. Defaults to loopback so LAN hosts cannot inject CAN or joy frames.
        #[arg(long, default_value = "127.0.0.1")]
        bridge_host: String,
        #[arg(long)]
        can_port: Option<u16>,
        #[arg(long)]
        imu_port: Option<u16>,
        #[arg(long)]
        joy_port: Option<u16>,
        #[arg(long)]
        depth_port: Option<u16>,
    },
    /// Report assets, ngspice, MuJoCo and the QEMU guest.
    Doctor,
    /// Print the elaborated SPICE deck.
    Elaborate,
    /// Download the pinned ROBOTO ORIGIN description.
    Assets {
        #[command(subcommand)]
        action: AssetAction,
    },
    /// Simulated RDK X5 Ubuntu.
    Board {
        #[command(subcommand)]
        action: BoardAction,
    },
}

#[derive(Subcommand)]
enum AssetAction {
    /// Fetch rpo_description at the pinned commit.
    Fetch {
        /// `roboto-origin` or `boards`.
        name: String,
    },
}

#[derive(Subcommand)]
enum BoardAction {
    /// Download the aarch64 Ubuntu 22.04 cloud image.
    Fetch,
    /// Boot the guest and keep the plant ticking until interrupted.
    Up,
    /// Run a command over SSH on the guest, for example the motion program.
    Exec { command: Vec<String> },
}

#[cfg(not(test))]
fn main() -> anyhow::Result<()> {
    init_tracing();
    execute(Cli::parse())
}

#[allow(clippy::question_mark)]
fn open_engine(config: &std::path::Path, listen: bool) -> anyhow::Result<Engine> {
    let system = match load_system(config) {
        Ok(system) => system,
        Err(error) => return Err(error.into()),
    };
    match Engine::open(system, listen) {
        Ok(engine) => Ok(engine),
        Err(error) => Err(error.into()),
    }
}

#[allow(clippy::question_mark)]
fn execute(cli: Cli) -> anyhow::Result<()> {
    let config = cli.config.unwrap_or_else(default_config);
    match cli.command {
        Command::Run { duration } => {
            let mut engine = match open_engine(&config, false) {
                Ok(engine) => engine,
                Err(error) => return Err(error),
            };
            for _ in 0..step_count(duration, engine.rate_hz()) {
                engine.tick();
            }
            println!(
                "{}",
                serde_json::to_string_pretty(&engine.snapshot()).unwrap_or_default()
            );
        }
        Command::Serve {
            host,
            port,
            web_dir,
            bridge_host,
            can_port,
            imu_port,
            joy_port,
            depth_port,
        } => {
            let web_dir = web_dir.unwrap_or_else(default_web);
            let runtime = tokio::runtime::Runtime::new().expect("tokio runtime");
            match runtime.block_on(robospace_server::serve_with(
                config,
                &host,
                port,
                web_dir,
                robospace_server::ServeNet {
                    bridge_host,
                    can_port,
                    imu_port,
                    joy_port,
                    depth_port,
                },
            )) {
                Ok(()) => {}
                Err(error) => return Err(error),
            }
        }
        Command::Doctor => {
            let engine = match open_engine(&config, false) {
                Ok(engine) => engine,
                Err(error) => return Err(error),
            };
            for line in engine.doctor_lines() {
                println!("{line}");
            }
        }
        Command::Elaborate => {
            let engine = match open_engine(&config, false) {
                Ok(engine) => engine,
                Err(error) => return Err(error),
            };
            println!("{}", engine.deck());
        }
        Command::Assets { action } => match action {
            AssetAction::Fetch { name } => {
                if name == "boards" {
                    if let Err(error) = robospace_core::assets::fetch_boards() {
                        return Err(error.into());
                    }
                    println!(
                        "cached {}",
                        robospace_core::assets::board_cache_dir().display()
                    );
                    return Ok(());
                }
                if name != "roboto-origin" {
                    anyhow::bail!("unknown asset set `{name}` (expected roboto-origin or boards)");
                }
                if let Err(error) = robospace_core::assets::fetch() {
                    return Err(error.into());
                }
                if let Err(error) = robospace_core::assets::verify_present() {
                    return Err(error.into());
                }
                println!("cached {}", robospace_core::assets::cache_dir().display());
            }
        },
        Command::Board { action } => match action {
            BoardAction::Fetch => {
                let path = match guest::fetch_image() {
                    Ok(path) => path,
                    Err(error) => return Err(error.into()),
                };
                println!("{}", path.display());
            }
            BoardAction::Up => {
                let mut engine = match open_engine(&config, true) {
                    Ok(engine) => engine,
                    Err(error) => return Err(error),
                };
                if let Err(error) = engine.board_up() {
                    return Err(error.into());
                }
                let snap = engine.snapshot();
                println!(
                    "ssh -i {} -p {} {}",
                    guest_key(),
                    ssh_port(&snap.ssh),
                    snap.ssh
                );
                let period = Duration::from_secs_f64(1.0 / f64::from(engine.rate_hz().max(1)));
                let mut step = 0;
                loop {
                    engine.tick();
                    if board_should_stop(&mut step) {
                        break;
                    }
                    thread::sleep(period);
                }
            }
            BoardAction::Exec { command } => {
                if command.is_empty() {
                    anyhow::bail!("board exec needs a command");
                }
                let system = match load_system(&config) {
                    Ok(system) => system,
                    Err(error) => return Err(error.into()),
                };
                let guest_cfg = match system.boards.iter().find_map(|board| board.guest.clone()) {
                    Some(guest) => guest,
                    None => anyhow::bail!("the system has no guest board"),
                };
                if let Err(error) = guest::ssh_exec(&guest_cfg, &shell_join(&command)) {
                    return Err(error.into());
                }
            }
        },
    }
    Ok(())
}

fn step_count(duration: f64, rate: u32) -> u32 {
    let steps = (duration * f64::from(rate)).round() as u32;
    steps.max(1)
}

thread_local! {
    static BOARD_STEPS: Cell<u32> = const { Cell::new(0) };
}

#[cfg(test)]
fn set_board_steps_for_test(steps: u32) {
    BOARD_STEPS.with(|slot| slot.set(steps));
}

fn board_should_stop(step: &mut u32) -> bool {
    let limit = BOARD_STEPS.with(|slot| slot.get());
    if limit == 0 {
        return false;
    }
    *step += 1;
    *step >= limit
}

fn filter_from(value: Option<&str>) -> String {
    match value {
        Some(value) if !value.is_empty() => value.to_string(),
        _ => "robospace=info".into(),
    }
}

fn init_tracing() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        let _ = tracing_subscriber::fmt()
            .with_env_filter(tracing_subscriber::EnvFilter::new(filter_from(
                std::env::var("RUST_LOG").ok().as_deref(),
            )))
            .try_init();
    });
}

fn first_ready(candidates: &[PathBuf], ready: impl Fn(&Path) -> bool) -> PathBuf {
    candidates
        .iter()
        .find(|path| ready(path))
        .cloned()
        .unwrap_or_else(|| candidates.last().cloned().unwrap_or_default())
}

fn exe_dir() -> Option<PathBuf> {
    std::env::current_exe()
        .ok()
        .and_then(|path| path.parent().map(Path::to_path_buf))
}

fn resource_candidates(relative: &str) -> Vec<PathBuf> {
    let mut candidates = Vec::new();
    candidates.extend(exe_dir().map(|dir| dir.join(relative)));
    candidates.push(PathBuf::from(relative));
    candidates.push(
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../..")
            .join(relative),
    );
    candidates
}

fn default_config() -> PathBuf {
    first_ready(&resource_candidates("configs/default.yaml"), |path| {
        path.is_file()
    })
}

fn default_web() -> PathBuf {
    first_ready(&resource_candidates("web/dist"), |path| path.is_dir())
}

fn shell_join(args: &[String]) -> String {
    args.iter()
        .map(|arg| shell_quote(arg))
        .collect::<Vec<_>>()
        .join(" ")
}

fn shell_quote(arg: &str) -> String {
    if arg.is_empty() {
        return "''".into();
    }
    if arg
        .chars()
        .all(|ch| ch.is_ascii_alphanumeric() || "-_./:@%+,".contains(ch))
    {
        return arg.to_string();
    }
    format!("'{}'", arg.replace('\'', "'\\''"))
}

fn ssh_port(ssh: &str) -> &str {
    ssh.split(':').next_back().unwrap_or("2222")
}

fn guest_key() -> String {
    guest::key_path().display().to_string()
}

#[cfg(test)]
mod tests {
    use super::*;
    use robospace_core::joints::JOINT_NAMES;
    use std::io::Write;

    struct Reset;
    impl Drop for Reset {
        fn drop(&mut self) {
            set_board_steps_for_test(0);
            guest::set_board_root_for_test(None);
            guest::set_path_override_for_test(None);
            guest::set_firmware_override_for_test(None);
            guest::set_image_url_for_test(None);
            robospace_core::assets::set_cache_root_for_test(None);
            robospace_core::assets::set_asset_base_for_test(None);
            robospace_core::assets::set_pins_for_test(None);
            robospace_core::assets::set_board_cache_root_for_test(None);
            robospace_core::assets::set_board_pins_for_test(None);
            robospace_server::reset_stops_for_test();
        }
    }

    fn temp(name: &str) -> PathBuf {
        let path = std::env::temp_dir().join(format!(
            "robospace-app-{name}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&path).unwrap();
        path
    }

    fn executable(dir: &Path, name: &str, body: &str) {
        let path = dir.join(name);
        std::fs::write(&path, body).unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mut permissions = std::fs::metadata(&path).unwrap().permissions();
            permissions.set_mode(0o755);
            std::fs::set_permissions(&path, permissions).unwrap();
        }
    }

    #[test]
    fn helpers_cover_both_branches() {
        assert_eq!(step_count(0.0, 250), 1);
        assert_eq!(step_count(1.0, 250), 250);
        assert_eq!(filter_from(Some("debug")), "debug");
        assert_eq!(filter_from(Some("")), "robospace=info");
        assert_eq!(filter_from(None), "robospace=info");
        assert_eq!(ssh_port("ubuntu@127.0.0.1:2222"), "2222");
        assert_eq!(ssh_port("nocolon"), "nocolon");
        let mut step = 0;
        assert!(!board_should_stop(&mut step));
        set_board_steps_for_test(2);
        assert!(!board_should_stop(&mut step));
        assert!(board_should_stop(&mut step));
        set_board_steps_for_test(0);
        let file = temp("ready").join("here.yaml");
        std::fs::write(&file, b"x").unwrap();
        let ready = |path: &Path| path.is_file();
        let chosen = first_ready(&[file.clone(), PathBuf::from("fallback")], ready);
        assert_eq!(chosen, file);
        let missing = first_ready(
            &[
                PathBuf::from("no-such-config.yaml"),
                PathBuf::from("fallback"),
            ],
            ready,
        );
        assert_eq!(missing, PathBuf::from("fallback"));
        assert_eq!(first_ready(&[], ready), PathBuf::new());
        assert_eq!(shell_join(&["true".into()]), "true");
        assert_eq!(shell_join(&["".into()]), "''");
        assert_eq!(
            shell_join(&["./tools/start robot.sh".into()]),
            "'./tools/start robot.sh'"
        );
        assert_eq!(shell_quote("it's"), "'it'\\''s'");
        let _ = default_config();
        let _ = default_web();
        assert!(exe_dir().is_some());
        assert!(resource_candidates("configs/default.yaml").len() >= 3);
        let _ = guest_key();
        init_tracing();
        init_tracing();
    }

    #[test]
    fn commands_run_doctor_elaborate_and_a_short_simulation() {
        init_tracing();
        execute(Cli::parse_from(["robospace", "doctor"])).unwrap();
        execute(Cli::parse_from(["robospace", "elaborate"])).unwrap();
        execute(Cli::parse_from(["robospace", "run", "--duration", "0"])).unwrap();
        execute(Cli::parse_from(["robospace", "run", "--duration", "0.01"])).unwrap();
        let error = execute(Cli::parse_from([
            "robospace",
            "--config",
            "/no/such.yaml",
            "doctor",
        ]))
        .unwrap_err();
        assert!(error.to_string().contains("no/such"));
        assert!(execute(Cli::parse_from([
            "robospace",
            "--config",
            "/no/such.yaml",
            "elaborate",
        ]))
        .is_err());
        assert!(execute(Cli::parse_from([
            "robospace",
            "--config",
            "/no/such.yaml",
            "run",
            "--duration",
            "0",
        ]))
        .is_err());
        assert!(execute(Cli::parse_from([
            "robospace",
            "--config",
            "/no/such.yaml",
            "board",
            "up",
        ]))
        .is_err());
        assert!(execute(Cli::parse_from([
            "robospace",
            "--config",
            "/no/such.yaml",
            "board",
            "exec",
            "true",
        ]))
        .is_err());

        let cache = temp("bad-mjcf");
        let mjcf = cache.join("mjcf/rpo.xml");
        std::fs::create_dir_all(mjcf.parent().unwrap()).unwrap();
        std::fs::write(&mjcf, b"not xml").unwrap();
        robospace_core::assets::set_cache_root_for_test(Some(cache));
        assert!(execute(Cli::parse_from(["robospace", "doctor"])).is_err());
    }

    #[test]
    fn asset_and_board_commands_use_local_stand_ins() {
        let _reset = Reset;
        let error = execute(Cli::parse_from(["robospace", "assets", "fetch", "nope"])).unwrap_err();
        assert!(error.to_string().contains("unknown asset"));

        robospace_core::assets::set_board_cache_root_for_test(Some(temp("boards-miss")));
        robospace_core::assets::set_board_pins_for_test(Some(vec![(
            "rdk_x5.stp".into(),
            "http://127.0.0.1:9/rdk_x5.stp".into(),
            "00".into(),
        )]));
        assert!(execute(Cli::parse_from(["robospace", "assets", "fetch", "boards"])).is_err());
        let boards = temp("boards-ok");
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buffer = [0u8; 512];
            let _ = std::io::Read::read(&mut stream, &mut buffer);
            stream
                .write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 4\r\nConnection: close\r\n\r\nstep")
                .unwrap();
        });
        robospace_core::assets::set_board_cache_root_for_test(Some(boards));
        robospace_core::assets::set_board_pins_for_test(Some(vec![(
            "rdk_x5.stp".into(),
            format!("http://{address}/rdk_x5.stp"),
            "3e64cc41cf8e07b43936d7bc4eaf8bdb8e2abcec1f44c7b915ac0a0c27ebc41a".into(),
        )]));
        execute(Cli::parse_from(["robospace", "assets", "fetch", "boards"])).unwrap();

        robospace_core::assets::set_cache_root_for_test(Some(temp("assets")));
        robospace_core::assets::set_asset_base_for_test(Some("http://127.0.0.1:9".into()));
        robospace_core::assets::set_pins_for_test(Some(vec![(
            "a.txt".into(),
            "8f434346648f6b96df89dda901c5176b10a6d83961dd3c1ac88b59b2dc327aa4".into(),
        )]));
        assert!(execute(Cli::parse_from([
            "robospace",
            "assets",
            "fetch",
            "roboto-origin"
        ]))
        .is_err());

        let root = temp("assets-ok");
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buffer = [0u8; 512];
            let _ = std::io::Read::read(&mut stream, &mut buffer);
            stream
                .write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 2\r\nConnection: close\r\n\r\nhi")
                .unwrap();
        });
        robospace_core::assets::set_cache_root_for_test(Some(root));
        robospace_core::assets::set_asset_base_for_test(Some(format!("http://{address}")));
        execute(Cli::parse_from([
            "robospace",
            "assets",
            "fetch",
            "roboto-origin",
        ]))
        .unwrap();
        robospace_core::assets::fail_verify_once_for_test();
        assert!(execute(Cli::parse_from([
            "robospace",
            "assets",
            "fetch",
            "roboto-origin",
        ]))
        .is_err());

        let board = temp("board");
        guest::set_board_root_for_test(Some(board.clone()));
        std::fs::write(board.join("jammy-server-cloudimg-arm64.img"), b"cached").unwrap();
        execute(Cli::parse_from(["robospace", "board", "fetch"])).unwrap();

        std::fs::remove_file(guest::image_path()).unwrap();
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buffer = [0u8; 256];
            let _ = std::io::Read::read(&mut stream, &mut buffer);
            stream
                .write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 3\r\nConnection: close\r\n\r\nimg")
                .unwrap();
        });
        guest::set_image_url_for_test(Some(format!("http://{address}/jammy.img")));
        execute(Cli::parse_from(["robospace", "board", "fetch"])).unwrap();
        std::fs::remove_file(guest::image_path()).unwrap();
        guest::set_image_url_for_test(Some("http://127.0.0.1:9/missing.img".into()));
        assert!(execute(Cli::parse_from(["robospace", "board", "fetch"])).is_err());

        guest::set_path_override_for_test(Some(board.join("empty").into()));
        assert!(execute(Cli::parse_from(["robospace", "board", "up"])).is_err());

        let bin = board.join("bin");
        std::fs::create_dir_all(&bin).unwrap();
        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\necho Ubuntu >&2\nsleep 2\n",
        );
        executable(
            &bin,
            "qemu-img",
            "#!/bin/sh\nif [ \"$1\" = \"info\" ]; then echo '{\"virtual-size\": 17179869184}'; exit 0; fi\nexit 0\n",
        );
        executable(
            &bin,
            "cloud-localds",
            "#!/bin/sh\ncp \"$2\" \"$1\"\nexit 0\n",
        );
        executable(
            &bin,
            "ssh-keygen",
            "#!/bin/sh\nwhile [ \"$1\" != \"-f\" ] && [ $# -gt 0 ]; do shift; done\nshift\ntouch \"$1\"\necho key > \"$1.pub\"\nexit 0\n",
        );
        executable(&bin, "ssh", "#!/bin/sh\nexit 0\n");
        std::fs::write(board.join("AAVMF_CODE.fd"), b"fw").unwrap();
        guest::set_path_override_for_test(Some(bin.clone().into()));
        guest::set_firmware_override_for_test(Some(board.join("AAVMF_CODE.fd")));
        std::fs::write(guest::image_path(), b"img").unwrap();
        set_board_steps_for_test(2);
        execute(Cli::parse_from(["robospace", "board", "up"])).unwrap();
        execute(Cli::parse_from(["robospace", "board", "exec", "true"])).unwrap();
        executable(&bin, "ssh", "#!/bin/sh\nexit 1\n");

        let error = execute(Cli::parse_from(["robospace", "board", "exec"])).unwrap_err();
        assert!(error.to_string().contains("command"));
        let error = execute(Cli::parse_from(["robospace", "board", "exec", "true"])).unwrap_err();
        assert!(error.to_string().contains("ssh"));

        let bare = temp("bare");
        let groups = [
            (0, 6, "can0"),
            (6, 13, "can1"),
            (13, 18, "can2"),
            (18, 23, "can3"),
        ];
        let mut can = String::from("can:\n");
        for (start, end, name) in groups {
            can.push_str(&format!("  - name: {name}\n    joints:\n"));
            for joint in &JOINT_NAMES[start..end] {
                can.push_str(&format!("      - {joint}\n"));
            }
        }
        let mut motors = String::from("motors:\n  source: test\n  joints:\n");
        for (index, joint) in JOINT_NAMES.iter().enumerate() {
            let can_id = index + 1;
            motors.push_str(&format!(
                "    {joint}: {{ can_id: {can_id}, master_id: {} }}\n",
                can_id + 16
            ));
        }
        std::fs::write(
            bare.join("board.yaml"),
            format!(
                r#"
id: tiny
name: tiny
kind: compute
dimensions_mm: [1.0, 1.0, 1.0]
rails:
  - {{ id: rail, voltage_v: 5.0, max_current_a: 1.0, source: test }}
ports:
  - {{ id: port, kind: power_in, direction: in, rail: rail, max_current_a: 1.0, connector: test, source: test }}
limits: {{ power_idle_w: 1.0, power_peak_w: 2.0, source: test }}
sources: [test]
{can}
"#
            ),
        )
        .unwrap();
        std::fs::write(
            bare.join("motion.yaml"),
            format!(
                r#"
name: robot
model: {{ repo: r, commit: "12345678", mjcf: mjcf/rpo.xml }}
physics_hz: 10
rate_hz: 10
source: builtin
hold: {{ kp: 1.0, kd: 1.0 }}
bridge: {{ can_port: 0, imu_port: 0, joy_port: 0 }}
{motors}
"#
            ),
        )
        .unwrap();
        std::fs::write(
            bare.join("system.yaml"),
            r#"
circuit:
  modules:
    - { id: tiny, file: board.yaml }
  feeds:
    - { module: tiny, port: port, voltage_v: 5.0, source: test }
motion: motion.yaml
"#,
        )
        .unwrap();
        let error = execute(Cli::parse_from([
            "robospace",
            "--config",
            bare.join("system.yaml").to_str().unwrap(),
            "board",
            "exec",
            "true",
        ]))
        .unwrap_err();
        assert!(error.to_string().contains("no guest"));
    }

    #[test]
    fn serve_reports_a_taken_port_and_stops_when_asked() {
        let _reset = Reset;
        robospace_server::reset_stops_for_test();
        let held = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = held.local_addr().unwrap().port().to_string();
        let error = execute(Cli::parse_from(["robospace", "serve", "--port", &port])).unwrap_err();
        assert!(error.to_string().contains("address") || error.to_string().contains("Addr"));
        drop(held);

        thread::spawn(|| {
            thread::sleep(Duration::from_millis(800));
            robospace_server::request_serve_stop_for_test();
        });
        let started = std::time::Instant::now();
        execute(Cli::parse_from(["robospace", "serve", "--port", "0"])).unwrap();
        assert!(started.elapsed() >= Duration::from_millis(700));
    }
}
