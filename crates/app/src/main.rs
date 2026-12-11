//! `robospace` command line entry point.
//!
//! One binary hosts every entry point so the desktop app, the headless server
//! and the scenario runner always share the same configuration and engine code.
//! Stages that are not implemented yet fail loudly with the stage that will
//! provide them instead of pretending to work.

use std::path::PathBuf;
use std::process::ExitCode;

use anyhow::{Context, Result, bail};
use clap::{Args, Parser, Subcommand};
use robospace_core::assets::AssetLayout;
use robospace_core::boards;
use robospace_core::{AppConfig, Terrain};

/// Hardware-in-the-loop simulator for the RoboParty RPO robot.
#[derive(Parser, Debug)]
#[command(name = "robospace", version, about, long_about = None)]
struct Cli {
    /// Configuration file; defaults to ./robospace.yaml when present.
    #[arg(long, global = true, value_name = "PATH")]
    config: Option<PathBuf>,

    /// Emit machine readable JSON on stdout.
    #[arg(long, global = true)]
    json: bool,

    #[command(subcommand)]
    command: Option<CliCommand>,
}

#[derive(Subcommand, Debug)]
enum CliCommand {
    /// Desktop application (egui + wgpu). Not implemented yet (P6).
    Gui,
    /// Headless engine plus web server. Not implemented yet (P5).
    Serve(ServeArgs),
    /// Scenario runner and simulated hardware bring-up.
    Sim(SimArgs),
    /// Batch benchmark across velocities, terrains and seeds. Not implemented yet (P4).
    Bench(BenchArgs),
    /// TCP relay agent for a real RDK X5. Not implemented yet (P7).
    Agent(AgentArgs),
    /// Check the environment, boards and asset readiness.
    Doctor(DoctorArgs),
    /// Print the board topologies.
    Boards,
    /// Inspect the asset cache.
    Assets(AssetsArgs),
    /// Record a run to disk. Not implemented yet (P4).
    Record(RecordArgs),
    /// Replay a recorded run. Not implemented yet (P4).
    Replay(ReplayArgs),
}

#[derive(Args, Debug)]
struct ServeArgs {
    /// Listen address; anything other than loopback requires --token.
    #[arg(long, default_value = "127.0.0.1")]
    host: String,
    #[arg(long, default_value_t = 8770)]
    port: u16,
    /// Bearer token required by HTTP and WebSocket clients.
    #[arg(long)]
    token: Option<String>,
    /// Serve the SPA from this directory instead of the embedded build.
    #[arg(long, value_name = "DIR")]
    web_dir: Option<PathBuf>,
}

#[derive(Args, Debug)]
struct SimArgs {
    #[command(subcommand)]
    command: SimCommand,
}

#[derive(Subcommand, Debug)]
enum SimCommand {
    /// Run one scenario to completion.
    Run(SimRunArgs),
    /// Bring up simulated hardware for an external ROS stack.
    Up(SimUpArgs),
}

#[derive(Args, Debug)]
struct SimRunArgs {
    /// Scenario name: stand, policy-stand, walk-straight, walk-turn, walk-omni,
    /// walk-rough, walk-stairs, walk-cmd-step, getup, motion-track, walk-can-drop.
    #[arg(long, default_value = "stand")]
    scenario: String,
    /// Policy spec YAML. Omit to use the official fallback policy.
    #[arg(long, value_name = "YAML")]
    policy: Option<PathBuf>,
    /// Policy spec name inside the asset cache, e.g. `amp`.
    #[arg(long, value_name = "NAME")]
    spec: Option<String>,
    /// Model index for multi-model specs.
    #[arg(long, default_value_t = 0)]
    index: usize,
    /// Motion clip for beyondmimic/getup, e.g. `wave.npz`.
    #[arg(long, value_name = "NPZ")]
    motion: Option<String>,
    /// Scenario duration, seconds.
    #[arg(long, default_value_t = 20.0)]
    duration: f32,
    /// Terrain preset.
    #[arg(long, value_parser = parse_terrain, default_value = "flat")]
    terrain: Terrain,
    /// Initial velocity command `vx,vy,yaw`.
    #[arg(long, value_name = "VX,VY,YAW")]
    cmd_vel: Option<String>,
    /// Fail instead of degrading when the requested policy is unusable.
    #[arg(long)]
    no_fallback: bool,
    /// Reproducible RNG seed.
    #[arg(long)]
    seed: Option<u64>,
    /// MuJoCo timestep, seconds.
    #[arg(long, default_value_t = 0.001)]
    mujoco_timestep: f64,
    /// Physics substeps per control tick.
    #[arg(long, default_value_t = 1)]
    substeps: u32,
    /// Actuator latency injected into the control loop, ms.
    #[arg(long, default_value_t = 0.0)]
    act_latency_ms: f32,
    /// Observation noise standard deviation.
    #[arg(long, default_value_t = 0.0)]
    obs_noise: f32,
    /// Real-time factor; 0 runs as fast as possible.
    #[arg(long, default_value_t = 1.0)]
    rtf: f32,
}

#[derive(Args, Debug)]
struct SimUpArgs {
    /// topic, vcan, pty or tcp.
    #[arg(long, default_value = "topic")]
    mode: String,
    /// Write the deploy-side override config here.
    #[arg(long, value_name = "PATH")]
    config_out: Option<PathBuf>,
}

#[derive(Args, Debug)]
struct BenchArgs {
    #[arg(long, value_name = "YAML")]
    policy: Option<PathBuf>,
    /// Comma separated forward speeds.
    #[arg(long, value_name = "V1,V2")]
    velocities: Option<String>,
    /// Comma separated terrain presets.
    #[arg(long, value_name = "flat,rough")]
    terrains: Option<String>,
    #[arg(long)]
    seeds: Option<u32>,
    /// Where to write the JSON report.
    #[arg(long, value_name = "PATH", default_value = "bench.json")]
    out: PathBuf,
}

#[derive(Args, Debug)]
struct AgentArgs {
    /// Address the agent listens on for the simulator.
    #[arg(long, default_value = "0.0.0.0:8760")]
    bind: String,
}

#[derive(Args, Debug)]
struct DoctorArgs {
    /// Treat warnings as failures (used by CI).
    #[arg(long)]
    strict: bool,
}

#[derive(Args, Debug)]
struct AssetsArgs {
    #[command(subcommand)]
    command: AssetsCommand,
}

#[derive(Subcommand, Debug)]
enum AssetsCommand {
    /// Print the resolved cache root.
    Dir,
    /// Report what the cache contains.
    Status,
    /// Download and verify the pinned assets. Not implemented yet (P2).
    Fetch(FetchArgs),
}

#[derive(Args, Debug)]
struct FetchArgs {
    /// Robot id to fetch.
    #[arg(default_value = "rpo")]
    robot: String,
    /// `default`, `all` or `none`.
    #[arg(long, default_value = "default")]
    models: String,
    /// Also fetch the `.npz` motion clips.
    #[arg(long)]
    motions: bool,
}

#[derive(Args, Debug)]
struct RecordArgs {
    /// Output recording path.
    path: PathBuf,
    #[arg(long, default_value = "walk-straight")]
    scenario: String,
    #[arg(long, value_name = "YAML")]
    policy: Option<PathBuf>,
}

#[derive(Args, Debug)]
struct ReplayArgs {
    /// Recording to replay.
    path: PathBuf,
    /// Print a per-tick trace.
    #[arg(long)]
    trace: bool,
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    init_tracing();

    match run(cli) {
        Ok(code) => code,
        Err(error) => {
            eprintln!("error: {error:#}");
            ExitCode::from(2)
        }
    }
}

fn run(cli: Cli) -> Result<ExitCode> {
    let json = cli.json;
    match cli.command.unwrap_or(CliCommand::Gui) {
        CliCommand::Boards => run_boards(json),
        CliCommand::Doctor(args) => run_doctor(&cli.config, args, json),
        CliCommand::Assets(args) => run_assets(args, json),
        CliCommand::Gui => not_implemented("gui", "P6", "the egui/wgpu viewport"),
        CliCommand::Serve(_) => not_implemented("serve", "P5", "the axum server and Vue SPA"),
        CliCommand::Sim(_) => not_implemented("sim", "P2", "the MuJoCo engine"),
        CliCommand::Bench(_) => not_implemented("bench", "P4", "the batch runner"),
        CliCommand::Record(_) => not_implemented("record", "P4", "the recorder"),
        CliCommand::Replay(_) => not_implemented("replay", "P4", "the recorder"),
        CliCommand::Agent(_) => not_implemented("agent", "P7", "the TCP relay agent"),
    }
}

fn not_implemented(what: &str, stage: &str, detail: &str) -> Result<ExitCode> {
    bail!("`{what}` is not implemented in this build (planned for {stage}: {detail})")
}

fn init_tracing() {
    use tracing_subscriber::EnvFilter;

    let filter = EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info"));
    let _ = tracing_subscriber::fmt()
        .with_env_filter(filter)
        .with_target(false)
        .try_init();
}

fn parse_terrain(value: &str) -> std::result::Result<Terrain, String> {
    value.parse::<Terrain>().map_err(|error| error.to_string())
}

fn run_boards(json: bool) -> Result<ExitCode> {
    let specs = boards::builtin().context("validating embedded board descriptions")?;
    if json {
        println!("{}", serde_json::to_string_pretty(&specs)?);
    } else {
        print!("{}", boards::summary(&specs));
    }
    Ok(ExitCode::SUCCESS)
}

fn run_assets(args: AssetsArgs, json: bool) -> Result<ExitCode> {
    let layout = AssetLayout::discover();
    match args.command {
        AssetsCommand::Dir => {
            if json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&serde_json::json!({
                        "root": layout.root(),
                        "active": layout.active(),
                    }))?
                );
            } else {
                println!("{}", layout.root().display());
            }
            Ok(ExitCode::SUCCESS)
        }
        AssetsCommand::Status => {
            let status = layout.status();
            if json {
                println!("{}", serde_json::to_string_pretty(&status)?);
            } else {
                println!("root:   {}", status.root.display());
                match &status.active {
                    Some(active) => println!("active: {}", active.display()),
                    None => println!("active: <none>"),
                }
                println!("{}", status.summary());
            }
            Ok(ExitCode::SUCCESS)
        }
        AssetsCommand::Fetch(_) => not_implemented(
            "assets fetch",
            "P2",
            "downloading, sha256 verification and THIRD_PARTY_NOTICES generation",
        ),
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Status {
    Ok,
    Warn,
    Fail,
}

impl Status {
    const fn as_str(self) -> &'static str {
        match self {
            Status::Ok => "ok",
            Status::Warn => "warn",
            Status::Fail => "fail",
        }
    }

    const fn is_fail(self) -> bool {
        matches!(self, Status::Fail)
    }

    const fn is_warn(self) -> bool {
        matches!(self, Status::Warn)
    }
}

struct Check {
    name: &'static str,
    status: Status,
    detail: String,
}

fn run_doctor(config_path: &Option<PathBuf>, args: DoctorArgs, json: bool) -> Result<ExitCode> {
    let mut checks = Vec::new();

    checks.push(match AppConfig::load_or_default(config_path.as_deref()) {
        Ok(config) => {
            let source = match config_path {
                Some(path) => path.display().to_string(),
                None => AppConfig::discover()
                    .map(|path| path.display().to_string())
                    .unwrap_or_else(|| "built-in defaults".to_string()),
            };
            Check {
                name: "config",
                status: Status::Ok,
                detail: format!(
                    "{source} (terrain {}, mode {}, {} Hz)",
                    config.sim.terrain, config.sim.mode, config.sim.rate_hz
                ),
            }
        }
        Err(error) => Check {
            name: "config",
            status: Status::Fail,
            detail: error.to_string(),
        },
    });

    checks.push(match boards::builtin() {
        Ok(specs) => Check {
            name: "boards",
            status: Status::Ok,
            detail: format!(
                "{} validated ({})",
                specs.len(),
                specs
                    .iter()
                    .map(|spec| spec.id.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
        },
        Err(error) => Check {
            name: "boards",
            status: Status::Fail,
            detail: error.to_string(),
        },
    });

    checks.push(vcan_check());
    checks.push(mujoco_check());
    checks.push(web_check());

    let layout = AssetLayout::discover();
    let status = layout.status();
    checks.push(if status.fallback_ready() {
        Check {
            name: "fallback",
            status: Status::Ok,
            detail: format!(
                "official policy ready at {}",
                status.active.as_ref().map_or_else(
                    || layout.root().display().to_string(),
                    |p| p.display().to_string()
                )
            ),
        }
    } else if status.is_empty() {
        Check {
            name: "fallback",
            status: Status::Warn,
            detail: format!(
                "no bundle under {}; `assets fetch` is not implemented yet (P2), so the engine \
                 will run the standing controller",
                layout.root().display()
            ),
        }
    } else {
        Check {
            name: "fallback",
            status: Status::Warn,
            detail: format!("incomplete bundle: {}", status.summary()),
        }
    });

    let failures = checks.iter().filter(|c| c.status.is_fail()).count();
    let warnings = checks.iter().filter(|c| c.status.is_warn()).count();

    if json {
        let payload = serde_json::json!({
            "version": env!("CARGO_PKG_VERSION"),
            "checks": checks.iter().map(|check| serde_json::json!({
                "name": check.name,
                "status": check.status.as_str(),
                "detail": check.detail,
            })).collect::<Vec<_>>(),
            "ok": checks.len() - failures - warnings,
            "warn": warnings,
            "fail": failures,
        });
        println!("{}", serde_json::to_string_pretty(&payload)?);
    } else {
        println!("robospace {} doctor", env!("CARGO_PKG_VERSION"));
        for check in &checks {
            println!(
                "  {:<5} {:<9} {}",
                check.status.as_str(),
                check.name,
                check.detail
            );
        }
        println!(
            "\n{} checks: {} ok, {} warning(s), {} failure(s)",
            checks.len(),
            checks.len() - failures - warnings,
            warnings,
            failures
        );
    }

    if failures > 0 || (args.strict && warnings > 0) {
        return Ok(ExitCode::FAILURE);
    }
    Ok(ExitCode::SUCCESS)
}

fn vcan_check() -> Check {
    #[cfg(target_os = "linux")]
    {
        let loaded = std::fs::read_to_string("/proc/modules")
            .map(|modules| modules.lines().any(|line| line.starts_with("vcan ")))
            .unwrap_or(false);
        let builtin = std::path::Path::new("/sys/module/vcan").exists();
        if loaded || builtin {
            return Check {
                name: "vcan",
                status: Status::Ok,
                detail: "kernel support present; interface-level CAN can be tested".to_string(),
            };
        }
        Check {
            name: "vcan",
            status: Status::Warn,
            detail: "kernel has no vcan module (WSL2 kernels ship without it); interface-level \
                     CAN needs a Linux host with `modprobe vcan`"
                .to_string(),
        }
    }
    #[cfg(not(target_os = "linux"))]
    {
        Check {
            name: "vcan",
            status: Status::Warn,
            detail: "not available on this platform; use `sim up --mode tcp` with robospace-agent"
                .to_string(),
        }
    }
}

fn mujoco_check() -> Check {
    if robospace_core::MUJOCO_ENABLED {
        return Check {
            name: "mujoco",
            status: Status::Ok,
            detail: "built with the mujoco feature".to_string(),
        };
    }
    match std::env::var_os("MUJOCO_STATIC_LIB_DIR") {
        Some(dir) if !dir.is_empty() => Check {
            name: "mujoco",
            status: Status::Warn,
            detail: format!(
                "static library found at {} but this binary was built without `--features mujoco`",
                PathBuf::from(dir).display()
            ),
        },
        _ => Check {
            name: "mujoco",
            status: Status::Warn,
            detail: "feature disabled; build with `--features mujoco` for physics".to_string(),
        },
    }
}

fn web_check() -> Check {
    let built = PathBuf::from("web/dist/index.html");
    if built.is_file() {
        return Check {
            name: "web",
            status: Status::Ok,
            detail: built.display().to_string(),
        };
    }
    Check {
        name: "web",
        status: Status::Warn,
        detail: "web/dist not built; run `pnpm -C web install && pnpm -C web build`".to_string(),
    }
}
