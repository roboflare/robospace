//! `robospace` command line entry point.
//!
//! One binary hosts every entry point so the desktop app, the headless server
//! and the scenario runner always share the same configuration and engine code.
//! Stages that are not implemented yet fail loudly with the stage that will
//! provide them instead of pretending to work.

use std::ffi::OsString;
use std::path::PathBuf;
use std::process::ExitCode;
use std::str::FromStr;
use std::sync::Arc;
use std::time::Instant;

use anyhow::{Context, Result, bail};
use clap::{Args, Parser, Subcommand};
use robospace_core::assets::{AssetLayout, ModelSelection};
use robospace_core::bench::{self, BenchCase, BenchJob, Expectations};
use robospace_core::boards;
use robospace_core::config::{FallbackAction, RobotConfig, RosConfig, SimMode};
use robospace_core::metrics::OdomMode;
use robospace_core::policy::{self, ActuatorMode, MotionClip, PolicyRequest, StandController};
use robospace_core::protocol::{CmdVel, PolicySource};
use robospace_core::record::{RecordedConfig, Recording, RecordingHeader, RecordingWriter};
use robospace_core::sim::{self, Engine, EngineConfig, RobotModel, Scenario, ScenarioSpec};
use robospace_core::{AppConfig, JOINT_COUNT, PdController, SCHEMA_VERSION, Terrain};
use robospace_server::{
    AssetIndex, Auth, EngineBuilder, HostOptions, RunRequest, ServerState, SimHost, WebSource,
};

mod bringup;
#[cfg(feature = "gui")]
mod gui;
#[cfg(feature = "gui")]
mod render;
#[cfg(feature = "gui")]
mod ui;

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
    /// Desktop application (egui + wgpu); the default when no subcommand is given.
    Gui(GuiArgs),
    /// Headless engine plus web server.
    Serve(ServeArgs),
    /// Scenario runner and simulated hardware bring-up.
    Sim(SimArgs),
    /// Batch benchmark across velocities, terrains and seeds.
    Bench(BenchArgs),
    /// Explain where the relay agent lives; it ships as its own binary.
    Agent(AgentArgs),
    /// Check the environment, boards and asset readiness.
    Doctor(DoctorArgs),
    /// Print the board topologies.
    Boards,
    /// Inspect the asset cache.
    Assets(AssetsArgs),
    /// Record a run to disk.
    Record(RecordArgs),
    /// Replay a recorded run.
    Replay(ReplayArgs),
}

#[derive(Args, Debug)]
struct GuiArgs {
    /// Everything `serve` accepts, minus the web listener.
    #[command(flatten)]
    run: SimRunArgs,
    #[command(flatten)]
    ros: RosArgs,
}

/// The two ROS switches, shared by the entry points that own a live engine.
///
/// `sim run` and `record` do not take them: a bridge needs the snapshot stream
/// that only `gui` and `serve` keep open.
#[derive(Args, Debug, Clone, Default)]
struct RosArgs {
    /// Publish ROS 2 topics through the zenoh bridge, even when robospace.yaml
    /// disables it.
    #[arg(long, conflicts_with = "no_ros")]
    ros: bool,
    /// Skip the ROS 2 bridge for this run, even when robospace.yaml enables it.
    #[arg(long)]
    no_ros: bool,
}

impl RosArgs {
    /// The bridge settings for this run; the flags win over the config file.
    ///
    /// `None` means "do not start a bridge".
    fn resolve(&self, config: &RosConfig) -> Option<RosConfig> {
        let enabled = if self.no_ros {
            false
        } else if self.ros {
            true
        } else {
            config.enabled
        };
        if !enabled {
            return None;
        }
        let mut resolved = config.clone();
        resolved.enabled = true;
        Some(resolved)
    }
}

#[derive(Args, Debug)]
struct ServeArgs {
    /// Everything `sim run` accepts; `serve` starts the same engine.
    #[command(flatten)]
    run: SimRunArgs,
    #[command(flatten)]
    ros: RosArgs,
    /// Listen address; anything other than loopback requires --token.
    #[arg(long, value_name = "ADDR")]
    host: Option<String>,
    #[arg(long, value_name = "PORT")]
    port: Option<u16>,
    /// Bearer token required by HTTP and WebSocket clients.
    #[arg(long)]
    token: Option<String>,
    /// Serve the SPA from this directory instead of the embedded build.
    #[arg(long, value_name = "DIR")]
    web_dir: Option<PathBuf>,
    /// Snapshot publish rate for the browser, Hz.
    #[arg(long, default_value_t = 30.0)]
    publish_hz: f32,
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

#[derive(Args, Debug, Clone)]
struct SimRunArgs {
    /// Scenario name: stand, policy-stand, walk-straight, walk-turn, walk-omni,
    /// walk-rough, walk-stairs, walk-cmd-step, getup, motion-track, walk-can-drop.
    /// Defaults to `stand` for `sim run`/`record` and `walk-straight` for
    /// `serve`, where a walking robot is what the control pad is for.
    #[arg(long, value_name = "NAME")]
    scenario: Option<String>,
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
    /// Scenario duration, seconds. Defaults to 20 s for `sim run` and
    /// `record`; `serve` runs until it is stopped.
    #[arg(long, value_name = "S")]
    duration: Option<f32>,
    /// Terrain preset; defaults to the scenario's own.
    #[arg(long, value_parser = parse_terrain)]
    terrain: Option<Terrain>,
    /// Initial velocity command `vx,vy,yaw`.
    #[arg(long, value_name = "VX,VY,YAW")]
    cmd_vel: Option<String>,
    /// Ramp time for command changes, seconds; `0` keeps the deploy stack's
    /// pure clipping.
    #[arg(long, value_name = "S")]
    cmd_ramp: Option<f32>,
    /// Fail instead of degrading when the requested policy is unusable.
    #[arg(long)]
    no_fallback: bool,
    /// Pin the base instead of simulating a floating base.
    #[arg(long)]
    fixed_base: bool,
    /// Coulomb friction override for the terrain.
    #[arg(long, value_name = "MU")]
    friction: Option<f32>,
    /// Ground slope in degrees.
    #[arg(long, value_name = "DEG")]
    slope: Option<f32>,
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
    /// Initial joint pose jitter, rad.
    #[arg(long, default_value_t = 0.0)]
    init_jitter: f32,
    /// Real-time factor; 0 runs as fast as possible.
    #[arg(long, default_value_t = 1.0)]
    rtf: f32,
    /// Physics backend: auto, kinematic or mujoco.
    #[arg(long, value_parser = parse_backend, default_value = "auto")]
    backend: BackendChoice,
    /// How joint targets reach the motors: pd-torque or position.
    #[arg(long, value_parser = parse_actuator_mode, default_value = "pd-torque")]
    actuator_mode: ActuatorMode,
    /// How `/odom` is produced: ground_truth or noisy.
    #[arg(long, value_parser = parse_odom_mode, default_value = "ground_truth")]
    odom_mode: OdomMode,
}

#[derive(Args, Debug)]
struct SimUpArgs {
    /// topic, vcan, pty or tcp; defaults to `sim.mode` from the config.
    #[arg(long, value_parser = SimMode::from_str)]
    mode: Option<SimMode>,
    /// Write the deploy-side override config here.
    #[arg(long, value_name = "PATH")]
    config_out: Option<PathBuf>,
    /// Relay listen address, `--mode tcp` only.
    #[arg(long, value_name = "ADDR", default_value = "127.0.0.1:8771")]
    bind: String,
    /// CAN interfaces, in channel order, `--mode vcan` only.
    #[arg(long, value_delimiter = ',', default_value = "can0,can1,can2,can3")]
    can: Vec<String>,
    /// Bitrate the setup hint names for the CAN interfaces.
    #[arg(long, default_value_t = bringup::DEFAULT_BITRATE)]
    bitrate: u32,
    /// Everything `sim run` accepts; `sim up` builds the same engine. Its
    /// `--duration` bounds the bring-up loop; `0` runs until interrupted.
    #[command(flatten)]
    run: SimRunArgs,
}

#[derive(Args, Debug)]
struct BenchArgs {
    #[arg(long, value_name = "YAML")]
    policy: Option<PathBuf>,
    /// Scenario every case runs.
    #[arg(long, default_value = "walk-straight")]
    scenario: String,
    /// Comma separated forward speeds.
    #[arg(long, value_name = "V1,V2")]
    velocities: Option<String>,
    /// Comma separated terrain presets.
    #[arg(long, value_name = "flat,rough")]
    terrains: Option<String>,
    /// Number of seeds per velocity and terrain.
    #[arg(long)]
    seeds: Option<u32>,
    /// Seconds per run.
    #[arg(long)]
    duration: Option<f32>,
    /// Observation noise standard deviation applied to every case.
    #[arg(long, default_value_t = BenchJob::DEFAULT_OBS_NOISE)]
    obs_noise: f32,
    /// Actuator latency per case, ms.
    #[arg(long, default_value_t = BenchJob::DEFAULT_ACT_LATENCY_MS)]
    act_latency_ms: f32,
    /// Initial joint pose jitter per case, rad.
    #[arg(long, default_value_t = BenchJob::DEFAULT_INIT_JITTER)]
    init_jitter: f32,
    /// Worker threads; 0 uses a conservative default.
    #[arg(long, default_value_t = 0)]
    jobs: usize,
    /// Thresholds the report is gated against.
    #[arg(long, value_name = "YAML")]
    expectations: Option<PathBuf>,
    /// Where to write the JSON report.
    #[arg(long, value_name = "PATH", default_value = "bench.json")]
    out: PathBuf,
    /// Also write the per-case CSV here.
    #[arg(long, value_name = "PATH")]
    csv: Option<PathBuf>,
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
    /// Download and verify the pinned assets.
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
    /// Re-download even when a file already matches its pinned hash.
    #[arg(long)]
    force: bool,
}

#[derive(Args, Debug)]
struct RecordArgs {
    /// Output recording path, e.g. `walk.rosrec`.
    path: PathBuf,
    #[command(flatten)]
    run: SimRunArgs,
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
    let cli = Cli::parse_from(command_line());
    init_tracing();

    match run(cli) {
        Ok(code) => code,
        Err(error) => {
            eprintln!("error: {error:#}");
            ExitCode::from(2)
        }
    }
}

/// Insert `gui` when the command line names no subcommand, so plain
/// `robospace` opens the window and `robospace --terrain stairs` means
/// `robospace gui --terrain stairs` rather than an unknown-argument error.
fn command_line() -> Vec<OsString> {
    const SUBCOMMANDS: [&str; 10] = [
        "gui", "serve", "sim", "bench", "agent", "doctor", "boards", "assets", "record", "replay",
    ];
    let mut args: Vec<OsString> = std::env::args_os().collect();
    let is = |wanted: &str| args.iter().skip(1).any(|arg| arg == wanted);
    // `--help` and `--version` describe the tool, not the window.
    if is("-h") || is("--help") || is("-V") || is("--version") {
        return args;
    }
    let named = args
        .iter()
        .skip(1)
        .filter_map(|arg| arg.to_str())
        .any(|arg| SUBCOMMANDS.contains(&arg));
    if !named {
        args.insert(1, OsString::from("gui"));
    }
    args
}

fn run(cli: Cli) -> Result<ExitCode> {
    let json = cli.json;
    // Only absent when an argument value happened to match a subcommand name,
    // so `command_line` left the argv alone.
    let Some(command) = cli.command else {
        bail!("no subcommand; try `robospace gui`, `robospace serve` or `robospace --help`")
    };

    match command {
        CliCommand::Boards => run_boards(json),
        CliCommand::Doctor(args) => run_doctor(&cli.config, args, json),
        CliCommand::Assets(args) => run_assets(args, json),
        CliCommand::Gui(args) => run_gui(args, &cli.config),
        CliCommand::Serve(args) => run_serve(args, &cli.config),
        CliCommand::Sim(args) => run_sim(args, &cli.config, json),
        CliCommand::Bench(args) => run_bench(args, &cli.config, json),
        CliCommand::Record(args) => run_record(args, &cli.config, json),
        CliCommand::Replay(args) => run_replay(args, json),
        CliCommand::Agent(_) => bail!(
            "the relay agent is the `robospace-agent` binary (crates/agent), so it can run on the \
             robot without this crate; try `robospace-agent --help`"
        ),
    }
}

#[cfg(feature = "gui")]
fn run_gui(args: GuiArgs, config_path: &Option<PathBuf>) -> Result<ExitCode> {
    let config = AppConfig::load_or_default(config_path.as_deref())?;
    let ros = args.ros.resolve(&config.ros);
    gui::run(args.run, config, ros)
}

#[cfg(not(feature = "gui"))]
fn run_gui(_args: GuiArgs, _config_path: &Option<PathBuf>) -> Result<ExitCode> {
    bail!("this build has no desktop UI; rebuild with `--features gui` or use `robospace serve`")
}

fn run_sim(args: SimArgs, config_path: &Option<PathBuf>, json: bool) -> Result<ExitCode> {
    match args.command {
        SimCommand::Run(run) => run_scenario(run, config_path, json),
        SimCommand::Up(up) => run_sim_up(up, config_path, json),
    }
}

/// `sim up`: run the engine with no policy and answer the deploy stack.
fn run_sim_up(args: SimUpArgs, config_path: &Option<PathBuf>, json: bool) -> Result<ExitCode> {
    let config = AppConfig::load_or_default(config_path.as_deref())?;
    let mode = args.mode.unwrap_or(config.sim.mode);

    let layout = AssetLayout::discover();
    let robot_config = RobotConfig::load(layout.bundle_dir().join("robot.yaml"))
        .context("loading robot.yaml from the asset bundle")?;

    // `stand` attaches no policy: the deploy stack's inference node is the
    // controller in this mode, so the engine only has to answer its commands.
    let prepared = prepare_run(&args.run, &config, "stand")?;
    // `sim up` is interactive: no `--duration` means "until interrupted".
    let duration = args.run.duration.unwrap_or(0.0);

    let summary = bringup::run(
        prepared.engine,
        bringup::Options {
            mode,
            config_out: args.config_out,
            bind: args.bind,
            can: args.can,
            bitrate: args.bitrate,
            duration,
            motor_interface: robot_config.motors.motor_interface.clone(),
            master_offset: robot_config.motors.master_id_offset,
        },
    )?;

    if json {
        println!("{}", serde_json::to_string_pretty(&summary)?);
    } else {
        bringup::print_summary(&summary);
    }
    Ok(ExitCode::SUCCESS)
}

/// Everything a scenario needs, built once for `sim run` and `record`.
struct Prepared {
    engine: Engine,
    spec: ScenarioSpec,
    clip_cmd: [f32; 6],
    cmd_ramp_s: f32,
}

fn run_scenario(args: SimRunArgs, config_path: &Option<PathBuf>, json: bool) -> Result<ExitCode> {
    let config = AppConfig::load_or_default(config_path.as_deref())?;
    let prepared = prepare_run(&args, &config, "stand")?;
    let mut engine = prepared.engine;

    let report = sim::scenario::run(&mut engine, &prepared.spec)?;

    if json {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else {
        print_run_report(&report);
    }

    Ok(if report.fell {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    })
}

fn run_record(args: RecordArgs, config_path: &Option<PathBuf>, json: bool) -> Result<ExitCode> {
    let config = AppConfig::load_or_default(config_path.as_deref())?;
    let prepared = prepare_run(&args.run, &config, "stand")?;
    let mut engine = prepared.engine;

    let header = RecordingHeader {
        schema: SCHEMA_VERSION,
        writer: env!("CARGO_PKG_VERSION").to_string(),
        scenario: prepared.spec.name.as_str().to_string(),
        terrain: prepared.spec.terrain,
        backend: engine.backend().to_string(),
        policy: engine.snapshot().policy.clone(),
        config: RecordedConfig {
            rate_hz: engine.config().rate_hz,
            fixed_base: engine.config().fixed_base,
            seed: engine.config().seed,
            actuator_mode: engine.config().actuator_mode,
            obs_noise: engine.config().obs_noise,
            act_latency_ms: engine.config().act_latency_ms,
            init_jitter: engine.config().init_jitter,
            cmd_ramp_s: prepared.cmd_ramp_s,
            clip_cmd: prepared.clip_cmd,
        },
        joint_count: JOINT_COUNT,
        duration_s: prepared.spec.duration_s,
    };

    let mut writer = RecordingWriter::create(&args.path, &header)?;
    let report = sim::scenario::run_each(&mut engine, &prepared.spec, |snapshot| {
        writer.push(snapshot)
    })?;
    let frames = writer.finish()?;

    if json {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else {
        print_run_report(&report);
        println!("  recorded  {} frames to {}", frames, args.path.display());
    }

    Ok(if report.fell {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    })
}

fn run_replay(args: ReplayArgs, json: bool) -> Result<ExitCode> {
    let recording = Recording::open(&args.path)?;
    if json {
        println!("{}", serde_json::to_string_pretty(&recording.header)?);
        return Ok(ExitCode::SUCCESS);
    }

    println!("{}", recording.summary());
    println!(
        "  policy    {} (spec {}, model {})",
        recording.header.policy.source,
        recording.header.policy.spec,
        if recording.header.policy.model.is_empty() {
            "<none>"
        } else {
            &recording.header.policy.model
        }
    );
    if let Some(sha) = &recording.header.policy.sha256 {
        println!("            sha256 {}", &sha[..sha.len().min(12)]);
    }
    println!(
        "  writer    robospace {}  schema {}  backend {}",
        recording.header.writer, recording.header.schema, recording.header.backend
    );

    if args.trace {
        for snapshot in &recording.frames {
            println!(
                "  t {:.4}  vx {:.3}  vy {:.3}  yaw {:.3}  cmd [{:.2} {:.2} {:.2}]  steps {}  z {:.3}",
                snapshot.sim_time,
                snapshot.base.lin_vel[0],
                snapshot.base.lin_vel[1],
                snapshot.base.ang_vel[2],
                snapshot.cmd.vx,
                snapshot.cmd.vy,
                snapshot.cmd.yaw,
                snapshot.gait.steps,
                snapshot.base.pose.position[2]
            );
        }
    }

    Ok(ExitCode::SUCCESS)
}

/// Builds the engine for the web server, including runtime switches.
struct ServeFactory {
    base: SimRunArgs,
    config: AppConfig,
}

impl EngineBuilder for ServeFactory {
    fn build(&mut self, request: &RunRequest) -> std::result::Result<Engine, String> {
        let mut args = self.base.clone();
        args.scenario = Some(request.scenario.clone());
        if let Some(terrain) = request.terrain {
            args.terrain = Some(terrain);
        }
        if let Some(spec) = &request.spec {
            // An explicit spec replaces a `--policy` path, otherwise switching
            // specs from the UI would keep re-resolving the CLI's policy.
            args.policy = None;
            args.spec = Some(spec.clone());
        }
        if let Some(index) = request.index {
            args.index = index;
        }
        if let Some(seed) = request.seed {
            args.seed = Some(seed);
        }

        let mut config = self.config.clone();
        if let Some(model) = &request.model {
            config.policy.model = Some(model.clone());
        }

        prepare_run(&args, &config, "stand")
            .map(|prepared| prepared.engine)
            .map_err(|error| format!("{error:#}"))
    }
}

/// `robospace serve`: headless engine plus the web UI.
fn run_serve(args: ServeArgs, config_path: &Option<PathBuf>) -> Result<ExitCode> {
    let config = AppConfig::load_or_default(config_path.as_deref())?;
    let ros = args.ros.resolve(&config.ros);
    let host = args.host.clone().unwrap_or_else(|| config.web.host.clone());
    let port = args.port.unwrap_or(config.web.port);
    let token = args.token.clone().or_else(|| config.web.token.clone());
    robospace_server::auth::validate_listener(&host, token.as_deref())
        .map_err(|message| anyhow::anyhow!(message))?;

    let layout = AssetLayout::discover();
    let asset_status = layout.status();
    let request = RunRequest {
        scenario: args
            .run
            .scenario
            .clone()
            .unwrap_or_else(|| "walk-straight".to_string()),
        terrain: args.run.terrain,
        spec: args.run.spec.clone(),
        model: None,
        index: Some(args.run.index),
        seed: args.run.seed,
    };

    let mut factory = ServeFactory {
        base: args.run.clone(),
        config: config.clone(),
    };
    let engine = factory
        .build(&request)
        .map_err(|message| anyhow::anyhow!(message))?;
    let scene = engine.robot().scene.clone();
    let backend = engine.backend().to_string();
    let policy = engine.snapshot().policy.clone();
    let terrain = engine.snapshot().terrain;

    // Drawable ground for every preset, so switching terrain costs one round
    // trip rather than a re-parse on every frame.
    let mut terrains = Vec::new();
    for terrain in Terrain::ALL {
        match sim::terrain::resolve(&layout, terrain, None, None) {
            Ok(spec) => match robospace_server::terrain::build(terrain, &spec.path) {
                Ok(scene) => terrains.push((terrain, scene)),
                Err(error) => tracing::warn!("terrain {terrain}: {error}"),
            },
            Err(error) => tracing::warn!("terrain {terrain}: {error}"),
        }
    }

    let web = match &args.web_dir {
        Some(dir) => WebSource::Dir(dir.clone()),
        None => WebSource::Embedded,
    };

    let scenario_name = request.scenario.clone();
    let host_handle = SimHost::spawn(
        engine,
        Box::new(factory),
        request,
        HostOptions {
            publish_hz: args.publish_hz,
            max_sim_seconds: args.run.duration,
        },
    );

    let state = ServerState {
        host: Arc::new(host_handle),
        scene: Arc::new(scene),
        terrains: Arc::new(terrains),
        config: Arc::new(config),
        assets: Arc::new(AssetIndex::new()),
        layout: Arc::new(layout),
        asset_status: Arc::new(asset_status.clone()),
        auth: Auth::new(token.clone()),
        web: Arc::new(web),
        backend: backend.clone().into(),
        started: Instant::now(),
    };

    let runtime = tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
        .context("building the tokio runtime")?;

    runtime.block_on(async move {
        let listener = tokio::net::TcpListener::bind((host.as_str(), port))
            .await
            .with_context(|| format!("binding {host}:{port}"))?;
        let bound = listener.local_addr()?.port();
        let display = if host == "0.0.0.0" || host == "::" {
            "localhost"
        } else {
            host.as_str()
        };

        println!(
            "robospace web UI  http://{display}:{bound}{}",
            if token.is_some() {
                "?token=<token>"
            } else {
                ""
            }
        );
        println!("  api             http://{display}:{bound}/api/health");
        println!(
            "  engine          backend {backend}  scenario {scenario_name}  terrain {terrain}"
        );
        println!(
            "  policy          {} (spec {}, model {})",
            policy.source,
            policy.spec,
            if policy.model.is_empty() {
                "<none>"
            } else {
                &policy.model
            }
        );
        if let Some(reason) = &policy.fallback_reason {
            println!("  fallback        {reason}");
        }
        if !asset_status.fallback_ready() {
            println!("  warning         official fallback policy is not cached; run `robospace assets fetch rpo`");
        }

        // The bridge lives as long as the server: dropping it aborts the task.
        #[cfg(feature = "ros")]
        let _ros = match &ros {
            Some(ros) => {
                println!("  ros             zenoh client {}", ros.endpoint);
                Some(robospace_server::RosBridge::spawn(state.host.clone(), ros))
            }
            None => None,
        };
        #[cfg(not(feature = "ros"))]
        if ros.is_some() {
            tracing::warn!("the ROS bridge is not compiled in; rebuild with `--features ros`");
        }

        robospace_server::serve(listener, state).await?;
        Ok(ExitCode::SUCCESS)
    })
}

/// Build the engine, policy and scenario exactly as `sim run` does.
fn prepare_run(args: &SimRunArgs, config: &AppConfig, default_scenario: &str) -> Result<Prepared> {
    let layout = AssetLayout::discover();

    // The description is required; the model is not, because the policy chain
    // can degrade to the standing controller without it.
    let verify = layout.verify(ModelSelection::None, false)?;
    if !verify.is_ok() {
        bail!(
            "asset bundle is incomplete ({}); run `robospace assets fetch rpo`",
            verify.summary()
        );
    }

    let robot_config = RobotConfig::load(layout.bundle_dir().join("robot.yaml"))
        .context("loading robot.yaml from the asset bundle")?;
    let urdf = layout.bundle_dir().join("description/urdf/rpo.urdf");
    let robot = RobotModel::load(&urdf, &robot_config)?;

    let request = PolicyRequest {
        policy: args.policy.clone(),
        spec: args.spec.clone(),
        model: config.policy.model.clone(),
        index: args.index,
        no_fallback: args.no_fallback,
        fallback_enabled: config.policy.fallback.enabled
            && config.policy.fallback.on_error != FallbackAction::Fail,
    };
    let resolution = policy::resolve(&request, &layout)?;
    let policy_state = resolution.state();
    if let Some(reason) = &policy_state.fallback_reason {
        tracing::warn!("policy degraded: {reason}");
    }

    let spec = resolution.spec().clone();
    let controller = PdController::from_spec(&spec, &robot)?;
    let default_angle = controller.default_angle();

    let scenario = Scenario::parse(args.scenario.as_deref().unwrap_or(default_scenario))?;
    // A scenario knows which terrain it was written for; `--terrain` overrides.
    let terrain_choice = args.terrain.unwrap_or_else(|| scenario.default_terrain());
    let terrain = sim::terrain::resolve(&layout, terrain_choice, args.friction, args.slope)?;
    #[cfg(feature = "mujoco")]
    let mjcf = terrain.path.clone();
    let cmd = args.cmd_vel.as_deref().map(parse_cmd_vel).transpose()?;

    // The spec names the clip each model index was trained with, so `--motion`
    // is only needed to override it.
    let declared_motion = spec
        .params()
        .motion_names
        .get(args.index)
        .cloned()
        .filter(|name| !name.is_empty());
    let motion = args.motion.clone().or(declared_motion);

    // `stand` and `stand-balance` are the built-in controllers' own scenarios;
    // they must not be silently upgraded to whatever policy happens to resolve.
    let runner = match scenario {
        Scenario::Stand | Scenario::StandBalance => None,
        _ => resolution.into_runner(),
    };

    let engine_config = EngineConfig {
        rate_hz: config.sim.rate_hz,
        realtime_factor: args.rtf,
        fixed_base: args.fixed_base,
        seed: args.seed.unwrap_or(0),
        mujoco_timestep: args.mujoco_timestep,
        substeps: args.substeps,
        actuator_mode: args.actuator_mode,
        odom_mode: args.odom_mode,
        obs_noise: args.obs_noise,
        act_latency_ms: args.act_latency_ms,
        init_jitter: args.init_jitter,
    };

    let mut engine = match args.backend {
        BackendChoice::Kinematic => Engine::new(robot, controller, terrain, engine_config)?,
        BackendChoice::Mujoco => {
            #[cfg(feature = "mujoco")]
            {
                Engine::with_mujoco(robot, controller, terrain, engine_config, &mjcf)?
            }
            #[cfg(not(feature = "mujoco"))]
            {
                bail!(
                    "this build has no MuJoCo backend; rebuild with `--features mujoco` or pass \
                     `--backend kinematic`"
                );
            }
        }
        BackendChoice::Auto => {
            #[cfg(feature = "mujoco")]
            {
                Engine::with_mujoco(robot, controller, terrain, engine_config, &mjcf)?
            }
            #[cfg(not(feature = "mujoco"))]
            {
                Engine::new(robot, controller, terrain, engine_config)?
            }
        }
    };

    // Every source (`/cmd_vel`, keyboard, joystick) ends up here; the clip is
    // the active spec's, so a command the real robot would clamp is clamped
    // here too.
    engine.set_scenario(scenario.as_str());
    let clip_cmd = spec.params().clip_cmd_range()?;
    let cmd_ramp_s = args.cmd_ramp.unwrap_or(config.cmd.ramp_s);
    engine.set_cmd_limits(clip_cmd, cmd_ramp_s);

    match (scenario, runner) {
        // Pure PD hold: the P2 scenario, no policy and no balance feedback.
        (Scenario::Stand, _) => {}
        (Scenario::StandBalance, _) => {
            engine.attach_balance(StandController::new(default_angle));
            let mut state = engine.snapshot().policy.clone();
            state.fallback_reason =
                Some("scenario `stand-balance` uses the built-in standing controller".to_string());
            engine.set_policy_state(state);
        }
        (_, Some(mut runner)) => {
            if let Some(name) = &motion {
                let path = layout
                    .motion(name)
                    .filter(|path| path.is_file())
                    .with_context(|| {
                        format!(
                            "motion `{name}` is not in the asset cache; run `robospace assets fetch \
                             rpo --motions`"
                        )
                    })?;
                runner.set_motion(MotionClip::load(&path)?);
            }
            engine.attach_policy(runner);
            engine.set_policy_state(policy_state);
        }
        (_, None) => {
            if motion.is_some() {
                bail!(
                    "`--motion` needs a neural policy, but the run degraded to the standing \
                     controller"
                );
            }
            engine.attach_balance(StandController::new(default_angle));
            engine.set_policy_state(policy_state);
        }
    }

    Ok(Prepared {
        engine,
        spec: ScenarioSpec {
            name: scenario,
            duration_s: args.duration.unwrap_or(20.0),
            cmd,
            terrain: terrain_choice,
        },
        clip_cmd,
        cmd_ramp_s,
    })
}

fn print_run_report(report: &robospace_core::sim::RunReport) {
    println!(
        "scenario {}  backend {}  terrain {}{}",
        report.scenario,
        report.backend,
        report.terrain,
        if report.fixed_base {
            "  (fixed base)"
        } else {
            ""
        }
    );
    if report.gravity_fallback {
        println!("  warning   no free joint to remove; gravity disabled instead");
    }
    println!(
        "  {} ticks  {:.2} s sim  rtf {:.2}",
        report.ticks, report.sim_time, report.realtime_factor
    );
    println!(
        "  tracking  max {:.4} rad  final {:.4} rad",
        report.max_tracking_error, report.final_tracking_error
    );
    println!(
        "  contacts  {} with the world of {} (max normal force {:.1} N)",
        report
            .contacts
            .iter()
            .filter(|contact| contact.with_world)
            .count(),
        report.contacts.len(),
        report
            .contacts
            .iter()
            .filter(|contact| contact.with_world)
            .map(|contact| contact.normal_force)
            .fold(0.0, f32::max)
    );
    println!(
        "  fell      {}",
        match report.fall_time {
            Some(time) => format!("yes at {time:.2} s"),
            None => "no".to_string(),
        }
    );
    println!(
        "  gait      {} steps  {:.2} Hz  stride {:.3} m  slip {:.3} m",
        report.gait.steps, report.gait.cadence_hz, report.gait.stride_m, report.gait.slip_m
    );
    println!(
        "  velocity  distance {:.2} m  height {:.3} m  rmse vx {:.3} vy {:.3} yaw {:.3}  yaw drift {:.3} rad",
        report.gait.distance_m,
        report.base_height_m,
        report.gait.rmse[0],
        report.gait.rmse[1],
        report.gait.rmse[2],
        report.gait.yaw_drift_rad
    );
    println!(
        "  effort    CoT {:.3}  max tilt {:.3} rad  odom ({:.2}, {:.2}) yaw {:.2} drift {:.3} m",
        report.gait.cot,
        report.gait.max_tilt_rad,
        report.odom.position[0],
        report.odom.position[1],
        report.odom.yaw,
        report.odom.drift_m
    );
    if let Some(rmse) = report.motion_rmse {
        println!("  motion    reference RMSE {rmse:.4} rad");
    }
    println!(
        "  policy    {} (spec {}, model {})",
        report.policy.source,
        report.policy.spec,
        if report.policy.model.is_empty() {
            "<none>"
        } else {
            &report.policy.model
        }
    );
    if let Some(sha) = &report.policy.sha256 {
        println!(
            "            sha256 {}  {} obs → {} actions  {:.0} Hz",
            &sha[..sha.len().min(12)],
            report.policy.obs_dim,
            report.policy.action_dim,
            report.policy.inference_hz
        );
    }
    if let Some(reason) = &report.policy.fallback_reason {
        println!("            degraded: {reason}");
    }
    println!(
        "  power     {:.1} V  {:.1} W  soc {:.1}%  rdk {:.1} C",
        report.power.battery_voltage,
        report.power.total_power_w,
        report.power.battery_soc * 100.0,
        report.power.rdk_temp_c
    );
    let load: Vec<String> = report
        .can
        .channels
        .iter()
        .map(|channel| format!("{:.0}%", channel.load * 100.0))
        .collect();
    println!("  can       [{}]", load.join(" "));
}

fn run_bench(args: BenchArgs, config_path: &Option<PathBuf>, json: bool) -> Result<ExitCode> {
    let config = AppConfig::load_or_default(config_path.as_deref())?;
    let layout = AssetLayout::discover();

    // A benchmark without a neural policy would only measure standing still.
    let verify = layout.verify(ModelSelection::Default, false)?;
    if !verify.is_ok() {
        bail!(
            "asset bundle is incomplete ({}); run `robospace assets fetch rpo`",
            verify.summary()
        );
    }

    let scenario = Scenario::parse(&args.scenario)?;
    if !scenario.is_walking() {
        bail!(
            "`{}` is not a walking scenario; bench needs one of: walk-straight, walk-turn, \
             walk-omni, walk-rough, walk-stairs, walk-cmd-step, walk-can-drop",
            scenario.as_str()
        );
    }

    let request = PolicyRequest {
        policy: args.policy.clone(),
        spec: None,
        model: config.policy.model.clone(),
        index: 0,
        no_fallback: false,
        fallback_enabled: config.policy.fallback.enabled
            && config.policy.fallback.on_error != FallbackAction::Fail,
    };
    let resolution = policy::resolve(&request, &layout)?;
    if resolution.source() == PolicySource::Stand {
        bail!(
            "the benchmark needs a neural policy, but the run degraded to the standing \
             controller; run `robospace assets fetch rpo`"
        );
    }
    drop(resolution);

    let velocities = match &args.velocities {
        Some(text) => parse_velocities(text)?,
        None => config.bench.velocities.clone(),
    };
    let terrains = match &args.terrains {
        Some(text) => parse_terrains(text)?,
        None => config.bench.terrains.clone(),
    };
    let seeds = args.seeds.unwrap_or(config.bench.seeds).max(1);
    let duration = args.duration.unwrap_or(config.bench.duration);
    if velocities.is_empty() || terrains.is_empty() {
        bail!("the benchmark needs at least one velocity and one terrain");
    }

    let cases: Vec<BenchCase> = velocities
        .iter()
        .flat_map(|velocity| {
            terrains.iter().flat_map(move |terrain| {
                (0..u64::from(seeds)).map(move |seed| BenchCase {
                    velocity: *velocity,
                    terrain: *terrain,
                    seed,
                    duration_s: duration,
                })
            })
        })
        .collect();

    let expectations = match &args.expectations {
        Some(path) => Expectations::load(path)?,
        None => {
            let default = PathBuf::from("bench/expectations.yaml");
            if default.is_file() {
                Expectations::load(&default)?
            } else {
                Expectations::default()
            }
        }
    };

    let report = bench::run(&BenchJob {
        layout,
        request,
        scenario,
        cases,
        expectations,
        obs_noise: args.obs_noise,
        act_latency_ms: args.act_latency_ms,
        init_jitter: args.init_jitter,
        jobs: args.jobs,
    })?;

    std::fs::write(&args.out, report.to_json()?)
        .with_context(|| format!("writing {}", args.out.display()))?;
    if let Some(path) = &args.csv {
        std::fs::write(path, report.to_csv())
            .with_context(|| format!("writing {}", path.display()))?;
    }

    if json {
        println!("{}", report.to_json()?);
    } else {
        print_bench_report(&report, &args.out);
    }

    Ok(if report.ok() {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    })
}

fn print_bench_report(report: &bench::BenchReport, out: &std::path::Path) {
    println!(
        "bench {}  {} cases  policy {} (spec {}, model {})",
        report.scenario,
        report.cases.len(),
        report.policy.source,
        report.policy.spec,
        report.policy.model
    );
    if let Some(sha) = &report.policy.sha256 {
        println!("  sha256 {}", &sha[..sha.len().min(12)]);
    }

    let ran: Vec<&bench::BenchCaseResult> = report
        .cases
        .iter()
        .filter(|case| case.error.is_none())
        .collect();
    let distance = ran.iter().map(|case| case.gait.distance_m);
    let mean = if ran.is_empty() {
        0.0
    } else {
        distance.clone().sum::<f32>() / ran.len() as f32
    };
    println!(
        "  ran       {} of {}  fell {}  aborted {}",
        ran.len(),
        report.cases.len(),
        ran.iter().filter(|case| case.fell).count(),
        report.cases.len() - ran.len()
    );
    println!(
        "  distance  mean {:.2} m  min {:.2} m  max {:.2} m",
        mean,
        distance.clone().fold(f32::INFINITY, f32::min),
        distance.fold(0.0, f32::max)
    );

    for gate in &report.expectations {
        println!(
            "  gate      {:<14} {:>8.4}  limit {:>8.4}  {}",
            gate.name,
            gate.value,
            gate.limit,
            if gate.ok { "ok" } else { "FAIL" }
        );
    }

    for case in report.failures() {
        match &case.error {
            Some(error) => println!(
                "  failed    vx {:.2} {} seed {}: {error}",
                case.velocity, case.terrain, case.seed
            ),
            None => println!(
                "  failed    vx {:.2} {} seed {}: fell at {:.2} s after {:.2} m",
                case.velocity,
                case.terrain,
                case.seed,
                case.fall_time.unwrap_or(0.0),
                case.distance_m
            ),
        }
    }

    println!(
        "  report    {} ({})",
        out.display(),
        if report.ok() { "pass" } else { "fail" }
    );
}

fn parse_velocities(text: &str) -> Result<Vec<f32>> {
    text.split(',')
        .map(|chunk| {
            chunk
                .trim()
                .parse::<f32>()
                .with_context(|| format!("`{}` is not a speed", chunk.trim()))
        })
        .collect()
}

fn parse_terrains(text: &str) -> Result<Vec<Terrain>> {
    text.split(',')
        .map(|chunk| {
            chunk
                .trim()
                .parse::<Terrain>()
                .map_err(|error| anyhow::anyhow!(error.to_string()))
        })
        .collect()
}

fn parse_cmd_vel(text: &str) -> Result<CmdVel> {
    let values: Vec<f32> = text
        .split(',')
        .map(|chunk| chunk.trim().parse::<f32>())
        .collect::<std::result::Result<_, _>>()
        .with_context(|| format!("`{text}` is not a `vx,vy,yaw` triple"))?;
    match values.as_slice() {
        [vx, vy, yaw] => Ok(CmdVel {
            vx: *vx,
            vy: *vy,
            yaw: *yaw,
        }),
        _ => bail!("`{text}` must have exactly three values: vx,vy,yaw"),
    }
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

/// Physics backend requested on the command line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BackendChoice {
    /// MuJoCo when the binary was built with it, otherwise kinematic.
    Auto,
    Kinematic,
    Mujoco,
}

fn parse_backend(value: &str) -> std::result::Result<BackendChoice, String> {
    match value.trim().to_ascii_lowercase().as_str() {
        "auto" => Ok(BackendChoice::Auto),
        "kinematic" => Ok(BackendChoice::Kinematic),
        "mujoco" => Ok(BackendChoice::Mujoco),
        other => Err(format!(
            "unknown backend `{other}` (expected auto, kinematic or mujoco)"
        )),
    }
}

fn parse_actuator_mode(value: &str) -> std::result::Result<ActuatorMode, String> {
    value
        .parse::<ActuatorMode>()
        .map_err(|error| error.to_string())
}

fn parse_odom_mode(value: &str) -> std::result::Result<OdomMode, String> {
    OdomMode::parse(value).map_err(|error| error.to_string())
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
        AssetsCommand::Fetch(args) => {
            let models = ModelSelection::parse(&args.models)?;
            let report =
                robospace_core::assets::fetch::fetch(&layout, models, args.motions, args.force)?;
            if json {
                println!("{}", serde_json::to_string_pretty(&report)?);
            } else {
                println!("{}", report.summary());
            }
            Ok(ExitCode::SUCCESS)
        }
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
    checks.push(match layout.verify(ModelSelection::Default, false) {
        Err(error) => Check {
            name: "assets",
            status: Status::Fail,
            detail: error.to_string(),
        },
        Ok(report) if !report.mismatched.is_empty() => Check {
            name: "assets",
            status: Status::Fail,
            detail: format!(
                "{}: {} does not match the pinned sha256, re-run `robospace assets fetch rpo \
                 --force`",
                report.summary(),
                report.mismatched.join(", ")
            ),
        },
        Ok(report) if report.verified == 0 => Check {
            name: "assets",
            status: Status::Warn,
            detail: format!(
                "no bundle under {}; run `robospace assets fetch rpo` so the official walking \
                 policy is available",
                layout.bundle_dir().display()
            ),
        },
        Ok(report) if report.is_ok() => Check {
            name: "assets",
            status: Status::Ok,
            detail: format!(
                "{} (bundle {}, official fallback ready)",
                report.summary(),
                robospace_core::assets::manifest::BUNDLE_ID
            ),
        },
        Ok(report) => Check {
            name: "assets",
            status: Status::Warn,
            detail: format!(
                "{}; run `robospace assets fetch rpo` to complete the bundle",
                report.summary()
            ),
        },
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
