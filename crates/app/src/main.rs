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
use robospace_core::assets::{AssetLayout, ModelSelection};
use robospace_core::boards;
use robospace_core::config::{FallbackAction, RobotConfig};
use robospace_core::policy::{self, ActuatorMode, MotionClip, PolicyRequest, StandController};
use robospace_core::protocol::CmdVel;
use robospace_core::sim::{self, Engine, EngineConfig, RobotModel, Scenario, ScenarioSpec};
use robospace_core::{AppConfig, PdController, Terrain};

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
    /// Real-time factor; 0 runs as fast as possible.
    #[arg(long, default_value_t = 1.0)]
    rtf: f32,
    /// Physics backend: auto, kinematic or mujoco.
    #[arg(long, value_parser = parse_backend, default_value = "auto")]
    backend: BackendChoice,
    /// How joint targets reach the motors: pd-torque or position.
    #[arg(long, value_parser = parse_actuator_mode, default_value = "pd-torque")]
    actuator_mode: ActuatorMode,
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
    /// Re-download even when a file already matches its pinned hash.
    #[arg(long)]
    force: bool,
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
        CliCommand::Sim(args) => run_sim(args, &cli.config, json),
        CliCommand::Bench(_) => not_implemented("bench", "P4", "the batch runner"),
        CliCommand::Record(_) => not_implemented("record", "P4", "the recorder"),
        CliCommand::Replay(_) => not_implemented("replay", "P4", "the recorder"),
        CliCommand::Agent(_) => not_implemented("agent", "P7", "the TCP relay agent"),
    }
}

fn run_sim(args: SimArgs, config_path: &Option<PathBuf>, json: bool) -> Result<ExitCode> {
    match args.command {
        SimCommand::Run(run) => run_scenario(run, config_path, json),
        SimCommand::Up(_) => not_implemented(
            "sim up",
            "P7",
            "vcan/PTY bring-up for an external ROS stack",
        ),
    }
}

fn run_scenario(args: SimRunArgs, config_path: &Option<PathBuf>, json: bool) -> Result<ExitCode> {
    let config = AppConfig::load_or_default(config_path.as_deref())?;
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

    let terrain = sim::terrain::resolve(&layout, args.terrain, args.friction, args.slope)?;
    #[cfg(feature = "mujoco")]
    let mjcf = terrain.path.clone();
    let scenario = Scenario::parse(&args.scenario)?;
    let cmd = match &args.cmd_vel {
        Some(text) => parse_cmd_vel(text)?,
        None => CmdVel::zero(),
    };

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
            if let Some(name) = &args.motion {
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
            if args.motion.is_some() {
                bail!(
                    "`--motion` needs a neural policy, but the run degraded to the standing \
                     controller"
                );
            }
            engine.attach_balance(StandController::new(default_angle));
            engine.set_policy_state(policy_state);
        }
    }

    let report = sim::scenario::run(
        &mut engine,
        &ScenarioSpec {
            name: scenario,
            duration_s: args.duration,
            cmd,
            terrain: args.terrain,
        },
    )?;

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
