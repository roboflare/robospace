use std::path::PathBuf;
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
        #[arg(long, default_value_t = 8770)]
        port: u16,
        #[arg(long)]
        web_dir: Option<PathBuf>,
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
        /// Only `roboto-origin` is supported.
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

fn main() -> anyhow::Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "robospace=info".into()),
        )
        .init();
    let cli = Cli::parse();
    let config = cli.config.unwrap_or_else(default_config);
    match cli.command {
        Command::Run { duration } => {
            let mut engine = Engine::open(load_system(&config)?, false)?;
            let steps = (duration * f64::from(engine.rate_hz())).round() as u32;
            for _ in 0..steps.max(1) {
                engine.tick();
            }
            println!("{}", serde_json::to_string_pretty(&engine.snapshot())?);
        }
        Command::Serve { port, web_dir } => {
            let web_dir = web_dir.unwrap_or_else(default_web);
            let runtime = tokio::runtime::Runtime::new()?;
            runtime.block_on(robospace_server::serve(config, port, web_dir))?;
        }
        Command::Doctor => {
            let engine = Engine::open(load_system(&config)?, false)?;
            for line in engine.doctor_lines() {
                println!("{line}");
            }
        }
        Command::Elaborate => {
            let engine = Engine::open(load_system(&config)?, false)?;
            println!("{}", engine.deck());
        }
        Command::Assets { action } => match action {
            AssetAction::Fetch { name } => {
                if name != "roboto-origin" {
                    anyhow::bail!("unknown asset set `{name}` (expected roboto-origin)");
                }
                robospace_core::assets::fetch()?;
                robospace_core::assets::verify_present()?;
                println!("cached {}", robospace_core::assets::cache_dir().display());
            }
        },
        Command::Board { action } => match action {
            BoardAction::Fetch => {
                let path = guest::fetch_image()?;
                println!("{}", path.display());
            }
            BoardAction::Up => {
                let mut engine = Engine::open(load_system(&config)?, true)?;
                engine.board_up()?;
                let snap = engine.snapshot();
                println!(
                    "ssh -i {} -p {} {}",
                    guest_key(),
                    snap.ssh.split(':').next_back().unwrap_or("2222"),
                    snap.ssh
                );
                let period = Duration::from_secs_f64(1.0 / f64::from(engine.rate_hz()));
                loop {
                    engine.tick();
                    thread::sleep(period);
                }
            }
            BoardAction::Exec { command } => {
                if command.is_empty() {
                    anyhow::bail!("board exec needs a command");
                }
                let system = load_system(&config)?;
                let guest_cfg = system
                    .boards
                    .iter()
                    .find_map(|board| board.guest.clone())
                    .ok_or_else(|| anyhow::anyhow!("the system has no guest board"))?;
                guest::ssh_exec(&guest_cfg, &command.join(" "))?;
            }
        },
    }
    Ok(())
}

fn default_config() -> PathBuf {
    let from_source = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../configs/default.yaml");
    let local = PathBuf::from("configs/default.yaml");
    if local.is_file() {
        local
    } else {
        from_source
    }
}

fn default_web() -> PathBuf {
    let from_source = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../web/dist");
    let local = PathBuf::from("web/dist");
    if local.is_dir() {
        local
    } else {
        from_source
    }
}

fn guest_key() -> String {
    guest::key_path().display().to_string()
}
