//! Live simulation host: one engine thread, many readers.
//!
//! The engine is a blocking, fixed-rate loop; axum is async. Rather than
//! spreading `spawn_blocking` calls around, the host owns the engine on a
//! dedicated thread and exposes three cheap handles:
//!
//! * a [`broadcast`] channel of throttled snapshots for WebSocket clients,
//! * a [`watch`] channel with the latest snapshot for `GET /api/snapshot`,
//! * a command channel with a one-shot reply, so `POST /api/command` can report
//!   a rebuild failure instead of silently doing nothing.
//!
//! The thread rebuilds the engine when the request changes (terrain, policy,
//! scenario or seed). Building is the only slow operation (MuJoCo compiles the
//! model, tract loads the ONNX graph), so it happens on the engine thread with
//! the command reply waiting, never on the async runtime.

use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use robospace_core::protocol::{Command, ScenarioAction};
use robospace_core::{CmdVel, Engine, FaultKind, Snapshot, Terrain};
use tokio::sync::mpsc::{self, UnboundedReceiver, UnboundedSender};
use tokio::sync::{broadcast, oneshot, watch};

/// Everything a front end can change about the run.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RunRequest {
    /// Scenario name, e.g. `walk-straight`.
    pub scenario: String,
    /// `None` keeps the scenario's own terrain.
    pub terrain: Option<Terrain>,
    /// Policy spec name inside the asset cache.
    pub spec: Option<String>,
    /// Model file name.
    pub model: Option<String>,
    /// Model index for multi-model specs.
    pub index: Option<usize>,
    /// RNG seed; `None` uses the CLI's.
    pub seed: Option<u64>,
}

impl RunRequest {
    pub fn new(scenario: impl Into<String>) -> Self {
        Self {
            scenario: scenario.into(),
            terrain: None,
            spec: None,
            model: None,
            index: None,
            seed: None,
        }
    }
}

/// Builds an engine for a request.
///
/// Implemented by the CLI, which owns the asset layout, the robot description
/// and the policy fallback chain; the server never touches those directly.
pub trait EngineBuilder: Send + 'static {
    fn build(&mut self, request: &RunRequest) -> Result<Engine, String>;
}

/// How often to publish and whether to stop on its own.
#[derive(Debug, Clone, Copy)]
pub struct HostOptions {
    /// Snapshot publish rate, Hz. 30 keeps the browser smooth without flooding
    /// it; the engine still steps at its own rate.
    pub publish_hz: f32,
    /// Stop after this much simulated time; `None` runs until the user stops.
    pub max_sim_seconds: Option<f32>,
}

impl Default for HostOptions {
    fn default() -> Self {
        Self {
            publish_hz: 30.0,
            max_sim_seconds: None,
        }
    }
}

struct HostCommand {
    command: Command,
    reply: oneshot::Sender<Result<(), String>>,
}

/// Handle to the engine thread. Clone through an `Arc`, never directly.
pub struct SimHost {
    commands: Option<UnboundedSender<HostCommand>>,
    snapshots: broadcast::Sender<Snapshot>,
    latest: watch::Receiver<Snapshot>,
    thread: Option<JoinHandle<()>>,
}

impl SimHost {
    /// Take ownership of `engine` and start stepping it.
    pub fn spawn(
        engine: Engine,
        builder: Box<dyn EngineBuilder>,
        request: RunRequest,
        options: HostOptions,
    ) -> Self {
        let (command_tx, command_rx) = mpsc::unbounded_channel();
        let (snapshot_tx, _) = broadcast::channel(64);
        let (latest_tx, latest_rx) = watch::channel(engine.snapshot().clone());
        let publisher = snapshot_tx.clone();

        let state = HostState {
            last_cmd: engine.cmd(),
            engine,
            builder,
            request,
            paused: false,
        };
        let thread = thread::Builder::new()
            .name("robospace-engine".into())
            .spawn(move || run(state, command_rx, publisher, latest_tx, options))
            .expect("spawning the engine thread");

        Self {
            commands: Some(command_tx),
            snapshots: snapshot_tx,
            latest: latest_rx,
            thread: Some(thread),
        }
    }

    /// A receiver for the throttled snapshot stream.
    pub fn subscribe(&self) -> broadcast::Receiver<Snapshot> {
        self.snapshots.subscribe()
    }

    /// The most recent snapshot, for polling clients.
    pub fn latest(&self) -> Snapshot {
        self.latest.borrow().clone()
    }

    /// Apply a command and wait for the engine thread to acknowledge it.
    pub async fn command(&self, command: Command) -> Result<(), String> {
        let (reply, response) = oneshot::channel();
        let sender = self
            .commands
            .as_ref()
            .ok_or_else(|| "the simulation thread is gone".to_string())?;
        sender
            .send(HostCommand { command, reply })
            .map_err(|_| "the simulation thread is gone".to_string())?;
        response
            .await
            .map_err(|_| "the simulation thread is gone".to_string())?
    }
}

impl Drop for SimHost {
    fn drop(&mut self) {
        // Dropping the command sender disconnects the channel, which is how the
        // engine thread learns to exit.
        drop(self.commands.take());
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

struct HostState {
    engine: Engine,
    builder: Box<dyn EngineBuilder>,
    request: RunRequest,
    /// Last command from the user, re-applied after a rebuild so switching
    /// terrain mid-walk does not stop the robot.
    last_cmd: CmdVel,
    paused: bool,
}

impl HostState {
    fn rebuild(&mut self) -> Result<(), String> {
        let mut engine = self.builder.build(&self.request)?;
        engine.set_cmd(self.last_cmd);
        engine.set_paused(self.paused);
        self.engine = engine;
        Ok(())
    }

    fn reset(&mut self) {
        self.engine.set_error(None);
        let targets = self.engine.default_targets();
        self.engine.reset_pose(targets);
        self.engine.set_cmd(CmdVel::zero());
        self.engine.set_paused(false);
        self.last_cmd = CmdVel::zero();
        self.paused = false;
    }

    fn set_paused(&mut self, paused: bool) {
        self.paused = paused;
        self.engine.set_paused(paused);
    }

    fn apply(&mut self, command: Command) -> Result<(), String> {
        match command {
            Command::CmdVel { vx, vy, yaw } => {
                let cmd = CmdVel { vx, vy, yaw };
                self.engine.set_cmd(cmd);
                self.last_cmd = cmd;
            }
            Command::JointTargets { position } => self.engine.set_targets(position),
            Command::SetPolicy { spec, model, index } => {
                if spec.is_some() {
                    self.request.spec = spec;
                }
                if model.is_some() {
                    self.request.model = model;
                }
                if index.is_some() {
                    self.request.index = index;
                }
                self.rebuild()?;
            }
            Command::SetTerrain { terrain } => {
                self.request.terrain = Some(terrain);
                self.rebuild()?;
            }
            Command::Scenario { action, name } => match action {
                ScenarioAction::Start => {
                    if let Some(name) = name {
                        self.request.scenario = name;
                    }
                    self.paused = false;
                    self.rebuild()?;
                }
                ScenarioAction::Pause | ScenarioAction::Stop => self.set_paused(true),
                ScenarioAction::Resume => self.set_paused(false),
                ScenarioAction::Reset => self.reset(),
            },
            Command::Fault { kind, enabled } => self
                .engine
                .set_fault(kind, enabled)
                .map_err(|error| error.to_string())?,
            Command::Reset { seed } => {
                if let Some(seed) = seed {
                    self.request.seed = Some(seed);
                    self.rebuild()?;
                } else {
                    self.reset();
                }
            }
        }
        Ok(())
    }
}

fn run(
    mut state: HostState,
    mut commands: UnboundedReceiver<HostCommand>,
    snapshots: broadcast::Sender<Snapshot>,
    latest: watch::Sender<Snapshot>,
    options: HostOptions,
) {
    let dt = 1.0 / state.engine.config().rate_hz as f32;
    let publish_period = 1.0 / options.publish_hz.max(1.0);
    let mut publish_acc = 0.0f32;
    let mut next_tick = Instant::now();
    let mut last_heartbeat = Instant::now();

    publish(&state, &snapshots, &latest);

    loop {
        loop {
            match commands.try_recv() {
                Ok(HostCommand { command, reply }) => {
                    let result = state.apply(command);
                    let ok = result.is_ok();
                    let _ = reply.send(result);
                    // Show the effect of the command immediately, even while
                    // paused: the UI should never wait for the next tick.
                    publish(&state, &snapshots, &latest);
                    if ok {
                        next_tick = Instant::now();
                    }
                }
                Err(mpsc::error::TryRecvError::Empty) => break,
                Err(mpsc::error::TryRecvError::Disconnected) => return,
            }
        }

        if !state.paused {
            if let Err(error) = state.engine.step(dt) {
                tracing::error!("engine step failed: {error}");
                state.engine.set_error(Some(error.to_string()));
                state.set_paused(true);
                publish(&state, &snapshots, &latest);
            }

            publish_acc += dt;
            if publish_acc + 1e-9 >= publish_period {
                publish_acc = 0.0;
                publish(&state, &snapshots, &latest);
            }

            // A fall ends the run; the scenario duration ends it too.
            let snapshot = state.engine.snapshot();
            let expired = options
                .max_sim_seconds
                .is_some_and(|limit| snapshot.sim_time >= f64::from(limit));
            if !snapshot.running || expired {
                state.set_paused(true);
                publish(&state, &snapshots, &latest);
            }
        }

        let realtime = state.engine.config().realtime_factor;
        if realtime > 0.0 && !state.paused {
            next_tick += Duration::from_secs_f32(dt / realtime);
            let now = Instant::now();
            if next_tick > now {
                thread::sleep(next_tick - now);
            } else if now.duration_since(next_tick) > Duration::from_millis(200) {
                // Far behind (a rebuild, a scheduler hiccup): do not try to
                // catch up by running a burst of ticks.
                next_tick = now;
            }
        } else if state.paused {
            // Paused: poll for commands without burning a core, but keep a slow
            // heartbeat so clients can tell "stopped" from "connection died".
            thread::sleep(Duration::from_millis(5));
            if last_heartbeat.elapsed() >= Duration::from_secs(1) {
                last_heartbeat = Instant::now();
                publish(&state, &snapshots, &latest);
            }
        }
    }
}

fn publish(
    state: &HostState,
    snapshots: &broadcast::Sender<Snapshot>,
    latest: &watch::Sender<Snapshot>,
) {
    let snapshot = state.engine.snapshot().clone();
    latest.send_replace(snapshot.clone());
    let _ = snapshots.send(snapshot);
}

/// The faults the simulated hardware can express.
pub const SUPPORTED_FAULTS: [FaultKind; 4] = [
    FaultKind::CanDrop,
    FaultKind::CanBusOff,
    FaultKind::ImuDropout,
    FaultKind::BatterySag,
];
