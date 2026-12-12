//! Optional ROS 2 bridge, driven by the same snapshot stream as the browser.
//!
//! The task opens one zenoh session against the ROS 2 zenoh bridge, publishes
//! every snapshot on the six telemetry topics and forwards `/cmd_vel` and
//! `/joint_commands` back into the engine through [`SimHost::command`]. The
//! engine thread never blocks on the network: publishing happens here, on the
//! tokio runtime, and a slow or absent bridge only costs this task.
//!
//! Startup is retried: the simulator usually comes up before the bridge's
//! router, and failing the whole run because the other side was not listening
//! yet would be the wrong trade.

use std::sync::Arc;
use std::time::Duration;

use robospace_core::config::RosConfig;
use robospace_core::protocol::Command;
use robospace_core::ros::{Bridge, RosCommand};
use tokio::sync::broadcast;
use tokio::task::JoinHandle;

use crate::host::SimHost;

/// How often the two command topics are polled when no snapshot arrives.
const COMMAND_POLL: Duration = Duration::from_millis(10);
/// Retry interval while the bridge's router is not reachable.
const RECONNECT: Duration = Duration::from_secs(2);

/// A running bridge task; aborting it on drop stops publishing.
pub struct RosBridge {
    endpoint: String,
    task: JoinHandle<()>,
}

impl RosBridge {
    /// Start publishing in the background. Must be called inside a runtime.
    pub fn spawn(host: Arc<SimHost>, config: &RosConfig) -> Self {
        let endpoint = config.endpoint.clone();
        let task = tokio::spawn(run(host, endpoint.clone()));
        Self { endpoint, task }
    }

    /// The zenoh locator this bridge connects to, for the startup banner.
    pub fn endpoint(&self) -> &str {
        &self.endpoint
    }
}

impl Drop for RosBridge {
    fn drop(&mut self) {
        self.task.abort();
    }
}

async fn run(host: Arc<SimHost>, endpoint: String) {
    let mut snapshots = host.subscribe();
    // A bridge that is not running is the normal case for a simulator, so the
    // first failure is worth a warning and the rest are not: repeating it every
    // two seconds would bury everything else in the log.
    let mut announced = false;
    loop {
        let mut bridge = match Bridge::open(&endpoint).await {
            Ok(bridge) => {
                tracing::info!("ROS bridge connected to {endpoint}");
                bridge
            }
            Err(error) => {
                if announced {
                    tracing::debug!("ROS bridge: {error}; retrying");
                } else {
                    announced = true;
                    tracing::warn!(
                        "ROS bridge: {error}; retrying every {} s until it answers",
                        RECONNECT.as_secs()
                    );
                }
                tokio::time::sleep(RECONNECT).await;
                continue;
            }
        };

        // A fixed-rate tick keeps the command topics polled while the engine is
        // paused and no snapshot is flowing.
        let mut poll = tokio::time::interval(COMMAND_POLL);
        poll.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);

        loop {
            tokio::select! {
                snapshot = snapshots.recv() => match snapshot {
                    Ok(snapshot) => {
                        if let Err(error) = bridge.publish(&snapshot).await {
                            tracing::warn!("publishing a snapshot to ROS: {error}");
                        }
                    }
                    Err(broadcast::error::RecvError::Lagged(skipped)) => {
                        tracing::warn!("ROS bridge fell {skipped} snapshots behind");
                    }
                    // The host is gone, and so is the run.
                    Err(broadcast::error::RecvError::Closed) => return,
                },
                _ = poll.tick() => {}
            }
            // Drained outside the `select!`: both branches would borrow the
            // bridge mutably at the same time.
            drain(&host, &mut bridge).await;
        }
    }
}

/// Forward every waiting command into the engine, in arrival order.
async fn drain(host: &SimHost, bridge: &mut Bridge) {
    loop {
        match bridge.recv() {
            Ok(Some(RosCommand::CmdVel(cmd))) => {
                let command = Command::CmdVel {
                    vx: cmd.vx,
                    vy: cmd.vy,
                    yaw: cmd.yaw,
                };
                if let Err(error) = host.command(command).await {
                    tracing::warn!("forwarding /cmd_vel: {error}");
                }
            }
            Ok(Some(RosCommand::JointTargets(position))) => {
                if let Err(error) = host.command(Command::JointTargets { position }).await {
                    tracing::warn!("forwarding /joint_commands: {error}");
                }
            }
            Ok(None) => return,
            // The sample is consumed either way; keep draining.
            Err(error) => tracing::warn!("decoding a ROS command: {error}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::net::TcpListener;
    use std::sync::Arc;
    use std::time::{Duration, Instant};

    use robospace_core::assets::{AssetLayout, ModelSelection};
    use robospace_core::protocol::Snapshot;
    use robospace_core::ros::cdr;
    use robospace_core::ros::contract;
    use robospace_core::ros::zenoh::vendor::{self, Config};
    use robospace_core::sim::{self, Engine, EngineConfig, RobotModel, TerrainSpec};
    use robospace_core::{JOINT_COUNT, JOINT_NAMES, PdController, PolicySpec, RobotConfig};

    use super::*;
    use crate::host::{EngineBuilder, HostOptions, RunRequest};

    /// The same pinned bundle the API integration tests need to build an engine.
    struct Fixture {
        layout: AssetLayout,
        robot: RobotModel,
        controller: PdController,
        terrain: TerrainSpec,
    }

    impl Fixture {
        fn load() -> Option<Self> {
            let layout = AssetLayout::discover();
            let installed = layout
                .verify(ModelSelection::Default, false)
                .map(|report| report.is_ok())
                .unwrap_or(false);
            if !installed {
                eprintln!(
                    "skipping ROS bridge tests: no verified bundle under {}; \
                     run `robospace assets fetch rpo` first",
                    layout.root().display()
                );
                return None;
            }
            let bundle = layout.bundle_dir();
            let robot_config = RobotConfig::load(bundle.join("robot.yaml")).expect("robot.yaml");
            let robot = RobotModel::load(&bundle.join("description/urdf/rpo.urdf"), &robot_config)
                .expect("rpo.urdf");
            let spec = PolicySpec::load(bundle.join("configs/default.yaml")).expect("spec");
            let controller = PdController::from_spec(&spec, &robot).expect("PD gains");
            let terrain = sim::terrain::resolve(&layout, robospace_core::Terrain::Flat, None, None)
                .expect("terrain");
            Some(Self {
                layout,
                robot,
                controller,
                terrain,
            })
        }

        fn engine(&self, realtime_factor: f32) -> Engine {
            Engine::new(
                self.robot.clone(),
                self.controller.clone(),
                self.terrain.clone(),
                EngineConfig {
                    realtime_factor,
                    ..EngineConfig::default()
                },
            )
            .expect("kinematic engine")
        }

        fn host(self: &Arc<Self>, publish_hz: f32, realtime_factor: f32) -> Arc<SimHost> {
            Arc::new(SimHost::spawn(
                self.engine(realtime_factor),
                Box::new(Builder {
                    fixture: self.clone(),
                }),
                RunRequest::new("stand"),
                HostOptions {
                    publish_hz,
                    max_sim_seconds: None,
                },
            ))
        }
    }

    struct Builder {
        fixture: Arc<Fixture>,
    }

    impl EngineBuilder for Builder {
        fn build(&mut self, request: &RunRequest) -> Result<Engine, String> {
            let terrain = match request.terrain {
                Some(terrain) => sim::terrain::resolve(&self.fixture.layout, terrain, None, None)
                    .map_err(|error| error.to_string())?,
                None => self.fixture.terrain.clone(),
            };
            Ok(Engine::new(
                self.fixture.robot.clone(),
                self.fixture.controller.clone(),
                terrain,
                EngineConfig {
                    realtime_factor: 0.0,
                    ..EngineConfig::default()
                },
            )
            .expect("kinematic engine"))
        }
    }

    /// A zenoh peer on a free loopback port. Multicast is off, so the tests
    /// cannot see each other's sessions.
    async fn open_peer() -> (vendor::Session, String) {
        let listener = TcpListener::bind("127.0.0.1:0").expect("a free TCP port");
        let port = listener.local_addr().expect("the chosen port").port();
        drop(listener);

        let endpoint = format!("tcp/127.0.0.1:{port}");
        let mut config = Config::default();
        config.insert_json5("mode", "\"peer\"").expect("peer mode");
        config
            .insert_json5("connect/endpoints", "[]")
            .expect("no outbound connections");
        let listen = serde_json::to_string(&[endpoint.as_str()]).expect("a listen endpoint");
        config
            .insert_json5("listen/endpoints", &listen)
            .expect("a listen endpoint");
        config
            .insert_json5("scouting/multicast/enabled", "false")
            .expect("no multicast scouting");
        let session = vendor::open(config)
            .await
            .expect("an in-process zenoh peer");
        (session, endpoint)
    }

    /// Wait until declarations have crossed the wire before sending commands
    /// the other way: `Bridge::open` only acknowledges local declarations.
    async fn handshake(
        subscriber: &vendor::pubsub::Subscriber<
            vendor::handlers::FifoChannelHandler<vendor::sample::Sample>,
        >,
    ) {
        let sample = subscriber
            .handler()
            .recv_timeout(Duration::from_secs(5))
            .expect("a live readiness channel")
            .expect("a snapshot from the bridge");
        assert!(
            contract::PUBLISHED
                .iter()
                .any(|spec| spec.key() == sample.key_expr().to_string())
        );
    }

    fn joint_command(targets: [f32; JOINT_COUNT]) -> Vec<u8> {
        let names: Vec<&str> = JOINT_NAMES.to_vec();
        let values: Vec<f64> = targets.iter().map(|value| f64::from(*value)).collect();
        let zeros = vec![0.0; JOINT_COUNT];
        cdr::joint_state(
            cdr::Time::default(),
            contract::frames::BASE,
            &names,
            &values,
            &zeros,
            &zeros,
        )
        .expect("a complete JointState")
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn drain_forwards_commands_and_keeps_going_after_bad_payloads() {
        let Some(fixture) = Fixture::load() else {
            return;
        };
        let fixture = Arc::new(fixture);
        let host = fixture.host(200.0, 0.0);
        let (peer, endpoint) = open_peer().await;
        let ready = peer
            .declare_subscriber("**")
            .await
            .expect("readiness subscriber");
        let mut bridge = Bridge::open(&endpoint).await.expect("a client bridge");

        assert_eq!(
            bridge
                .publish(&Snapshot::default())
                .await
                .expect("six messages"),
            6
        );
        handshake(&ready).await;
        drop(ready);
        // No command is queued yet: this exercises the empty drain path.
        drain(&host, &mut bridge).await;

        // A truncated Twist is consumed and counted, not fatal.
        peer.put(contract::CMD_VEL.key(), cdr::CDR_LE.to_vec())
            .await
            .expect("a malformed cmd_vel");
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            drain(&host, &mut bridge).await;
            if bridge.errors() > 0 {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "the bad payload was never drained"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert_eq!(bridge.errors(), 1);

        // A valid Twist is forwarded to the engine.
        let twist = cdr::twist([0.2, 0.0, 0.0], [0.0, 0.0, 0.1]).expect("a valid Twist");
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            peer.put(contract::CMD_VEL.key(), twist.clone())
                .await
                .expect("cmd_vel");
            drain(&host, &mut bridge).await;
            if host.latest().cmd.vx > 0.02 {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "cmd_vel never reached the engine"
            );
            tokio::time::sleep(Duration::from_millis(50)).await;
        }

        // The kinematic engine has no policy attached here, so joint targets
        // stay put once applied; no pause is needed to observe them.
        let targets = [0.05; JOINT_COUNT];
        let expected = fixture.controller.clamp(targets);
        let joint_state = joint_command(targets);
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            peer.put(contract::JOINT_COMMANDS.key(), joint_state.clone())
                .await
                .expect("joint_commands");
            drain(&host, &mut bridge).await;
            if host.latest().joints.target == expected {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "joint targets never reached the engine"
            );
            tokio::time::sleep(Duration::from_millis(100)).await;
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_spawned_bridge_publishes_snapshots_and_forwards_commands() {
        let Some(fixture) = Fixture::load() else {
            return;
        };
        let fixture = Arc::new(fixture);
        let (peer, endpoint) = open_peer().await;
        let telemetry = peer
            .declare_subscriber("**")
            .await
            .expect("a telemetry subscriber");
        let host = fixture.host(10.0, 1.0);
        let config = RosConfig {
            endpoint: endpoint.clone(),
            ..RosConfig::default()
        };

        let bridge = RosBridge::spawn(host.clone(), &config);
        assert_eq!(bridge.endpoint(), endpoint.as_str());
        // The first sample proves the spawned task connected and published.
        let sample = telemetry
            .handler()
            .recv_timeout(Duration::from_secs(5))
            .expect("a live telemetry channel")
            .expect("a telemetry sample");
        drop(telemetry);
        assert!(
            contract::PUBLISHED
                .iter()
                .any(|spec| spec.key() == sample.key_expr().to_string())
        );

        let twist = cdr::twist([0.2, 0.0, 0.0], [0.0, 0.0, 0.1]).expect("a valid Twist");
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            peer.put(contract::CMD_VEL.key(), twist.clone())
                .await
                .expect("cmd_vel");
            if host.latest().cmd.vx > 0.02 {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "cmd_vel never reached the engine"
            );
            tokio::time::sleep(Duration::from_millis(50)).await;
        }

        let targets = [0.05; JOINT_COUNT];
        let expected = fixture.controller.clamp(targets);
        let joint_state = joint_command(targets);
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            peer.put(contract::JOINT_COMMANDS.key(), joint_state.clone())
                .await
                .expect("joint_commands");
            if host.latest().joints.target == expected {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "joint targets never reached the engine"
            );
            tokio::time::sleep(Duration::from_millis(100)).await;
        }

        drop(bridge);
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_snapshot_flood_does_not_stop_the_spawned_task() {
        let Some(fixture) = Fixture::load() else {
            return;
        };
        let fixture = Arc::new(fixture);
        let (_peer, endpoint) = open_peer().await;
        let host = fixture.host(100_000.0, 0.0);
        let config = RosConfig {
            endpoint,
            ..RosConfig::default()
        };

        let bridge = RosBridge::spawn(host.clone(), &config);
        // The engine publishes as fast as the CPU allows while the bridge
        // publishes over the network, so the broadcast receiver falls behind.
        tokio::time::sleep(Duration::from_millis(200)).await;
        drop(bridge);
        host.command(robospace_core::protocol::Command::CmdVel {
            vx: 0.0,
            vy: 0.0,
            yaw: 0.0,
        })
        .await
        .expect("the host is still alive after a snapshot flood");
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn spawn_retries_when_the_endpoint_cannot_be_opened() {
        let Some(fixture) = Fixture::load() else {
            return;
        };
        let fixture = Arc::new(fixture);
        let host = fixture.host(30.0, 0.0);
        let config = RosConfig {
            endpoint: "not a locator".to_string(),
            ..RosConfig::default()
        };

        let bridge = RosBridge::spawn(host, &config);
        assert_eq!(bridge.endpoint(), "not a locator");
        // Let the first failure warn and the second one take the quiet retry
        // path; both are normal when the router starts after the simulator.
        tokio::time::sleep(RECONNECT + Duration::from_millis(100)).await;
        drop(bridge);
    }
}
