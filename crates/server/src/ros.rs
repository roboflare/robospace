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
