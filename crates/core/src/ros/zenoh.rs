//! The zenoh session and the message mapping.
//!
//! The ROS 2 zenoh bridge turns key expressions back into DDS topics, so this
//! module only has to put CDR payloads on `rt/<topic>` and read the two
//! command topics back. The session is opened in client mode against the
//! bridge's router: no multicast scouting, because a simulator that publishes
//! odometry should not silently join every zenoh network on the machine.

use ::zenoh::Session;
use ::zenoh::handlers::FifoChannelHandler;
use ::zenoh::pubsub::{Publisher, Subscriber};
use ::zenoh::sample::Sample;

/// The zenoh API, re-exported so downstream test modules can drive an
/// in-process peer without declaring a second copy of the transport.
#[doc(hidden)]
pub use ::zenoh as vendor;

use super::cdr::{self, Time};
use super::contract::{self, TopicSpec};
use crate::protocol::{CmdVel, Snapshot};
use crate::{Error, JOINT_COUNT, JOINT_NAMES, Result};

type DefaultSubscriber = Subscriber<FifoChannelHandler<Sample>>;

/// A command that arrived from ROS.
#[derive(Debug, Clone, PartialEq)]
pub enum RosCommand {
    /// `/cmd_vel`, base velocity in the body frame.
    CmdVel(CmdVel),
    /// `/joint_commands`, position targets in canonical joint order.
    JointTargets([f32; JOINT_COUNT]),
}

/// One open bridge: publishers for the telemetry, subscribers for the commands.
pub struct Bridge {
    publishers: Vec<Publisher<'static>>,
    cmd_vel: DefaultSubscriber,
    joint_commands: DefaultSubscriber,
    /// Held only so it outlives the publishers and subscribers declared from
    /// it; nothing reads it.
    _session: Session,
    /// Payloads that could not be built or decoded, for the status line.
    errors: u64,
}

impl Bridge {
    /// Open a session against the bridge's router at `endpoint`.
    ///
    /// `endpoint` uses zenoh's locator form, e.g. `tcp/127.0.0.1:7447`.
    pub async fn open(endpoint: &str) -> Result<Self> {
        let mut config = ::zenoh::Config::default();
        config
            .insert_json5("mode", "\"client\"")
            .map_err(|error| Error::Ros(format!("zenoh client mode: {error}")))?;
        let endpoints = serde_json::to_string(&[endpoint])?;
        config
            .insert_json5("connect/endpoints", &endpoints)
            .map_err(|error| Error::Ros(format!("zenoh endpoint {endpoint}: {error}")))?;
        config
            .insert_json5("scouting/multicast/enabled", "false")
            .map_err(|error| Error::Ros(format!("zenoh scouting: {error}")))?;

        let session = ::zenoh::open(config)
            .await
            .map_err(|error| Error::Ros(format!("opening zenoh at {endpoint}: {error}")))?;

        let mut publishers = Vec::with_capacity(contract::PUBLISHED.len());
        for spec in contract::PUBLISHED {
            publishers.push(declare_publisher(&session, spec).await?);
        }
        let cmd_vel = declare_subscriber(&session, contract::CMD_VEL).await?;
        let joint_commands = declare_subscriber(&session, contract::JOINT_COMMANDS).await?;

        Ok(Self {
            publishers,
            cmd_vel,
            joint_commands,
            _session: session,
            errors: 0,
        })
    }

    /// Payloads dropped because they could not be built or decoded.
    pub fn errors(&self) -> u64 {
        self.errors
    }

    /// Publish every message of one snapshot; returns how many went out.
    ///
    /// A message that cannot be built (a frame id with a NUL, a string that is
    /// too long) is counted and skipped: one bad field must not take the whole
    /// bridge down while the robot is walking.
    pub async fn publish(&mut self, snapshot: &Snapshot) -> Result<usize> {
        let stamp = Time::from_seconds(snapshot.sim_time);
        let names: Vec<&str> = JOINT_NAMES.to_vec();

        let position: Vec<f64> = snapshot
            .joints
            .position
            .iter()
            .map(|v| f64::from(*v))
            .collect();
        let velocity: Vec<f64> = snapshot
            .joints
            .velocity
            .iter()
            .map(|v| f64::from(*v))
            .collect();
        let effort: Vec<f64> = snapshot
            .joints
            .torque
            .iter()
            .map(|v| f64::from(*v))
            .collect();

        let messages = [
            cdr::joint_state(
                stamp,
                contract::frames::BASE,
                &names,
                &position,
                &velocity,
                &effort,
            ),
            cdr::imu(stamp, contract::frames::IMU, &snapshot.imu),
            cdr::battery_state(stamp, contract::frames::BATTERY, &snapshot.power),
            cdr::odometry(
                stamp,
                contract::frames::ODOM,
                contract::frames::BASE,
                [
                    f64::from(snapshot.odom.position[0]),
                    f64::from(snapshot.odom.position[1]),
                    f64::from(snapshot.base.pose.position[2]),
                ],
                f64::from(snapshot.odom.yaw),
                snapshot.base.lin_vel.map(f64::from),
                snapshot.base.ang_vel.map(f64::from),
            ),
            cdr::tf_message(
                stamp,
                contract::frames::ODOM,
                contract::frames::BASE,
                [
                    f64::from(snapshot.odom.position[0]),
                    f64::from(snapshot.odom.position[1]),
                    f64::from(snapshot.base.pose.position[2]),
                ],
                yaw_quaternion(f64::from(snapshot.odom.yaw)),
            ),
            cdr::string(&serde_json::to_string(snapshot)?),
        ];

        let mut sent = 0;
        for (publisher, message) in self.publishers.iter().zip(messages) {
            match message {
                Ok(bytes) => {
                    // `put` returns a builder; awaiting it sends the sample.
                    match publisher.put(bytes).await {
                        Ok(()) => sent += 1,
                        Err(error) => {
                            self.errors += 1;
                            tracing::warn!("zenoh publish on {}: {error}", publisher.key_expr());
                        }
                    }
                }
                Err(error) => {
                    self.errors += 1;
                    tracing::warn!("building a ROS message: {error}");
                }
            }
        }
        Ok(sent)
    }

    /// Take one command that is already waiting, without blocking.
    pub fn recv(&mut self) -> Result<Option<RosCommand>> {
        if let Some(sample) = self.cmd_vel.handler().try_recv().ok().flatten() {
            let bytes = sample.payload().to_bytes();
            return match cdr::decode_twist(&bytes) {
                Ok(twist) => Ok(Some(RosCommand::CmdVel(CmdVel {
                    vx: twist.linear[0] as f32,
                    vy: twist.linear[1] as f32,
                    yaw: twist.angular[2] as f32,
                }))),
                Err(error) => {
                    self.errors += 1;
                    Err(error)
                }
            };
        }
        if let Some(sample) = self.joint_commands.handler().try_recv().ok().flatten() {
            let bytes = sample.payload().to_bytes();
            return match joint_targets(&cdr::decode_joint_state(&bytes)?) {
                Ok(targets) => Ok(Some(RosCommand::JointTargets(targets))),
                Err(error) => {
                    self.errors += 1;
                    Err(error)
                }
            };
        }
        Ok(None)
    }
}

/// A quaternion for a rotation of `yaw` about Z, in `x, y, z, w` order.
fn yaw_quaternion(yaw: f64) -> [f64; 4] {
    let (sin, cos) = (yaw * 0.5).sin_cos();
    [0.0, 0.0, sin, cos]
}

/// Turn a named joint command into the canonical array.
///
/// A partial command is rejected rather than applied: writing a few joints and
/// leaving the rest at their previous targets would silently bend the robot.
fn joint_targets(command: &cdr::JointCommand) -> Result<[f32; JOINT_COUNT]> {
    let mut targets = [0.0f32; JOINT_COUNT];
    let mut seen = [false; JOINT_COUNT];
    for (name, value) in command.name.iter().zip(command.position.iter()) {
        let Some(index) = JOINT_NAMES.iter().position(|known| known == name) else {
            return Err(Error::Ros(format!(
                "`/joint_commands` names unknown joint `{name}`"
            )));
        };
        targets[index] = *value as f32;
        seen[index] = true;
    }
    if let Some(missing) = seen.iter().position(|found| !found) {
        return Err(Error::Ros(format!(
            "`/joint_commands` left joint `{}` out; a partial command is not applied",
            JOINT_NAMES[missing]
        )));
    }
    Ok(targets)
}

async fn declare_publisher(session: &Session, spec: TopicSpec) -> Result<Publisher<'static>> {
    let key = spec.key();
    session
        .declare_publisher(key.clone())
        .await
        .map_err(|error| Error::Ros(format!("declaring a publisher on {key}: {error}")))
}

async fn declare_subscriber(session: &Session, spec: TopicSpec) -> Result<DefaultSubscriber> {
    let key = spec.key();
    session
        .declare_subscriber(key.clone())
        .await
        .map_err(|error| Error::Ros(format!("subscribing to {key}: {error}")))
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;
    use std::net::TcpListener;
    use std::time::Duration;

    use super::*;

    /// A zenoh peer listening on a free loopback TCP port, plus its locator.
    ///
    /// Multicast scouting is off, so the peer only sees sessions that connect
    /// to this one explicit endpoint; parallel tests cannot cross-talk.
    async fn open_peer() -> (Session, String) {
        let listener = TcpListener::bind("127.0.0.1:0").expect("a free TCP port");
        let port = listener.local_addr().expect("the chosen port").port();
        drop(listener);

        let endpoint = format!("tcp/127.0.0.1:{port}");
        let mut config = ::zenoh::Config::default();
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
        let session = ::zenoh::open(config)
            .await
            .expect("an in-process zenoh peer");
        (session, endpoint)
    }

    /// Poll `recv` until a command arrives, without blocking the runtime.
    async fn wait_for_command(bridge: &mut Bridge) -> RosCommand {
        let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
        loop {
            match bridge.recv().expect("a decodable command") {
                Some(command) => return command,
                None => {
                    assert!(
                        tokio::time::Instant::now() < deadline,
                        "no ROS command within five seconds"
                    );
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            }
        }
    }

    /// Poll `recv` until a bad payload is reported.
    async fn wait_for_error(bridge: &mut Bridge) -> String {
        let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
        loop {
            match bridge.recv() {
                Err(error) => return error.to_string(),
                Ok(None) => {
                    assert!(
                        tokio::time::Instant::now() < deadline,
                        "no invalid ROS command within five seconds"
                    );
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
                Ok(Some(command)) => panic!("unexpected command: {command:?}"),
            }
        }
    }

    #[test]
    fn a_yaw_becomes_a_z_rotation() {
        let rotation = yaw_quaternion(std::f64::consts::FRAC_PI_2);
        assert!((rotation[2] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-9);
        assert!((rotation[3] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-9);
        assert_eq!(rotation[0], 0.0);
        assert_eq!(rotation[1], 0.0);
    }

    #[test]
    fn a_complete_joint_command_maps_onto_the_canonical_order() {
        let command = cdr::JointCommand {
            name: JOINT_NAMES
                .iter()
                .rev()
                .map(|name| name.to_string())
                .collect(),
            position: (0..JOINT_COUNT).rev().map(|index| index as f64).collect(),
        };
        let targets = joint_targets(&command).expect("complete command");
        for (index, value) in targets.iter().enumerate() {
            assert_eq!(*value, index as f32);
        }
    }

    #[test]
    fn a_partial_joint_command_is_rejected() {
        let command = cdr::JointCommand {
            name: vec![JOINT_NAMES[0].to_string()],
            position: vec![0.5],
        };
        let error = joint_targets(&command).unwrap_err().to_string();
        assert!(error.contains("partial"), "{error}");
    }

    #[test]
    fn an_unknown_joint_is_rejected() {
        let mut name: Vec<String> = JOINT_NAMES.iter().map(|name| name.to_string()).collect();
        name[0] = "left_elbow".to_string();
        let command = cdr::JointCommand {
            name,
            position: vec![0.0; JOINT_COUNT],
        };
        let error = joint_targets(&command).unwrap_err().to_string();
        assert!(error.contains("unknown joint"), "{error}");
    }

    #[tokio::test]
    async fn a_malformed_endpoint_is_rejected_before_a_session_opens() {
        let error = match Bridge::open("not a locator").await {
            Ok(_) => panic!("a malformed endpoint must not open a session"),
            Err(error) => error.to_string(),
        };
        assert!(error.contains("zenoh"), "{error}");
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_bridge_publishes_every_telemetry_topic_to_a_peer() {
        let (peer, endpoint) = open_peer().await;
        let telemetry = peer
            .declare_subscriber("**")
            .await
            .expect("a telemetry subscriber");
        let mut bridge = Bridge::open(&endpoint).await.expect("a client bridge");
        assert_eq!(bridge.errors(), 0);
        assert_eq!(bridge.recv().expect("no commands yet"), None);

        let snapshot = Snapshot::default();
        assert_eq!(bridge.publish(&snapshot).await.expect("six messages"), 6);
        assert_eq!(bridge.errors(), 0);

        let mut actual = BTreeSet::new();
        for _ in contract::PUBLISHED {
            let sample = telemetry
                .handler()
                .recv_timeout(Duration::from_secs(5))
                .expect("a live telemetry channel")
                .expect("a telemetry sample");
            actual.insert(sample.key_expr().to_string());
        }
        let expected: BTreeSet<String> = contract::PUBLISHED.iter().map(TopicSpec::key).collect();
        assert_eq!(actual, expected);
        assert!(actual.contains(&contract::TELEMETRY.key()));
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_bridge_decodes_commands_and_counts_bad_payloads() {
        let (peer, endpoint) = open_peer().await;
        let ready = peer
            .declare_subscriber("**")
            .await
            .expect("a readiness subscriber");
        let mut bridge = Bridge::open(&endpoint).await.expect("a client bridge");

        // `Bridge::open` returns once the client session is declared locally;
        // wait for one sample to see that declarations have crossed the wire
        // before sending commands the other way.
        assert_eq!(
            bridge
                .publish(&Snapshot::default())
                .await
                .expect("a handshake snapshot"),
            6
        );
        ready
            .handler()
            .recv_timeout(Duration::from_secs(5))
            .expect("a live readiness channel")
            .expect("a handshake sample");

        let twist = cdr::twist([0.25, -0.5, 0.75], [0.1, 0.2, 1.0]).expect("a valid Twist");
        peer.put(contract::CMD_VEL.key(), twist)
            .await
            .expect("cmd_vel to be published");
        assert_eq!(
            wait_for_command(&mut bridge).await,
            RosCommand::CmdVel(CmdVel {
                vx: 0.25,
                vy: -0.5,
                yaw: 1.0,
            })
        );

        let joint_names: Vec<String> = JOINT_NAMES.iter().map(|name| name.to_string()).collect();
        let name_refs: Vec<&str> = joint_names.iter().map(String::as_str).collect();
        let positions: Vec<f64> = (0..JOINT_COUNT).map(|index| index as f64 / 100.0).collect();
        let zeros = vec![0.0; JOINT_COUNT];
        let joint_state = cdr::joint_state(
            Time::default(),
            contract::frames::BASE,
            &name_refs,
            &positions,
            &zeros,
            &zeros,
        )
        .expect("a valid JointState");
        peer.put(contract::JOINT_COMMANDS.key(), joint_state)
            .await
            .expect("joint_commands to be published");
        let targets: [f32; JOINT_COUNT] = positions
            .iter()
            .map(|value| *value as f32)
            .collect::<Vec<_>>()
            .try_into()
            .expect("one value per joint");
        assert_eq!(
            wait_for_command(&mut bridge).await,
            RosCommand::JointTargets(targets)
        );
        assert_eq!(bridge.recv().expect("no queued commands"), None);

        // A truncated Twist reaches the decoder, which reports it and bumps
        // the counter rather than taking the bridge down.
        peer.put(contract::CMD_VEL.key(), cdr::CDR_LE.to_vec())
            .await
            .expect("a malformed cmd_vel to be published");
        let error = wait_for_error(&mut bridge).await;
        assert!(error.contains("CDR payload"), "{error}");
        assert_eq!(bridge.errors(), 1);

        // An unknown joint name decodes, but the complete command is rejected
        // by `joint_targets` and counted too.
        let mut bad_names: Vec<String> = JOINT_NAMES.iter().map(|name| name.to_string()).collect();
        bad_names[0] = "left_elbow".to_string();
        let bad_refs: Vec<&str> = bad_names.iter().map(String::as_str).collect();
        let joint_state = cdr::joint_state(
            Time::default(),
            contract::frames::BASE,
            &bad_refs,
            &[0.0; JOINT_COUNT],
            &zeros,
            &zeros,
        )
        .expect("a JointState with an unknown name");
        peer.put(contract::JOINT_COMMANDS.key(), joint_state)
            .await
            .expect("joint_commands to be published");
        let error = wait_for_error(&mut bridge).await;
        assert!(error.contains("unknown joint"), "{error}");
        assert_eq!(bridge.errors(), 2);
    }
}
