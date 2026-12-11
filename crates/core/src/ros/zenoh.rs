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
    use super::*;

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
}
