//! Topic names and the zenoh key expressions that carry them.
//!
//! The ROS 2 zenoh bridge maps a topic `/<name>` to the key expression
//! `<name>`: the leading slash is dropped and nothing is prepended (a bridge
//! started with `namespace: "/bot1"` would prepend `bot1/`). That mapping is
//! the whole contract between the simulator and the ROS side: get it wrong and
//! `ros2 topic echo /odom` prints nothing while everything looks connected.
//! Keeping the table here means the bridge, the tests and the documentation
//! cannot drift apart.
//!
//! The `rt/` scheme belongs to `rmw_zenoh`, a different transport; the bridge
//! does not use it, and publishing there matches no route at all.

/// Prefix the bridge puts in front of every key expression.
///
/// Empty for a bridge without a namespace, which is what the simulator
/// assumes: the namespace is the bridge's business, not the publisher's.
pub const KEY_PREFIX: &str = "";

/// What a topic carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// Simulator to ROS.
    Publish,
    /// ROS to simulator.
    Subscribe,
}

/// One entry of the contract.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TopicSpec {
    /// ROS topic name, with its leading slash.
    pub topic: &'static str,
    /// Message type, as `ros2 topic info` would print it.
    pub message: &'static str,
    pub direction: Direction,
    /// Fixed header frame id, when the message has a header.
    pub frame_id: Option<&'static str>,
}

impl TopicSpec {
    /// The zenoh key expression for this topic.
    pub fn key(&self) -> String {
        key(self.topic)
    }
}

/// The key expression for a ROS topic name: `odom` for `/odom`.
pub fn key(topic: &str) -> String {
    let name = topic.trim_start_matches('/');
    format!("{KEY_PREFIX}{name}")
}

pub const JOINT_STATES: TopicSpec = TopicSpec {
    topic: "/joint_states",
    message: "sensor_msgs/msg/JointState",
    direction: Direction::Publish,
    frame_id: Some("base_link"),
};

pub const IMU_DATA: TopicSpec = TopicSpec {
    topic: "/imu/data",
    message: "sensor_msgs/msg/Imu",
    direction: Direction::Publish,
    frame_id: Some("imu_link"),
};

pub const BATTERY_STATE: TopicSpec = TopicSpec {
    topic: "/battery_state",
    message: "sensor_msgs/msg/BatteryState",
    direction: Direction::Publish,
    frame_id: Some("battery"),
};

pub const ODOM: TopicSpec = TopicSpec {
    topic: "/odom",
    message: "nav_msgs/msg/Odometry",
    direction: Direction::Publish,
    frame_id: Some("odom"),
};

pub const TF: TopicSpec = TopicSpec {
    topic: "/tf",
    message: "tf2_msgs/msg/TFMessage",
    direction: Direction::Publish,
    frame_id: Some("odom"),
};

pub const TELEMETRY: TopicSpec = TopicSpec {
    topic: "/robospace/telemetry",
    message: "std_msgs/msg/String",
    direction: Direction::Publish,
    frame_id: None,
};

pub const CMD_VEL: TopicSpec = TopicSpec {
    topic: "/cmd_vel",
    message: "geometry_msgs/msg/Twist",
    direction: Direction::Subscribe,
    frame_id: None,
};

pub const JOINT_COMMANDS: TopicSpec = TopicSpec {
    topic: "/joint_commands",
    message: "sensor_msgs/msg/JointState",
    direction: Direction::Subscribe,
    frame_id: None,
};

/// Everything the simulator publishes, in the order it is sent.
pub const PUBLISHED: [TopicSpec; 6] = [JOINT_STATES, IMU_DATA, BATTERY_STATE, ODOM, TF, TELEMETRY];

/// Everything the simulator listens to.
pub const SUBSCRIBED: [TopicSpec; 2] = [CMD_VEL, JOINT_COMMANDS];

/// Frame ids the published messages use.
pub mod frames {
    /// Odometry frame; the simulator starts every run at the origin.
    pub const ODOM: &str = "odom";
    /// Body frame the odometry estimate is expressed in.
    pub const BASE: &str = "base_link";
    pub const IMU: &str = "imu_link";
    pub const BATTERY: &str = "battery";
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_topic_maps_to_a_bare_key() {
        for spec in PUBLISHED.iter().chain(SUBSCRIBED.iter()) {
            let key = spec.key();
            assert!(key.starts_with(KEY_PREFIX), "{key}");
            assert!(!key.starts_with('/'), "{key}");
            assert!(!key.contains("//"), "{key}");
            assert!(!key.ends_with('/'), "{key}");
        }
    }

    #[test]
    fn the_bridge_sees_the_names_ros_uses() {
        assert_eq!(ODOM.key(), "odom");
        assert_eq!(IMU_DATA.key(), "imu/data");
        assert_eq!(TELEMETRY.key(), "robospace/telemetry");
        assert_eq!(key("/odom"), "odom");
        assert_eq!(key("odom"), "odom");
    }

    #[test]
    fn the_contract_covers_both_directions() {
        assert_eq!(PUBLISHED.len(), 6);
        assert_eq!(SUBSCRIBED.len(), 2);
        assert!(
            PUBLISHED
                .iter()
                .all(|spec| spec.direction == Direction::Publish)
        );
        assert!(
            SUBSCRIBED
                .iter()
                .all(|spec| spec.direction == Direction::Subscribe)
        );
    }
}
