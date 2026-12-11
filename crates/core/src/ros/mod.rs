//! ROS 2 transport over zenoh.
//!
//! The simulator needs no ROS installation: it puts CDR payloads on the key
//! expressions a ROS 2 zenoh bridge maps back to DDS topics, and reads the two
//! command topics from the same session. [`contract`] is the single source of
//! truth for the topic names, [`cdr`] the wire format, [`zenoh`] the session.

pub mod cdr;
pub mod contract;
pub mod zenoh;

pub use self::zenoh::{Bridge, RosCommand};
pub use cdr::{JointCommand, Time, Twist};
pub use contract::{Direction, TopicSpec};
