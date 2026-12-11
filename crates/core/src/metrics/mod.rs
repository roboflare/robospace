//! Metrics derived from the physics state: gait quality and `/odom`.
//!
//! Nothing here touches the backends; the engine feeds these trackers the
//! snapshot it is about to publish, which keeps the numbers in a report
//! traceable to a tick and makes both modules unit testable without MuJoCo.

pub mod gait;
pub mod odometry;

pub use gait::{GaitMetrics, GaitTracker, body_velocity, wrap_pi, yaw_of};
pub use odometry::{OdomMode, Odometry};
