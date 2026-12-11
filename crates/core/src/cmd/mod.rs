//! Velocity commands: clipping, optional ramping and scripted sources.
//!
//! The engine publishes [`crate::protocol::CmdVel`] from here; the policy reads
//! that published value, so a clip or ramp applied here is exactly what the
//! deploy stack's `/cmd_vel` callback would have produced.

pub mod clip;
pub mod source;

pub use clip::{ClipRange, CmdLimiter, clip_command};
pub use source::VelocitySource;
