//! Panels around the viewport.
//!
//! Everything is drawn from the latest `Snapshot`; the widgets never own
//! simulation state, they only turn clicks into `Command`s that the app sends
//! through the same host the web API uses.

pub mod controls;
pub mod telemetry_panel;

pub use controls::{ControlState, JointRow};
