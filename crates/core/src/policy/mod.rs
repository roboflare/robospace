//! Policy execution: observation assembly, inference, action shaping and the
//! fallback chain.
//!
//! The modules are ordered the way a tick flows: [`obs`] builds the model
//! input, [`runner`] runs it and shapes the action, [`pd`] turns targets into
//! torque, [`balance`] is the standing fallback, and [`fallback`] decides which
//! of them runs at all.

pub mod balance;
pub mod fallback;
pub mod motion;
pub mod obs;
pub mod pd;
pub mod runner;
#[cfg(feature = "policy")]
pub mod tract_backend;

pub use balance::StandController;
pub use fallback::{PolicyRequest, Resolution, ResolvedPolicy, StandFallback, resolve};
pub use motion::MotionClip;
pub use obs::{ObsAssembler, ObsFrame, ObsInputs};
pub use pd::{ActuatorMode, PdController};
pub use runner::{ModelBackend, PolicyRunner};
