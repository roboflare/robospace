//! Policy execution: observation assembly, inference and the PD loop.
//!
//! Only the controller lives here for now; the ONNX runner, observation
//! assembler and the official-policy fallback land with the policy stage.

pub mod pd;

pub use pd::PdController;
