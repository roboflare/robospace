//! CAN bus models: frames, a virtual 1 Mbps bus, and later SocketCAN/PTY.

pub mod frame;
pub mod virtual_can;

pub use frame::{CanFrame, MAX_DLC};
pub use virtual_can::{CanStats, VirtualCan};
