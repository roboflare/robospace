//! CAN bus models: frames, a virtual 1 Mbps bus, and the hardware transports.

pub mod bridge;
pub mod frame;
#[cfg(unix)]
pub mod pty;
pub mod tcp;
#[cfg(target_os = "linux")]
pub mod vcan;
pub mod virtual_can;

pub use bridge::{Control, HardwareBridge, Ingest, MotorSlotSpec, OutboundFrame};
pub use frame::{CanFrame, MAX_DLC};
pub use tcp::{RELAY_VERSION, RelayConnection, RelayMessage, RelayServer};
pub use virtual_can::{CanStats, VirtualCan};
