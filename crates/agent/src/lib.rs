//! TCP relay agent for a real RDK X5.
//!
//! Placeholder crate created in P0 so the workspace layout is final. In P7 this
//! becomes the `robospace-agent` binary: it accepts `postcard`-encoded CAN and
//! HIPNUC frames from the simulator over TCP and replays them on the real
//! SocketCAN interfaces and serial port, so the deploy stack runs unmodified on
//! hardware while physics runs on a workstation.
