//! Classical CAN frame, independent of the transport that carries it.

use serde::{Deserialize, Serialize};

/// Maximum payload of a classical CAN frame.
pub const MAX_DLC: usize = 8;

/// One classical CAN frame.
///
/// The same type is used for the virtual bus, SocketCAN (`can0`), the TCP agent
/// and the recorder, so a frame captured in one place replays everywhere.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct CanFrame {
    /// 11-bit standard or 29-bit extended identifier.
    pub id: u32,
    pub data: [u8; MAX_DLC],
    /// Payload length, `0..=8`.
    pub dlc: u8,
    /// Bus time in microseconds; set by the transport.
    pub timestamp_us: u64,
}

impl CanFrame {
    /// Build a frame; `dlc` is clamped to [`MAX_DLC`].
    pub fn new(id: u32, data: [u8; MAX_DLC], dlc: u8) -> Self {
        Self {
            id,
            data,
            dlc: dlc.min(MAX_DLC as u8),
            timestamp_us: 0,
        }
    }

    /// Build a frame from a slice, padding the rest with zeros.
    pub fn from_payload(id: u32, payload: &[u8]) -> Self {
        let mut data = [0u8; MAX_DLC];
        let length = payload.len().min(MAX_DLC);
        data[..length].copy_from_slice(&payload[..length]);
        Self::new(id, data, length as u8)
    }

    pub fn payload(&self) -> &[u8] {
        &self.data[..usize::from(self.dlc).min(MAX_DLC)]
    }

    /// True when the identifier needs the 29-bit format.
    pub const fn is_extended(&self) -> bool {
        self.id > 0x7FF
    }

    /// Bit length on the wire, including inter-frame spacing.
    ///
    /// `47 + 8 * dlc` for a standard frame with 8 data bytes (111 bits, i.e.
    /// 111 µs at 1 Mbps), plus 20 bits for the extended identifier. Bit
    /// stuffing is not modelled.
    pub const fn wire_bits(&self) -> u32 {
        let overhead = if self.is_extended() { 67 } else { 47 };
        overhead + 8 * self.dlc as u32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clamps_dlc_and_slices_payload() {
        let frame = CanFrame::from_payload(1, &[1, 2, 3, 4, 5, 6, 7, 8, 9, 10]);
        assert_eq!(frame.dlc, 8);
        assert_eq!(frame.payload(), &[1, 2, 3, 4, 5, 6, 7, 8]);

        let short = CanFrame::from_payload(1, &[0xAA, 0xBB]);
        assert_eq!(short.dlc, 2);
        assert_eq!(short.payload(), &[0xAA, 0xBB]);
        assert_eq!(short.data[2..], [0; 6]);
    }

    #[test]
    fn computes_wire_bits() {
        let standard = CanFrame::from_payload(0x10, &[0u8; 8]);
        assert_eq!(standard.wire_bits(), 111);
        assert!(!standard.is_extended());

        let extended = CanFrame::from_payload(0x1234_5678, &[0u8; 8]);
        assert!(extended.is_extended());
        assert_eq!(extended.wire_bits(), 131);
    }
}
