//! HIPNUC HI81 frame. The guest IMU driver checks the sync bytes and CRC.

const SYNC1: u8 = 0x5A;
const SYNC2: u8 = 0xA5;
const TAG: u8 = 0x81;
const PAYLOAD: usize = 104;
pub const FRAME_SIZE: usize = 6 + PAYLOAD;
const ACCEL_SCALE: f32 = 0.004_882_8;
const GYRO_SCALE: f32 = 0.001;

pub fn crc16(data: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &byte in data {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            let next = u32::from(crc) << 1;
            crc = if crc & 0x8000 != 0 {
                (next ^ 0x1021) as u16
            } else {
                next as u16
            };
        }
    }
    crc
}

/// Gyro in rad/s, accel in m/s².
pub fn encode_hi81(gyro: [f32; 3], accel: [f32; 3]) -> [u8; FRAME_SIZE] {
    let mut payload = [0u8; PAYLOAD];
    payload[0] = TAG;
    for (index, value) in gyro.iter().enumerate() {
        put_i16(&mut payload, 12 + index * 2, quantize(*value, GYRO_SCALE));
    }
    for (index, value) in accel.iter().enumerate() {
        put_i16(&mut payload, 18 + index * 2, quantize(*value, ACCEL_SCALE));
    }
    let mut frame = [0u8; FRAME_SIZE];
    frame[0] = SYNC1;
    frame[1] = SYNC2;
    frame[2..4].copy_from_slice(&(PAYLOAD as u16).to_le_bytes());
    let crc = {
        let mut crc = crc16(&frame[0..4]);
        for &byte in &payload {
            crc ^= u16::from(byte) << 8;
            for _ in 0..8 {
                let next = u32::from(crc) << 1;
                crc = if crc & 0x8000 != 0 {
                    (next ^ 0x1021) as u16
                } else {
                    next as u16
                };
            }
        }
        crc
    };
    frame[4..6].copy_from_slice(&crc.to_le_bytes());
    frame[6..].copy_from_slice(&payload);
    frame
}

fn quantize(value: f32, scale: f32) -> i16 {
    (value / scale)
        .round()
        .clamp(f32::from(i16::MIN), f32::from(i16::MAX)) as i16
}

fn put_i16(buf: &mut [u8], offset: usize, value: i16) {
    buf[offset..offset + 2].copy_from_slice(&value.to_le_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frame_starts_with_sync_and_matches_crc() {
        let frame = encode_hi81([0.0, 0.0, 0.1], [0.0, 0.0, 9.81]);
        assert_eq!(&frame[0..2], &[0x5A, 0xA5]);
        assert_eq!(u16::from_le_bytes([frame[2], frame[3]]), 104);
        let mut covered = Vec::from(&frame[0..4]);
        covered.extend_from_slice(&frame[6..]);
        assert_eq!(crc16(&covered), u16::from_le_bytes([frame[4], frame[5]]));
    }
}
