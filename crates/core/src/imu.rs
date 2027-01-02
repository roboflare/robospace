//! HIPNUC HI91 frame. The guest IMU driver checks the sync bytes and CRC.

const SYNC1: u8 = 0x5A;
const SYNC2: u8 = 0xA5;
const TAG: u8 = 0x91;
const PAYLOAD: usize = 76;
pub const FRAME_SIZE: usize = 6 + PAYLOAD;
const GRAVITY_M_S2: f32 = 9.8;
const RAD_TO_DEG: f32 = 180.0 / std::f32::consts::PI;
const TEMP_C: i8 = 35;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hi91Sample {
    pub gyro: [f32; 3],
    pub accel: [f32; 3],
    pub quat: [f32; 4],
    pub system_time_ms: u32,
}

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

/// Gyro in rad/s, accel in m/s², quaternion WXYZ.
pub fn encode_hi91(sample: Hi91Sample) -> [u8; FRAME_SIZE] {
    let mut payload = [0u8; PAYLOAD];
    payload[0] = TAG;
    payload[3] = TEMP_C as u8;
    payload[8..12].copy_from_slice(&sample.system_time_ms.to_le_bytes());
    for (index, value) in sample.accel.iter().enumerate() {
        put_f32(&mut payload, 12 + index * 4, *value / GRAVITY_M_S2);
    }
    for (index, value) in sample.gyro.iter().enumerate() {
        put_f32(&mut payload, 24 + index * 4, *value * RAD_TO_DEG);
    }
    let (roll, pitch, yaw) = euler_deg(sample.quat);
    put_f32(&mut payload, 48, roll);
    put_f32(&mut payload, 52, pitch);
    put_f32(&mut payload, 56, yaw);
    for (index, value) in sample.quat.iter().enumerate() {
        put_f32(&mut payload, 60 + index * 4, *value);
    }
    let mut frame = [0u8; FRAME_SIZE];
    frame[0] = SYNC1;
    frame[1] = SYNC2;
    frame[2..4].copy_from_slice(&(PAYLOAD as u16).to_le_bytes());
    let crc = {
        let mut covered = Vec::from(&frame[0..4]);
        covered.extend_from_slice(&payload);
        crc16(&covered)
    };
    frame[4..6].copy_from_slice(&crc.to_le_bytes());
    frame[6..].copy_from_slice(&payload);
    frame
}

fn euler_deg(quat: [f32; 4]) -> (f32, f32, f32) {
    let [w, x, y, z] = quat;
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let sin_pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
    let pitch = sin_pitch.asin();
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    (roll * RAD_TO_DEG, pitch * RAD_TO_DEG, yaw * RAD_TO_DEG)
}

fn put_f32(buf: &mut [u8], offset: usize, value: f32) {
    buf[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read_f32(frame: &[u8], offset: usize) -> f32 {
        f32::from_le_bytes(frame[offset..offset + 4].try_into().unwrap())
    }

    #[test]
    fn frame_starts_with_sync_and_matches_crc() {
        let frame = encode_hi91(Hi91Sample {
            gyro: [0.0, 0.0, 0.1],
            accel: [0.0, 0.0, 9.8],
            quat: [1.0, 0.0, 0.0, 0.0],
            system_time_ms: 12,
        });
        assert_eq!(&frame[0..2], &[0x5A, 0xA5]);
        assert_eq!(u16::from_le_bytes([frame[2], frame[3]]), 76);
        assert_eq!(frame.len(), 82);
        assert_eq!(frame[6], 0x91);
        assert_eq!(frame[9], 35);
        assert_eq!(u32::from_le_bytes(frame[14..18].try_into().unwrap()), 12);
        assert!((read_f32(&frame, 18) - 0.0).abs() < 1e-6);
        assert!((read_f32(&frame, 26) - 1.0).abs() < 1e-5);
        assert!((read_f32(&frame, 38) - 0.1 * RAD_TO_DEG).abs() < 1e-4);
        assert!((read_f32(&frame, 66) - 1.0).abs() < 1e-6);
        let mut covered = Vec::from(&frame[0..4]);
        covered.extend_from_slice(&frame[6..]);
        assert_eq!(crc16(&covered), u16::from_le_bytes([frame[4], frame[5]]));
        let tilted = encode_hi91(Hi91Sample {
            gyro: [0.0; 3],
            accel: [0.0, 0.0, 9.8],
            quat: [0.70710677, 0.70710677, 0.0, 0.0],
            system_time_ms: 0,
        });
        assert!((read_f32(&tilted, 54) - 90.0).abs() < 0.2);
        let pitched = encode_hi91(Hi91Sample {
            gyro: [0.0; 3],
            accel: [0.0, 0.0, 9.8],
            quat: [0.0, 1.0, 0.0, 0.0],
            system_time_ms: 0,
        });
        assert!(read_f32(&pitched, 58).is_finite());
        let clamped = encode_hi91(Hi91Sample {
            gyro: [0.0; 3],
            accel: [0.0, 0.0, 9.8],
            quat: [0.0, 0.0, 1.2, 0.0],
            system_time_ms: 0,
        });
        assert!(read_f32(&clamped, 58).abs() <= 90.0 + 1e-3);
    }
}
