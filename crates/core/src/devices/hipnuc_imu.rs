//! HIPNUC IMU: HI81 frame codec.
//!
//! Wire format (see `roboparty_imu/src/drivers/hipnuc/hipnuc_dec.h`):
//!
//! ```text
//! 5A A5 | length:u16le | crc16:u16le | payload[length]
//! ```
//!
//! `length` is 104 for HI81 and the CRC covers the four header bytes followed
//! by the payload (the CRC field itself is skipped). The payload is a packed
//! little-endian struct; every multi-byte field is decoded at an explicit
//! offset because the reference struct relies on `#pragma pack(1)`.

use crate::protocol::ImuSample;

/// First sync byte.
pub const SYNC1: u8 = 0x5A;
/// Second sync byte.
pub const SYNC2: u8 = 0xA5;
/// HI81 tag.
pub const TAG_HI81: u8 = 0x81;
/// Header size: sync(2) + length(2) + crc(2).
pub const HEADER_SIZE: usize = 6;
/// Largest payload the reference decoder accepts.
pub const MAX_PAYLOAD: usize = 506;

const GYRO_SCALE: f32 = 0.001;
const ACCEL_SCALE: f32 = 0.004_882_8;
const MAG_SCALE: f32 = 0.030_517;
const QUAT_SCALE: f32 = 0.000_1;
const ANGLE_SCALE: f32 = 0.01;
const PRESSURE_OFFSET_PA: f32 = 100_000.0;

/// CRC-16/XMODEM (poly `0x1021`, init `0`, no reflection, no final xor).
pub fn crc16(data: &[u8]) -> u16 {
    crc16_continue(0, data)
}

/// Continue a CRC over another slice.
pub fn crc16_continue(mut crc: u16, data: &[u8]) -> u16 {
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

/// Raw HI81 payload, exactly as it appears on the wire.
///
/// Scaling is applied by [`Hi81::sample`] rather than on decode so that the
/// integer values survive a round trip bit-for-bit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Hi81 {
    pub main_status: u16,
    pub ins_status: u8,
    pub gps_week: u16,
    pub gps_tow_ms: u32,
    /// `0.001 rad/s`.
    pub gyro: [i16; 3],
    /// `0.0048828 m/s²`.
    pub accel: [i16; 3],
    /// `0.030517 uT`.
    pub mag: [i16; 3],
    /// Pa above 100000.
    pub air_pressure: i16,
    /// `0.01 m/s`.
    pub od_speed: i16,
    pub temperature_c: i8,
    /// Year minus 2000, month, day, hour, minute.
    pub utc: [u8; 5],
    /// Second times 1000 plus millisecond.
    pub utc_msec: u16,
    /// `0.01 deg`.
    pub roll: i16,
    pub pitch: i16,
    /// `0.01 deg`, heading 0..360 clockwise from north.
    pub yaw: u16,
    /// `0.0001`, stored as `w, x, y, z`.
    pub quat: [i16; 4],
    /// `1e-7 deg`.
    pub lon: i32,
    pub lat: i32,
    /// `0.001 m` above mean sea level.
    pub msl_mm: i32,
    pub pdop: u8,
    pub hdop: u8,
    pub solq_pos: u8,
    pub nv_pos: u8,
    pub solq_heading: u8,
    pub nv_heading: u8,
    pub diff_age: u8,
    /// `0.01 m`.
    pub undulation: i16,
    pub ant_status: u8,
    /// `0.01 m/s`.
    pub vel_enu: [i16; 3],
    /// `0.0048828 m/s²`.
    pub acc_enu: [i16; 3],
}

impl Hi81 {
    /// Payload length, excluding the six header bytes.
    pub const WIRE_SIZE: usize = 104;
    /// Full frame length.
    pub const FRAME_SIZE: usize = HEADER_SIZE + Self::WIRE_SIZE;

    /// Serialise into a complete frame, CRC included.
    pub fn encode(&self) -> [u8; Self::FRAME_SIZE] {
        let payload = self.to_payload();
        let mut frame = [0u8; Self::FRAME_SIZE];
        frame[0] = SYNC1;
        frame[1] = SYNC2;
        frame[2..4].copy_from_slice(&(Self::WIRE_SIZE as u16).to_le_bytes());

        let crc = crc16_continue(crc16(&frame[0..4]), &payload);
        frame[4..6].copy_from_slice(&crc.to_le_bytes());
        frame[HEADER_SIZE..].copy_from_slice(&payload);
        frame
    }

    fn to_payload(self) -> [u8; Self::WIRE_SIZE] {
        let mut out = [0u8; Self::WIRE_SIZE];
        out[0] = TAG_HI81;
        put_u16(&mut out, 1, self.main_status);
        out[3] = self.ins_status;
        put_u16(&mut out, 4, self.gps_week);
        put_u32(&mut out, 6, self.gps_tow_ms);
        for (index, value) in self.gyro.iter().enumerate() {
            put_i16(&mut out, 12 + index * 2, *value);
        }
        for (index, value) in self.accel.iter().enumerate() {
            put_i16(&mut out, 18 + index * 2, *value);
        }
        for (index, value) in self.mag.iter().enumerate() {
            put_i16(&mut out, 24 + index * 2, *value);
        }
        put_i16(&mut out, 30, self.air_pressure);
        put_i16(&mut out, 32, self.od_speed);
        out[34] = self.temperature_c as u8;
        out[35..40].copy_from_slice(&self.utc);
        put_u16(&mut out, 40, self.utc_msec);
        put_i16(&mut out, 42, self.roll);
        put_i16(&mut out, 44, self.pitch);
        put_u16(&mut out, 46, self.yaw);
        for (index, value) in self.quat.iter().enumerate() {
            put_i16(&mut out, 48 + index * 2, *value);
        }
        put_i32(&mut out, 56, self.lon);
        put_i32(&mut out, 60, self.lat);
        put_i32(&mut out, 64, self.msl_mm);
        out[68] = self.pdop;
        out[69] = self.hdop;
        out[70] = self.solq_pos;
        out[71] = self.nv_pos;
        out[72] = self.solq_heading;
        out[73] = self.nv_heading;
        out[74] = self.diff_age;
        put_i16(&mut out, 75, self.undulation);
        out[77] = self.ant_status;
        for (index, value) in self.vel_enu.iter().enumerate() {
            put_i16(&mut out, 78 + index * 2, *value);
        }
        for (index, value) in self.acc_enu.iter().enumerate() {
            put_i16(&mut out, 84 + index * 2, *value);
        }
        out
    }

    /// Decode a payload of exactly [`Hi81::WIRE_SIZE`] bytes.
    pub fn decode(payload: &[u8]) -> crate::Result<Self> {
        if payload.len() != Self::WIRE_SIZE {
            return Err(crate::Error::Device(format!(
                "HI81 payload is {} bytes, expected {}",
                payload.len(),
                Self::WIRE_SIZE
            )));
        }
        if payload[0] != TAG_HI81 {
            return Err(crate::Error::Device(format!(
                "expected HI81 tag 0x{TAG_HI81:02X}, found 0x{:02X}",
                payload[0]
            )));
        }
        let mut frame = Self {
            main_status: read_u16(payload, 1),
            ins_status: payload[3],
            gps_week: read_u16(payload, 4),
            gps_tow_ms: read_u32(payload, 6),
            air_pressure: read_i16(payload, 30),
            od_speed: read_i16(payload, 32),
            temperature_c: payload[34] as i8,
            utc: [
                payload[35],
                payload[36],
                payload[37],
                payload[38],
                payload[39],
            ],
            utc_msec: read_u16(payload, 40),
            roll: read_i16(payload, 42),
            pitch: read_i16(payload, 44),
            yaw: read_u16(payload, 46),
            lon: read_i32(payload, 56),
            lat: read_i32(payload, 60),
            msl_mm: read_i32(payload, 64),
            pdop: payload[68],
            hdop: payload[69],
            solq_pos: payload[70],
            nv_pos: payload[71],
            solq_heading: payload[72],
            nv_heading: payload[73],
            diff_age: payload[74],
            undulation: read_i16(payload, 75),
            ant_status: payload[77],
            ..Self::default()
        };
        for index in 0..3 {
            frame.gyro[index] = read_i16(payload, 12 + index * 2);
            frame.accel[index] = read_i16(payload, 18 + index * 2);
            frame.mag[index] = read_i16(payload, 24 + index * 2);
            frame.vel_enu[index] = read_i16(payload, 78 + index * 2);
            frame.acc_enu[index] = read_i16(payload, 84 + index * 2);
        }
        for (index, slot) in frame.quat.iter_mut().enumerate() {
            *slot = read_i16(payload, 48 + index * 2);
        }
        Ok(frame)
    }

    /// Convert to the simulator's SI sample.
    pub fn sample(&self) -> ImuSample {
        let mut quat = [
            f32::from(self.quat[1]) * QUAT_SCALE,
            f32::from(self.quat[2]) * QUAT_SCALE,
            f32::from(self.quat[3]) * QUAT_SCALE,
            f32::from(self.quat[0]) * QUAT_SCALE,
        ];
        let norm = quat.iter().map(|v| v * v).sum::<f32>().sqrt();
        if norm > 1e-6 {
            for value in &mut quat {
                *value /= norm;
            }
        } else {
            quat = [0.0, 0.0, 0.0, 1.0];
        }
        ImuSample {
            orientation: quat,
            gyro: self.gyro.map(|value| f32::from(value) * GYRO_SCALE),
            accel: self.accel.map(|value| f32::from(value) * ACCEL_SCALE),
            temperature_c: f32::from(self.temperature_c),
        }
    }

    /// Heading in degrees, `0.01 deg` resolution.
    pub fn yaw_deg(&self) -> f32 {
        f32::from(self.yaw) * ANGLE_SCALE
    }

    /// Build the frame the sensor would send for a simulated sample.
    ///
    /// Inverse of [`Hi81::sample`]: the quaternion goes back to `w, x, y, z`
    /// with the `1e-4` quantum, and the Euler angles are derived from it so a
    /// reader that uses either representation sees the same attitude.
    pub fn from_sample(sample: &ImuSample) -> Self {
        let [x, y, z, w] = sample.orientation;
        let quantise =
            |value: f32, scale: f32| (value / scale).round().clamp(-32767.0, 32767.0) as i16;
        let (roll, pitch, yaw) = euler_deg(x, y, z, w);
        Self {
            quat: [
                quantise(w, QUAT_SCALE),
                quantise(x, QUAT_SCALE),
                quantise(y, QUAT_SCALE),
                quantise(z, QUAT_SCALE),
            ],
            gyro: sample.gyro.map(|value| quantise(value, GYRO_SCALE)),
            accel: sample.accel.map(|value| quantise(value, ACCEL_SCALE)),
            temperature_c: sample.temperature_c.round().clamp(-128.0, 127.0) as i8,
            roll: (roll / ANGLE_SCALE).round().clamp(-32767.0, 32767.0) as i16,
            pitch: (pitch / ANGLE_SCALE).round().clamp(-32767.0, 32767.0) as i16,
            // Heading wraps: 360 deg and 0 deg are the same attitude.
            yaw: (yaw.rem_euclid(360.0) / ANGLE_SCALE).round() as u16,
            ..Self::default()
        }
    }

    /// Absolute pressure in pascals.
    pub fn pressure_pa(&self) -> f32 {
        f32::from(self.air_pressure) + PRESSURE_OFFSET_PA
    }

    /// Magnetic field in microtesla.
    pub fn mag_ut(&self) -> [f32; 3] {
        self.mag.map(|value| f32::from(value) * MAG_SCALE)
    }
}

/// Streaming decoder: feed arbitrary byte chunks, get whole frames back.
#[derive(Debug, Default)]
pub struct HipnucParser {
    buffer: Vec<u8>,
    /// Frames rejected because the CRC or the tag was wrong.
    pub crc_errors: u64,
    /// Frames successfully decoded.
    pub frames: u64,
}

impl HipnucParser {
    pub fn new() -> Self {
        Self::default()
    }

    /// Bytes still waiting for the rest of a frame.
    pub fn buffered(&self) -> usize {
        self.buffer.len()
    }

    pub fn push(&mut self, bytes: &[u8]) -> Vec<Hi81> {
        self.buffer.extend_from_slice(bytes);
        let mut frames = Vec::new();

        loop {
            let Some(start) = find_sync(&self.buffer) else {
                // Keep a trailing sync byte: the second half may be in the next chunk.
                let keep = usize::from(self.buffer.last() == Some(&SYNC1));
                let drain = self.buffer.len() - keep;
                self.buffer.drain(..drain);
                break;
            };
            if start > 0 {
                self.buffer.drain(..start);
            }
            if self.buffer.len() < HEADER_SIZE {
                break;
            }

            let length = u16::from_le_bytes([self.buffer[2], self.buffer[3]]) as usize;
            if length == 0 || length > MAX_PAYLOAD {
                self.crc_errors += 1;
                self.buffer.drain(..1);
                continue;
            }
            let total = HEADER_SIZE + length;
            if self.buffer.len() < total {
                break;
            }

            let expected = u16::from_le_bytes([self.buffer[4], self.buffer[5]]);
            let computed =
                crc16_continue(crc16(&self.buffer[0..4]), &self.buffer[HEADER_SIZE..total]);
            if computed != expected {
                self.crc_errors += 1;
                self.buffer.drain(..1);
                continue;
            }

            let decoded = Hi81::decode(&self.buffer[HEADER_SIZE..total]);
            self.buffer.drain(..total);
            match decoded {
                Ok(frame) => {
                    self.frames += 1;
                    frames.push(frame);
                }
                Err(_) => self.crc_errors += 1,
            }
        }
        frames
    }
}

fn find_sync(buffer: &[u8]) -> Option<usize> {
    buffer
        .windows(2)
        .position(|pair| pair[0] == SYNC1 && pair[1] == SYNC2)
}

/// Roll, pitch and yaw in degrees from an `x, y, z, w` quaternion.
fn euler_deg(x: f32, y: f32, z: f32, w: f32) -> (f32, f32, f32) {
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    (roll.to_degrees(), pitch.to_degrees(), yaw.to_degrees())
}

fn put_u16(out: &mut [u8], offset: usize, value: u16) {
    out[offset..offset + 2].copy_from_slice(&value.to_le_bytes());
}

fn put_i16(out: &mut [u8], offset: usize, value: i16) {
    out[offset..offset + 2].copy_from_slice(&value.to_le_bytes());
}

fn put_u32(out: &mut [u8], offset: usize, value: u32) {
    out[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
}

fn put_i32(out: &mut [u8], offset: usize, value: i32) {
    out[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
}

fn read_u16(input: &[u8], offset: usize) -> u16 {
    u16::from_le_bytes([input[offset], input[offset + 1]])
}

fn read_i16(input: &[u8], offset: usize) -> i16 {
    i16::from_le_bytes([input[offset], input[offset + 1]])
}

fn read_u32(input: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        input[offset],
        input[offset + 1],
        input[offset + 2],
        input[offset + 3],
    ])
}

fn read_i32(input: &[u8], offset: usize) -> i32 {
    i32::from_le_bytes([
        input[offset],
        input[offset + 1],
        input[offset + 2],
        input[offset + 3],
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_frame() -> Hi81 {
        Hi81 {
            main_status: 0x0003,
            ins_status: 1,
            gps_week: 2345,
            gps_tow_ms: 123_456,
            gyro: [100, -200, 300],
            accel: [0, 1024, -2048],
            mag: [10, 20, 30],
            air_pressure: -120,
            od_speed: 42,
            temperature_c: 31,
            utc: [26, 12, 11, 9, 30],
            utc_msec: 45_678,
            roll: -150,
            pitch: 250,
            yaw: 35999,
            quat: [10_000, 0, 0, 0],
            lon: 116_397_000,
            lat: 39_908_000,
            msl_mm: 43_500,
            pdop: 12,
            hdop: 8,
            solq_pos: 4,
            nv_pos: 23,
            solq_heading: 4,
            nv_heading: 21,
            diff_age: 2,
            undulation: -850,
            ant_status: 1,
            vel_enu: [100, -200, 300],
            acc_enu: [1, 2, 3],
        }
    }

    #[test]
    fn crc_matches_the_xmodem_check_value() {
        assert_eq!(crc16(b"123456789"), 0x31C3);
    }

    #[test]
    fn frame_round_trips() {
        let frame = sample_frame();
        let bytes = frame.encode();
        assert_eq!(bytes.len(), 110);
        assert_eq!(&bytes[..2], &[SYNC1, SYNC2]);
        assert_eq!(u16::from_le_bytes([bytes[2], bytes[3]]), 104);

        let mut parser = HipnucParser::new();
        let decoded = parser.push(&bytes);
        assert_eq!(decoded, vec![frame]);
        assert_eq!(parser.crc_errors, 0);
        assert_eq!(parser.buffered(), 0);
    }

    #[test]
    fn snapshot_of_the_encoded_frame() {
        let bytes = sample_frame().encode();
        insta::assert_snapshot!(
            "hipnuc_hi81_frame",
            bytes
                .chunks(16)
                .map(|chunk| chunk
                    .iter()
                    .map(|byte| format!("{byte:02X}"))
                    .collect::<Vec<_>>()
                    .join(" "))
                .collect::<Vec<_>>()
                .join("\n")
        );
    }

    #[test]
    fn sample_converts_to_si_units() {
        let sample = sample_frame().sample();
        assert!((sample.gyro[0] - 0.1).abs() < 1e-6);
        assert!((sample.gyro[1] + 0.2).abs() < 1e-6);
        assert!((sample.accel[1] - 1024.0 * ACCEL_SCALE).abs() < 1e-3);
        // Identity quaternion survives the w-first to xyzw reorder.
        assert!((sample.orientation[3] - 1.0).abs() < 1e-6);
        assert!(sample.orientation[..3].iter().all(|v| v.abs() < 1e-6));
        assert_eq!(sample.temperature_c, 31.0);
        assert!((sample_frame().yaw_deg() - 359.99).abs() < 1e-3);
        assert!((sample_frame().pressure_pa() - 99_880.0).abs() < 1e-3);
    }

    #[test]
    fn parser_skips_garbage_before_the_frame() {
        let bytes = sample_frame().encode();
        let mut stream = vec![0x00, 0x5A, 0x11, 0xA5];
        stream.extend_from_slice(&bytes);
        let mut parser = HipnucParser::new();
        let frames = parser.push(&stream);
        assert_eq!(frames.len(), 1);
        assert_eq!(parser.buffered(), 0);
    }

    #[test]
    fn parser_handles_split_chunks() {
        let bytes = sample_frame().encode();
        let mut parser = HipnucParser::new();
        assert!(parser.push(&bytes[..40]).is_empty());
        assert_eq!(parser.buffered(), 40);
        let frames = parser.push(&bytes[40..]);
        assert_eq!(frames.len(), 1);
        assert_eq!(parser.buffered(), 0);
    }

    #[test]
    fn parser_rejects_a_corrupted_crc_and_recovers() {
        let mut corrupted = sample_frame().encode();
        corrupted[20] ^= 0xFF;
        let good = sample_frame().encode();

        let mut parser = HipnucParser::new();
        let frames = parser.push(&corrupted);
        assert!(frames.is_empty());
        assert_eq!(parser.crc_errors, 1);

        let frames = parser.push(&good);
        assert_eq!(frames.len(), 1);
        assert_eq!(parser.frames, 1);
    }

    #[test]
    fn parser_rejects_an_unknown_length_without_stalling() {
        let mut frame = sample_frame().encode();
        frame[2..4].copy_from_slice(&77u16.to_le_bytes());
        let mut parser = HipnucParser::new();
        assert!(parser.push(&frame).is_empty());
        assert!(parser.crc_errors >= 1);
        assert!(parser.buffered() < 110);
    }

    #[test]
    fn decode_rejects_a_short_payload() {
        assert!(Hi81::decode(&[0u8; 10]).is_err());
        let mut payload = [0u8; Hi81::WIRE_SIZE];
        payload[0] = 0x91;
        assert!(Hi81::decode(&payload).is_err());
    }

    #[test]
    fn a_simulated_sample_survives_the_round_trip() {
        let sample = ImuSample {
            orientation: [0.0, 0.0, 0.258_819, 0.965_926],
            gyro: [0.12, -0.34, 0.56],
            accel: [0.0, 1.2, 9.81],
            temperature_c: 36.0,
        };
        let frame = Hi81::from_sample(&sample);
        let decoded = frame.sample();
        for axis in 0..4 {
            assert!(
                (decoded.orientation[axis] - sample.orientation[axis]).abs() < 1e-3,
                "quaternion axis {axis}: {decoded:?}"
            );
        }
        for axis in 0..3 {
            assert!((decoded.gyro[axis] - sample.gyro[axis]).abs() < 2e-3);
            assert!((decoded.accel[axis] - sample.accel[axis]).abs() < 6e-3);
        }
        assert_eq!(decoded.temperature_c, 36.0);
        // The derived heading matches a 30 degree yaw.
        assert!(
            (frame.yaw_deg() - 30.0).abs() < 0.05,
            "yaw = {}",
            frame.yaw_deg()
        );
    }

    #[test]
    fn an_encoded_sample_parses_back_through_the_streaming_decoder() {
        let sample = ImuSample {
            orientation: [0.0, 0.0, 0.0, 1.0],
            gyro: [0.01, 0.02, 0.03],
            accel: [0.0, 0.0, 9.8],
            temperature_c: 25.0,
        };
        let bytes = Hi81::from_sample(&sample).encode();
        let mut parser = HipnucParser::new();
        let frames = parser.push(&bytes);
        assert_eq!(frames.len(), 1);
        assert_eq!(parser.crc_errors, 0);
        assert!((frames[0].sample().accel[2] - 9.8).abs() < 0.01);
    }

    #[test]
    fn a_zero_quaternion_falls_back_to_identity() {
        let mut frame = sample_frame();
        frame.quat = [0; 4];
        assert_eq!(frame.sample().orientation, [0.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn the_magnetic_field_is_reported_in_microtesla() {
        let mag = sample_frame().mag_ut();
        assert!((mag[0] - 10.0 * MAG_SCALE).abs() < 1e-6);
        assert!((mag[1] - 20.0 * MAG_SCALE).abs() < 1e-6);
        assert!((mag[2] - 30.0 * MAG_SCALE).abs() < 1e-6);
    }

    #[test]
    fn a_half_header_waits_for_the_rest_of_the_frame() {
        let mut parser = HipnucParser::new();
        assert!(parser.push(&[SYNC1, SYNC2]).is_empty());
        assert_eq!(parser.buffered(), 2);

        let bytes = sample_frame().encode();
        assert_eq!(parser.push(&bytes[2..]).len(), 1);
        assert_eq!(parser.buffered(), 0);
    }

    #[test]
    fn a_zero_length_header_is_counted_and_dropped() {
        let mut parser = HipnucParser::new();
        assert!(
            parser
                .push(&[SYNC1, SYNC2, 0x00, 0x00, 0x00, 0x00])
                .is_empty()
        );
        assert_eq!(parser.crc_errors, 1);
        assert_eq!(parser.buffered(), 0);
    }

    #[test]
    fn a_payload_that_is_not_an_hi81_frame_counts_as_a_crc_error() {
        let payload = [0u8];
        let mut bytes = vec![SYNC1, SYNC2, payload.len() as u8, 0x00];
        let crc = crc16_continue(crc16(&bytes), &payload);
        bytes.extend_from_slice(&crc.to_le_bytes());
        bytes.extend_from_slice(&payload);

        let mut parser = HipnucParser::new();
        assert!(parser.push(&bytes).is_empty());
        assert_eq!(parser.crc_errors, 1);
    }
}
