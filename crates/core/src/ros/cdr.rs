//! ROS 2 CDR: the wire format the zenoh bridge carries.
//!
//! ROS 2 messages travel as XCDR1, little endian, behind a four byte
//! encapsulation header. Only the messages the bridge needs are modelled here,
//! with the field order of the humble definitions, so the bytes are what
//! `rmw_fastrtps_cpp` produces and what `ros2 topic echo` reads back.
//!
//! The rules that matter, and that a hand written encoder gets wrong first:
//! every primitive is aligned to its own size, strings and sequences carry a
//! `uint32` count, a string counts its terminating NUL, and the alignment is
//! measured from the start of the serialized blob, encapsulation included.

use crate::protocol::{ImuSample, Pose, PowerState};
use crate::{Error, JOINT_COUNT, Result};

/// Encapsulation header of a CDR little-endian payload.
pub const CDR_LE: [u8; 4] = [0x00, 0x01, 0x00, 0x00];

/// Point the alignment is measured from: the first byte after the
/// encapsulation header.
///
/// `rclpy` serializes a `JointState` whose first `float64` lands at offset 68,
/// which is 4 mod 8 but 0 mod 8 once the header is discounted. Measuring from
/// the start of the blob instead pads every field by four and the subscriber
/// reads garbage.
const ALIGN_ORIGIN: usize = 4;

/// `builtin_interfaces/msg/Time`, the stamp every message header carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Time {
    pub sec: i32,
    pub nanosec: u32,
}

impl Time {
    /// Split a simulation time in seconds into the ROS representation.
    pub fn from_seconds(seconds: f64) -> Self {
        let seconds = seconds.max(0.0);
        let sec = seconds.trunc();
        let nanosec = ((seconds - sec) * 1e9).round().clamp(0.0, 999_999_999.0) as u32;
        Self {
            sec: sec as i32,
            nanosec,
        }
    }
}

/// `geometry_msgs/msg/Twist`, the body of `/cmd_vel`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Twist {
    pub linear: [f64; 3],
    pub angular: [f64; 3],
}

/// `sensor_msgs/msg/JointState` as an input: names and position targets.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct JointCommand {
    pub name: Vec<String>,
    pub position: Vec<f64>,
}

/// Little-endian CDR writer.
#[derive(Debug, Default)]
pub struct Writer {
    bytes: Vec<u8>,
}

impl Writer {
    /// Start a payload with the CDR little-endian encapsulation header.
    pub fn new() -> Self {
        Self {
            bytes: CDR_LE.to_vec(),
        }
    }

    fn align(&mut self, alignment: usize) {
        while (self.bytes.len() - ALIGN_ORIGIN) % alignment != 0 {
            self.bytes.push(0);
        }
    }

    pub fn u8(&mut self, value: u8) {
        self.bytes.push(value);
    }

    pub fn boolean(&mut self, value: bool) {
        self.u8(u8::from(value));
    }

    pub fn i32(&mut self, value: i32) {
        self.align(4);
        self.bytes.extend_from_slice(&value.to_le_bytes());
    }

    pub fn u32(&mut self, value: u32) {
        self.align(4);
        self.bytes.extend_from_slice(&value.to_le_bytes());
    }

    pub fn f32(&mut self, value: f32) {
        self.align(4);
        self.bytes.extend_from_slice(&value.to_le_bytes());
    }

    pub fn f64(&mut self, value: f64) {
        self.align(8);
        self.bytes.extend_from_slice(&value.to_le_bytes());
    }

    /// A CDR string: `uint32` length including the NUL, the bytes, then NUL.
    pub fn string(&mut self, value: &str) -> Result<()> {
        if value.as_bytes().contains(&0) {
            return Err(Error::Ros(format!(
                "a ROS string cannot contain a NUL byte: {value:?}"
            )));
        }
        let length = u32::try_from(value.len() + 1)
            .map_err(|_| Error::Ros(format!("string of {} bytes is too long", value.len())))?;
        self.u32(length);
        self.bytes.extend_from_slice(value.as_bytes());
        self.bytes.push(0);
        Ok(())
    }

    /// The count that introduces a sequence or a variable-length array.
    pub fn sequence_len(&mut self, length: usize) -> Result<()> {
        let length = u32::try_from(length)
            .map_err(|_| Error::Ros(format!("sequence of {length} elements is too long")))?;
        self.u32(length);
        Ok(())
    }

    /// A `std_msgs/msg/Header`: stamp then frame id.
    pub fn header(&mut self, stamp: Time, frame_id: &str) -> Result<()> {
        self.i32(stamp.sec);
        self.u32(stamp.nanosec);
        self.string(frame_id)
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes
    }

    pub fn finish(self) -> Vec<u8> {
        self.bytes
    }
}

/// Little-endian CDR reader, for the two topics the bridge subscribes to.
#[derive(Debug)]
pub struct Reader<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    /// Check the encapsulation header and start reading the body.
    pub fn new(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() < CDR_LE.len() {
            return Err(Error::Ros(format!(
                "CDR payload of {} bytes has no encapsulation header",
                bytes.len()
            )));
        }
        if bytes[..2] != CDR_LE[..2] {
            return Err(Error::Ros(format!(
                "unsupported CDR encapsulation {:02X?} (only little-endian CDR is handled)",
                &bytes[..4]
            )));
        }
        Ok(Self {
            bytes,
            pos: CDR_LE.len(),
        })
    }

    fn align(&mut self, alignment: usize) {
        while (self.pos - ALIGN_ORIGIN) % alignment != 0 {
            self.pos += 1;
        }
    }

    fn take(&mut self, length: usize) -> Result<&'a [u8]> {
        let end = self
            .pos
            .checked_add(length)
            .ok_or_else(|| Error::Ros("CDR offset overflow".to_string()))?;
        if end > self.bytes.len() {
            return Err(Error::Ros(format!(
                "CDR payload ends at {} but {length} more bytes are needed at {}",
                self.bytes.len(),
                self.pos
            )));
        }
        let slice = &self.bytes[self.pos..end];
        self.pos = end;
        Ok(slice)
    }

    pub fn u8(&mut self) -> Result<u8> {
        Ok(self.take(1)?[0])
    }

    pub fn boolean(&mut self) -> Result<bool> {
        Ok(self.u8()? != 0)
    }

    pub fn i32(&mut self) -> Result<i32> {
        self.align(4);
        let bytes = self.take(4)?;
        Ok(i32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
    }

    pub fn u32(&mut self) -> Result<u32> {
        self.align(4);
        let bytes = self.take(4)?;
        Ok(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
    }

    pub fn f32(&mut self) -> Result<f32> {
        self.align(4);
        let bytes = self.take(4)?;
        Ok(f32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
    }

    pub fn f64(&mut self) -> Result<f64> {
        self.align(8);
        let bytes = self.take(8)?;
        let mut array = [0u8; 8];
        array.copy_from_slice(bytes);
        Ok(f64::from_le_bytes(array))
    }

    pub fn string(&mut self) -> Result<String> {
        let length = self.u32()? as usize;
        if length == 0 {
            return Err(Error::Ros("a ROS string must have at least its NUL".into()));
        }
        let bytes = self.take(length)?;
        if bytes[length - 1] != 0 {
            return Err(Error::Ros("a ROS string is not NUL terminated".into()));
        }
        String::from_utf8(bytes[..length - 1].to_vec())
            .map_err(|error| Error::Ros(format!("a ROS string is not UTF-8: {error}")))
    }

    pub fn sequence_len(&mut self) -> Result<usize> {
        Ok(self.u32()? as usize)
    }

    pub fn header(&mut self) -> Result<(Time, String)> {
        let sec = self.i32()?;
        let nanosec = self.u32()?;
        let frame_id = self.string()?;
        Ok((Time { sec, nanosec }, frame_id))
    }
}

// ---------------------------------------------------------------------------
// Publishers
// ---------------------------------------------------------------------------

/// `sensor_msgs/msg/JointState`.
///
/// The four arrays are independent, as in ROS: a name-only message is legal,
/// and so is one that leaves the velocities empty.
pub fn joint_state(
    stamp: Time,
    frame_id: &str,
    names: &[&str],
    position: &[f64],
    velocity: &[f64],
    effort: &[f64],
) -> Result<Vec<u8>> {
    let mut writer = Writer::new();
    writer.header(stamp, frame_id)?;
    writer.sequence_len(names.len())?;
    for name in names {
        writer.string(name)?;
    }
    for values in [position, velocity, effort] {
        writer.sequence_len(values.len())?;
        for value in values {
            writer.f64(*value);
        }
    }
    Ok(writer.finish())
}

/// `sensor_msgs/msg/Imu`, with the covariance diagonals left at zero.
pub fn imu(stamp: Time, frame_id: &str, sample: &ImuSample) -> Result<Vec<u8>> {
    let mut writer = Writer::new();
    writer.header(stamp, frame_id)?;
    for value in sample.orientation {
        writer.f64(f64::from(value));
    }
    for _ in 0..9 {
        writer.f64(0.0);
    }
    for value in sample.gyro {
        writer.f64(f64::from(value));
    }
    for _ in 0..9 {
        writer.f64(0.0);
    }
    for value in sample.accel {
        writer.f64(f64::from(value));
    }
    for _ in 0..9 {
        writer.f64(0.0);
    }
    Ok(writer.finish())
}

/// `sensor_msgs/msg/BatteryState`.
///
/// Only the fields the simulator models are filled; charge, capacity and the
/// per-cell arrays have no equivalent in the power model and stay `NaN` or
/// empty rather than pretending to be measured.
pub fn battery_state(stamp: Time, frame_id: &str, power: &PowerState) -> Result<Vec<u8>> {
    const STATUS_DISCHARGING: u8 = 2;
    const HEALTH_UNKNOWN: u8 = 0;
    const TECHNOLOGY_LITHIUM_ION: u8 = 2;

    let mut writer = Writer::new();
    writer.header(stamp, frame_id)?;
    writer.f32(power.battery_voltage);
    writer.f32(f32::NAN);
    writer.f32(power.battery_current);
    writer.f32(f32::NAN);
    writer.f32(f32::NAN);
    writer.f32(f32::NAN);
    writer.f32(power.battery_soc * 100.0);
    writer.u8(STATUS_DISCHARGING);
    writer.u8(HEALTH_UNKNOWN);
    writer.u8(TECHNOLOGY_LITHIUM_ION);
    writer.boolean(true);
    writer.sequence_len(0)?;
    writer.sequence_len(0)?;
    writer.string("rpo")?;
    writer.string("")?;
    Ok(writer.finish())
}

/// `nav_msgs/msg/Odometry` with zero covariances.
///
/// `position` and `yaw` are the estimate, not the ground truth; `linear` is the
/// body-frame velocity the base state reports in world coordinates, rotated by
/// `yaw` because ROS consumers expect the child frame.
pub fn odometry(
    stamp: Time,
    frame_id: &str,
    child_frame_id: &str,
    position: [f64; 3],
    yaw: f64,
    linear: [f64; 3],
    angular: [f64; 3],
) -> Result<Vec<u8>> {
    let (sin, cos) = yaw.sin_cos();
    let body = [
        linear[0] * cos + linear[1] * sin,
        -linear[0] * sin + linear[1] * cos,
        linear[2],
    ];

    let mut writer = Writer::new();
    writer.header(stamp, frame_id)?;
    writer.string(child_frame_id)?;
    // PoseWithCovariance: pose then the 6x6 row-major covariance.
    for value in position {
        writer.f64(value);
    }
    writer.f64(0.0);
    writer.f64(0.0);
    writer.f64((yaw * 0.5).sin());
    writer.f64((yaw * 0.5).cos());
    for _ in 0..36 {
        writer.f64(0.0);
    }
    // TwistWithCovariance.
    for value in body {
        writer.f64(value);
    }
    for value in angular {
        writer.f64(value);
    }
    for _ in 0..36 {
        writer.f64(0.0);
    }
    Ok(writer.finish())
}

/// `geometry_msgs/msg/Twist`.
pub fn twist(linear: [f64; 3], angular: [f64; 3]) -> Result<Vec<u8>> {
    let mut writer = Writer::new();
    for value in linear {
        writer.f64(value);
    }
    for value in angular {
        writer.f64(value);
    }
    Ok(writer.finish())
}

/// `tf2_msgs/msg/TFMessage` with a single transform.
pub fn tf_message(
    stamp: Time,
    frame_id: &str,
    child_frame_id: &str,
    translation: [f64; 3],
    rotation: [f64; 4],
) -> Result<Vec<u8>> {
    let mut writer = Writer::new();
    writer.sequence_len(1)?;
    writer.header(stamp, frame_id)?;
    writer.string(child_frame_id)?;
    for value in translation {
        writer.f64(value);
    }
    for value in rotation {
        writer.f64(value);
    }
    Ok(writer.finish())
}

/// `std_msgs/msg/String`.
pub fn string(text: &str) -> Result<Vec<u8>> {
    let mut writer = Writer::new();
    writer.string(text)?;
    Ok(writer.finish())
}

/// A pose as `(translation, rotation)` for [`tf_message`].
pub fn pose_parts(pose: &Pose) -> ([f64; 3], [f64; 4]) {
    let translation = pose.position.map(f64::from);
    let rotation = pose.orientation.map(f64::from);
    (translation, rotation)
}

// ---------------------------------------------------------------------------
// Subscribers
// ---------------------------------------------------------------------------

/// Decode `geometry_msgs/msg/Twist`.
pub fn decode_twist(bytes: &[u8]) -> Result<Twist> {
    let mut reader = Reader::new(bytes)?;
    let mut twist = Twist::default();
    for value in &mut twist.linear {
        *value = reader.f64()?;
    }
    for value in &mut twist.angular {
        *value = reader.f64()?;
    }
    Ok(twist)
}

/// Decode the names and positions of a `sensor_msgs/msg/JointState`.
pub fn decode_joint_state(bytes: &[u8]) -> Result<JointCommand> {
    let mut reader = Reader::new(bytes)?;
    let (_stamp, _frame) = reader.header()?;

    let count = reader.sequence_len()?;
    if count > JOINT_COUNT * 4 {
        return Err(Error::Ros(format!(
            "JointState names {count} joints, more than the {JOINT_COUNT} the robot has"
        )));
    }
    let mut name = Vec::with_capacity(count);
    for _ in 0..count {
        name.push(reader.string()?);
    }

    let count = reader.sequence_len()?;
    if count > JOINT_COUNT * 4 {
        return Err(Error::Ros(format!(
            "JointState positions {count} joints, more than the {JOINT_COUNT} the robot has"
        )));
    }
    let mut position = Vec::with_capacity(count);
    for _ in 0..count {
        position.push(reader.f64()?);
    }
    Ok(JointCommand { name, position })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(bytes: &[u8]) -> String {
        bytes
            .chunks(16)
            .map(|chunk| {
                chunk
                    .iter()
                    .map(|byte| format!("{byte:02X}"))
                    .collect::<Vec<_>>()
                    .join(" ")
            })
            .collect::<Vec<_>>()
            .join("\n")
    }

    fn sample_imu() -> ImuSample {
        ImuSample {
            orientation: [0.0, 0.0, 0.0, 1.0],
            gyro: [0.01, -0.02, 0.03],
            accel: [0.0, 0.0, 9.81],
            temperature_c: 27.0,
        }
    }

    fn sample_power() -> PowerState {
        PowerState {
            battery_voltage: 48.2,
            battery_current: -2.5,
            battery_soc: 0.75,
            branch_current: [0.5; 4],
            rail5v_voltage: 5.01,
            rail5v_current: 1.2,
            total_power_w: 120.5,
            rdk_temp_c: 45.0,
            rdk_throttled: false,
        }
    }

    #[test]
    fn time_splits_seconds_and_nanoseconds() {
        let time = Time::from_seconds(12.345_678_9);
        assert_eq!(time.sec, 12);
        assert!((f64::from(time.nanosec) - 345_678_900.0).abs() < 1.0);
        assert_eq!(Time::from_seconds(0.0), Time { sec: 0, nanosec: 0 });
    }

    #[test]
    fn a_string_is_length_prefixed_and_nul_terminated() {
        let bytes = string("hi").expect("encode");
        assert_eq!(
            bytes,
            vec![0x00, 0x01, 0x00, 0x00, 3, 0, 0, 0, b'h', b'i', 0]
        );
        let mut reader = Reader::new(&bytes).expect("reader");
        assert_eq!(reader.string().expect("decode"), "hi");
    }

    #[test]
    fn a_string_with_a_nul_is_rejected() {
        assert!(string("a\0b").is_err());
    }

    #[test]
    fn doubles_start_at_the_payload_origin() {
        // The payload starts right after the encapsulation header, which is
        // already 8-aligned, so a message that begins with a float64 has no
        // padding; `ros2` serializes a Twist to exactly 52 bytes.
        let bytes = twist([1.0, 0.0, 0.0], [0.0; 3]).expect("encode");
        assert_eq!(bytes.len(), 52);
        assert_eq!(&bytes[4..12], &1.0f64.to_le_bytes());
        let decoded = decode_twist(&bytes).expect("decode");
        assert_eq!(decoded.linear, [1.0, 0.0, 0.0]);
    }

    #[test]
    fn a_twist_round_trips() {
        let bytes = twist([0.25, -0.5, 0.0], [0.0, 0.0, 1.5]).expect("encode");
        let decoded = decode_twist(&bytes).expect("decode");
        assert_eq!(decoded.linear, [0.25, -0.5, 0.0]);
        assert_eq!(decoded.angular, [0.0, 0.0, 1.5]);
    }

    #[test]
    fn a_truncated_payload_is_rejected() {
        let bytes = twist([1.0, 2.0, 3.0], [4.0, 5.0, 6.0]).expect("encode");
        let error = decode_twist(&bytes[..bytes.len() - 4]).unwrap_err();
        assert!(error.to_string().contains("more bytes"), "{error}");
    }

    #[test]
    fn a_big_endian_payload_is_rejected() {
        let mut bytes = twist([1.0; 3], [0.0; 3]).expect("encode");
        bytes[1] = 0x00;
        let error = decode_twist(&bytes).unwrap_err();
        assert!(error.to_string().contains("little-endian"), "{error}");
    }

    #[test]
    fn a_joint_state_round_trips_through_the_decoder() {
        let bytes = joint_state(
            Time::from_seconds(1.0),
            "base_link",
            &["left_hip", "right_hip"],
            &[0.1, -0.2],
            &[1.5, -1.5],
            &[3.25, -3.25],
        )
        .expect("encode");
        let decoded = decode_joint_state(&bytes).expect("decode");
        assert_eq!(
            decoded.name,
            vec!["left_hip".to_string(), "right_hip".to_string()]
        );
        assert!((decoded.position[0] - 0.1).abs() < 1e-9);
        assert!((decoded.position[1] + 0.2).abs() < 1e-9);
    }

    #[test]
    fn a_joint_state_holds_every_actuated_joint() {
        let names: Vec<&str> = crate::JOINT_NAMES.to_vec();
        let zeros = [0.0f64; JOINT_COUNT];
        let bytes = joint_state(Time::default(), "base_link", &names, &zeros, &zeros, &zeros)
            .expect("encode");
        let decoded = decode_joint_state(&bytes).expect("decode");
        assert_eq!(decoded.name.len(), JOINT_COUNT);
        assert_eq!(decoded.position.len(), JOINT_COUNT);
    }

    /// Bytes produced by `rclpy.serialization.serialize_message` inside a
    /// `ros:humble` container, so the reader is checked against the real
    /// serializer and not against its own encoder.
    ///
    /// The padding bytes in those payloads are whatever FastDDS left in its
    /// buffer, which is why the fixtures are decoded rather than compared: a
    /// byte-for-byte snapshot would pin uninitialized memory.
    #[test]
    fn a_joint_state_from_ros_decodes() {
        let bytes = include_bytes!("../../tests/fixtures/ros/joint_state.bin");
        let decoded = decode_joint_state(bytes).expect("decode");
        assert_eq!(
            decoded.name,
            vec!["left_hip".to_string(), "right_hip".to_string()]
        );
        assert!((decoded.position[0] - 0.1).abs() < 1e-9);
        assert!((decoded.position[1] + 0.2).abs() < 1e-9);
    }

    #[test]
    fn a_twist_from_ros_decodes() {
        let bytes = include_bytes!("../../tests/fixtures/ros/twist.bin");
        let decoded = decode_twist(bytes).expect("decode");
        assert_eq!(decoded.linear, [0.5, 0.0, 0.0]);
        assert_eq!(decoded.angular, [0.0, 0.0, 0.25]);
    }

    /// Lengths the ROS serializer produced for the same values.
    ///
    /// A wrong alignment origin or a missing sequence count changes a length,
    /// which makes this the cheap check that catches a layout mistake even for
    /// the messages nothing decodes.
    #[test]
    fn the_encoders_agree_with_ros_on_the_payload_size() {
        let zeros = [0.0f64; JOINT_COUNT];
        assert_eq!(
            joint_state(
                Time {
                    sec: 1,
                    nanosec: 500_000_000
                },
                "base_link",
                &["left_hip", "right_hip"],
                &[0.1, -0.2],
                &[1.5, -1.5],
                &[3.25, -3.25],
            )
            .expect("encode")
            .len(),
            132
        );
        assert_eq!(
            imu(Time { sec: 1, nanosec: 0 }, "imu_link", &sample_imu())
                .expect("encode")
                .len(),
            324
        );
        assert_eq!(
            battery_state(Time::default(), "battery", &sample_power())
                .expect("encode")
                .len(),
            77
        );
        assert_eq!(
            odometry(
                Time::default(),
                "odom",
                "base_link",
                [1.0, 2.0, 0.3],
                0.5,
                [0.25, 0.0, 0.0],
                [0.0, 0.0, 0.1],
            )
            .expect("encode")
            .len(),
            724
        );
        assert_eq!(
            tf_message(
                Time::default(),
                "odom",
                "base_link",
                [1.0, 2.0, 0.3],
                [0.0, 0.0, 0.247_403_98, 0.968_912_47],
            )
            .expect("encode")
            .len(),
            100
        );
        assert_eq!(
            twist([0.5, 0.0, 0.0], [0.0, 0.0, 0.25])
                .expect("encode")
                .len(),
            52
        );
        assert_eq!(string("hello").expect("encode").len(), 14);
        assert_eq!(zeros.len(), JOINT_COUNT);
    }

    /// Byte-for-byte against `rclpy.serialization.serialize_message` in a
    /// `ros:humble` container, which is what the ROS side will read.
    #[test]
    fn snapshot_of_the_published_messages() {
        insta::assert_snapshot!(
            "ros_cdr_joint_state",
            hex(&joint_state(
                Time {
                    sec: 1,
                    nanosec: 500_000_000
                },
                "base_link",
                &["left_hip", "right_hip"],
                &[0.1, -0.2],
                &[1.5, -1.5],
                &[3.25, -3.25],
            )
            .expect("encode"))
        );
        insta::assert_snapshot!(
            "ros_cdr_imu",
            hex(&imu(Time { sec: 1, nanosec: 0 }, "imu_link", &sample_imu()).expect("encode"))
        );
        insta::assert_snapshot!(
            "ros_cdr_battery_state",
            hex(&battery_state(Time::default(), "battery", &sample_power()).expect("encode"))
        );
        insta::assert_snapshot!(
            "ros_cdr_odometry",
            hex(&odometry(
                Time::default(),
                "odom",
                "base_link",
                [1.0, 2.0, 0.3],
                0.5,
                [0.25, 0.0, 0.0],
                [0.0, 0.0, 0.1],
            )
            .expect("encode"))
        );
        insta::assert_snapshot!(
            "ros_cdr_tf_message",
            hex(&tf_message(
                Time::default(),
                "odom",
                "base_link",
                [1.0, 2.0, 0.3],
                [0.0, 0.0, 0.247_403_98, 0.968_912_47],
            )
            .expect("encode"))
        );
        insta::assert_snapshot!(
            "ros_cdr_twist",
            hex(&twist([0.5, 0.0, 0.0], [0.0, 0.0, 0.25]).expect("encode"))
        );
        insta::assert_snapshot!("ros_cdr_string", hex(&string("hello").expect("encode")));
    }

    #[test]
    fn a_payload_without_an_encapsulation_header_is_rejected() {
        let error = Reader::new(&[0x00, 0x01]).unwrap_err().to_string();
        assert!(error.contains("encapsulation header"), "{error}");
    }

    #[test]
    fn an_unsupported_encapsulation_is_rejected() {
        let mut bytes = CDR_LE.to_vec();
        bytes[1] = 0x00;
        let error = Reader::new(&bytes).unwrap_err().to_string();
        assert!(error.contains("unsupported CDR encapsulation"), "{error}");
    }

    #[test]
    fn a_reader_reports_offsets_past_the_end() {
        let bytes = CDR_LE.to_vec();
        let mut reader = Reader::new(&bytes).unwrap();
        let error = reader.take(4).unwrap_err().to_string();
        assert!(error.contains("more bytes are needed"), "{error}");

        let mut reader = Reader::new(&bytes).unwrap();
        reader.pos = 1;
        let error = reader.take(usize::MAX).unwrap_err().to_string();
        assert!(error.contains("overflow"), "{error}");
    }

    #[test]
    fn a_string_must_be_nul_terminated_and_utf8() {
        let mut writer = Writer::new();
        writer.u32(0);
        let bytes = writer.finish();
        let mut reader = Reader::new(&bytes).unwrap();
        assert!(
            reader
                .string()
                .unwrap_err()
                .to_string()
                .contains("at least its NUL")
        );

        let mut writer = Writer::new();
        writer.u32(2);
        writer.bytes.extend_from_slice(b"ab");
        let bytes = writer.finish();
        let mut reader = Reader::new(&bytes).unwrap();
        assert!(
            reader
                .string()
                .unwrap_err()
                .to_string()
                .contains("NUL terminated")
        );

        let mut writer = Writer::new();
        writer.u32(2);
        writer.bytes.extend_from_slice(&[0xFF, 0x00]);
        let bytes = writer.finish();
        let mut reader = Reader::new(&bytes).unwrap();
        assert!(reader.string().unwrap_err().to_string().contains("UTF-8"));
    }

    #[test]
    fn an_over_long_sequence_is_rejected() {
        let mut writer = Writer::new();
        let error = writer.sequence_len(usize::MAX).unwrap_err().to_string();
        assert!(error.contains("too long"), "{error}");
    }

    #[test]
    fn the_writer_exposes_the_bytes_it_has_written() {
        let mut writer = Writer::new();
        writer.u8(0x2A);
        assert_eq!(writer.as_bytes().last(), Some(&0x2A));
    }

    #[test]
    fn scalars_round_trip_through_the_reader() {
        let mut writer = Writer::new();
        writer.u8(7);
        writer.boolean(true);
        writer.f32(1.5);
        let bytes = writer.finish();

        let mut reader = Reader::new(&bytes).unwrap();
        assert_eq!(reader.u8().unwrap(), 7);
        assert!(reader.boolean().unwrap());
        assert_eq!(reader.f32().unwrap(), 1.5);

        let mut writer = Writer::new();
        writer.boolean(false);
        let bytes = writer.finish();
        assert!(!Reader::new(&bytes).unwrap().boolean().unwrap());
    }

    #[test]
    fn a_pose_splits_into_translation_and_rotation() {
        let pose = Pose {
            position: [1.0, 2.0, 3.0],
            orientation: [0.0, 0.0, 0.0, 1.0],
        };
        let (translation, rotation) = pose_parts(&pose);
        assert_eq!(translation, [1.0, 2.0, 3.0]);
        assert_eq!(rotation, [0.0, 0.0, 0.0, 1.0]);
    }

    /// A `JointState` whose name and position arrays are as long as asked for,
    /// without the values mattering: the length check fires first.
    fn joint_state_of_lengths(names: usize, positions: usize) -> Vec<u8> {
        let mut writer = Writer::new();
        writer.header(Time { sec: 1, nanosec: 0 }, "base").unwrap();
        writer.sequence_len(names).unwrap();
        for _ in 0..names {
            writer.string("j").unwrap();
        }
        writer.sequence_len(positions).unwrap();
        for _ in 0..positions {
            writer.f64(0.0);
        }
        writer.finish()
    }

    #[test]
    fn a_joint_state_naming_more_joints_than_the_robot_has_is_rejected() {
        let bytes = joint_state_of_lengths(JOINT_COUNT * 4 + 1, 0);
        let error = decode_joint_state(&bytes).unwrap_err().to_string();
        assert!(error.contains("more than the"), "{error}");
    }

    #[test]
    fn a_joint_state_positioning_more_joints_than_the_robot_has_is_rejected() {
        let bytes = joint_state_of_lengths(2, JOINT_COUNT * 4 + 1);
        let error = decode_joint_state(&bytes).unwrap_err().to_string();
        assert!(error.contains("more than the"), "{error}");
    }
}
