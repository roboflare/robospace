//! Damiao MIT frame used by ROBOTO ORIGIN motor drivers.
//!
//! The packer truncates, matching the reference driver's float-to-uint cast.

pub const CMD_ENABLE: [u8; 8] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC];
pub const CMD_DISABLE: [u8; 8] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD];
pub const CMD_SET_ZERO: [u8; 8] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE];
pub const CMD_CLEAR_ERROR: [u8; 8] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB];

/// Damiao feedback ERR nibble: disabled, enabled, undervoltage.
pub const ERR_DISABLED: u8 = 0;
pub const ERR_ENABLED: u8 = 1;
pub const ERR_UNDERVOLTAGE: u8 = 9;

/// Ambient MOS / rotor temperatures at idle. The RoboParty driver reads D6/D7 as °C.
pub const IDLE_MOS_TEMP_C: u8 = 35;
pub const IDLE_ROTOR_TEMP_C: u8 = 35;
const THERMAL_AMBIENT_C: f32 = 35.0;

const POSITION_BITS_MAX: f32 = 65_535.0;
const SMALL_BITS_MAX: f32 = 4_095.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DmLimits {
    pub position: f32,
    pub velocity: f32,
    pub torque: f32,
    pub kp: f32,
    pub kd: f32,
}

impl DmLimits {
    /// `DM10010L_48V`, hips, knees and waist.
    pub const LEG: Self = Self {
        position: 12.5,
        velocity: 25.0,
        torque: 200.0,
        kp: 500.0,
        kd: 5.0,
    };

    /// `DM4340P_48V`, ankles and arms.
    pub const ARM: Self = Self {
        position: 12.5,
        velocity: 20.0,
        torque: 28.0,
        kp: 500.0,
        kd: 5.0,
    };

    pub fn for_joint(index: usize) -> Self {
        // Ankles (4, 5, 10, 11) and both arms (13..23) are the smaller motor.
        let ankle = matches!(index, 4 | 5 | 10 | 11);
        if ankle || index >= 13 {
            Self::ARM
        } else {
            Self::LEG
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MitCommand {
    pub position: f32,
    pub velocity: f32,
    pub kp: f32,
    pub kd: f32,
    pub torque: f32,
}

pub fn is_service_frame(data: &[u8; 8]) -> bool {
    *data == CMD_ENABLE || *data == CMD_DISABLE || *data == CMD_SET_ZERO || *data == CMD_CLEAR_ERROR
}

pub fn encode_mit(command: &MitCommand, limits: DmLimits) -> [u8; 8] {
    let position = range_map(
        command.position.clamp(-limits.position, limits.position),
        -limits.position,
        limits.position,
        0.0,
        POSITION_BITS_MAX,
    ) as u16;
    let velocity = range_map(
        command.velocity.clamp(-limits.velocity, limits.velocity),
        -limits.velocity,
        limits.velocity,
        0.0,
        SMALL_BITS_MAX,
    ) as u16;
    let kp = range_map(
        command.kp.clamp(0.0, limits.kp),
        0.0,
        limits.kp,
        0.0,
        SMALL_BITS_MAX,
    ) as u16;
    let kd = range_map(
        command.kd.clamp(0.0, limits.kd),
        0.0,
        limits.kd,
        0.0,
        SMALL_BITS_MAX,
    ) as u16;
    let torque = range_map(
        command.torque.clamp(-limits.torque, limits.torque),
        -limits.torque,
        limits.torque,
        0.0,
        SMALL_BITS_MAX,
    ) as u16;
    [
        (position >> 8) as u8,
        position as u8,
        (velocity >> 4) as u8,
        (((velocity & 0x0F) << 4) | (kp >> 8)) as u8,
        kp as u8,
        (kd >> 4) as u8,
        (((kd & 0x0F) << 4) | (torque >> 8)) as u8,
        torque as u8,
    ]
}

pub fn decode_mit(bytes: &[u8; 8], limits: DmLimits) -> MitCommand {
    let position_raw = (u16::from(bytes[0]) << 8) | u16::from(bytes[1]);
    let velocity_raw = (u16::from(bytes[2]) << 4) | ((u16::from(bytes[3]) & 0xF0) >> 4);
    let kp_raw = ((u16::from(bytes[3]) & 0x0F) << 8) | u16::from(bytes[4]);
    let kd_raw = (u16::from(bytes[5]) << 4) | ((u16::from(bytes[6]) & 0xF0) >> 4);
    let torque_raw = ((u16::from(bytes[6]) & 0x0F) << 8) | u16::from(bytes[7]);
    MitCommand {
        position: range_map(
            f32::from(position_raw),
            0.0,
            POSITION_BITS_MAX,
            -limits.position,
            limits.position,
        ),
        velocity: range_map(
            f32::from(velocity_raw),
            0.0,
            SMALL_BITS_MAX,
            -limits.velocity,
            limits.velocity,
        ),
        kp: range_map(f32::from(kp_raw), 0.0, SMALL_BITS_MAX, 0.0, limits.kp),
        kd: range_map(f32::from(kd_raw), 0.0, SMALL_BITS_MAX, 0.0, limits.kd),
        torque: range_map(
            f32::from(torque_raw),
            0.0,
            SMALL_BITS_MAX,
            -limits.torque,
            limits.torque,
        ),
    }
}

pub fn encode_feedback(
    position: f32,
    velocity: f32,
    torque: f32,
    limits: DmLimits,
    can_id: u16,
    err: u8,
) -> [u8; 8] {
    encode_feedback_temps(
        position,
        velocity,
        torque,
        limits,
        can_id,
        err,
        (IDLE_MOS_TEMP_C, IDLE_ROTOR_TEMP_C),
    )
}

pub fn encode_feedback_temps(
    position: f32,
    velocity: f32,
    torque: f32,
    limits: DmLimits,
    can_id: u16,
    err: u8,
    temps: (u8, u8),
) -> [u8; 8] {
    let (mos_c, rotor_c) = temps;
    let position = range_map(
        position.clamp(-limits.position, limits.position),
        -limits.position,
        limits.position,
        0.0,
        POSITION_BITS_MAX,
    ) as u16;
    let velocity = range_map(
        velocity.clamp(-limits.velocity, limits.velocity),
        -limits.velocity,
        limits.velocity,
        0.0,
        SMALL_BITS_MAX,
    ) as u16;
    let torque = range_map(
        torque.clamp(-limits.torque, limits.torque),
        -limits.torque,
        limits.torque,
        0.0,
        SMALL_BITS_MAX,
    ) as u16;
    // Damiao D0 is ERR in the high nibble and a 4-bit motor id in the low
    // nibble. RoboParty matches the reply by Master ID on the CAN header, so
    // ids 17..23 stay distinct even though the low nibble aliases 1..7.
    [
        ((err & 0x0F) << 4) | ((can_id as u8) & 0x0F),
        (position >> 8) as u8,
        position as u8,
        (velocity >> 4) as u8,
        (((velocity & 0x0F) << 4) | (torque >> 8)) as u8,
        torque as u8,
        mos_c,
        rotor_c,
    ]
}

/// First-order MOS / rotor heating from joint torque. Idle settles at 35 °C.
pub fn step_temps(mos_c: f32, rotor_c: f32, torque_nm: f32) -> (f32, f32) {
    let heat = torque_nm.abs();
    let mos = (mos_c + heat * 0.08 - (mos_c - THERMAL_AMBIENT_C) * 0.04).clamp(20.0, 125.0);
    let rotor = (rotor_c + heat * 0.12 - (rotor_c - THERMAL_AMBIENT_C) * 0.03).clamp(20.0, 140.0);
    (mos, rotor)
}

pub fn temp_byte(celsius: f32) -> u8 {
    celsius.round().clamp(0.0, 255.0) as u8
}

fn range_map(x: f32, in_min: f32, in_max: f32, out_min: f32, out_max: f32) -> f32 {
    if (in_max - in_min).abs() < f32::EPSILON {
        return out_min;
    }
    let t = (x - in_min) / (in_max - in_min);
    out_min + t * (out_max - out_min)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mit_round_trip_is_within_one_quantum() {
        let limits = DmLimits::LEG;
        let command = MitCommand {
            position: 0.5,
            velocity: 0.0,
            kp: 80.0,
            kd: 1.0,
            torque: 0.0,
        };
        let bytes = encode_mit(&command, limits);
        let back = decode_mit(&bytes, limits);
        assert!((back.position - 0.5).abs() < 0.001);
        assert!((back.kp - 80.0).abs() < 0.2);
        let zero = DmLimits {
            position: 0.0,
            velocity: 0.0,
            torque: 0.0,
            kp: 0.0,
            kd: 0.0,
        };
        let _ = encode_mit(
            &MitCommand {
                position: 100.0,
                velocity: 100.0,
                kp: 100.0,
                kd: 100.0,
                torque: 100.0,
            },
            zero,
        );
        let _ = encode_feedback(0.0, 0.0, 0.0, zero, 1, ERR_DISABLED);
        assert_eq!(
            encode_feedback(0.0, 0.0, 0.0, DmLimits::LEG, 4, ERR_ENABLED)[0],
            0x14
        );
        assert_eq!(
            encode_feedback(0.0, 0.0, 0.0, DmLimits::LEG, 23, ERR_ENABLED)[0],
            0x17
        );
        let idle = encode_feedback(0.0, 0.0, 0.0, DmLimits::LEG, 23, ERR_ENABLED);
        assert_eq!(idle[6], IDLE_MOS_TEMP_C);
        assert_eq!(idle[7], IDLE_ROTOR_TEMP_C);
        assert_eq!(idle[0] & 0x0F, 7);
        let hot = encode_feedback_temps(0.0, 0.0, 0.0, DmLimits::LEG, 23, ERR_ENABLED, (48, 51));
        assert_eq!(hot[6], 48);
        assert_eq!(hot[7], 51);
        let (mos, rotor) = step_temps(35.0, 35.0, 20.0);
        assert!(mos > 35.0 && rotor > mos);
        let (cool_mos, cool_rotor) = step_temps(mos, rotor, 0.0);
        assert!(cool_mos < mos && cool_rotor < rotor);
        assert_eq!(temp_byte(35.4), 35);
        assert_eq!(temp_byte(-1.0), 0);
        assert_eq!(temp_byte(300.0), 255);
        assert_eq!(
            encode_feedback(0.0, 0.0, 0.0, DmLimits::LEG, 4, ERR_DISABLED)[0],
            0x04
        );
        assert_eq!(
            encode_feedback(0.0, 0.0, 0.0, DmLimits::LEG, 4, ERR_UNDERVOLTAGE)[0],
            0x94
        );
        let _ = encode_mit(
            &MitCommand {
                position: 100.0,
                velocity: -100.0,
                kp: 0.0,
                kd: 0.0,
                torque: -100.0,
            },
            DmLimits::LEG,
        );
        assert!(is_service_frame(&CMD_ENABLE));
        assert!(is_service_frame(&CMD_DISABLE));
        assert!(is_service_frame(&CMD_SET_ZERO));
        assert!(is_service_frame(&CMD_CLEAR_ERROR));
        assert!(!is_service_frame(&[0; 8]));
        assert_eq!(DmLimits::for_joint(0), DmLimits::LEG);
        assert_eq!(DmLimits::for_joint(4), DmLimits::ARM);
        assert_eq!(DmLimits::for_joint(11), DmLimits::ARM);
        assert_eq!(DmLimits::for_joint(12), DmLimits::LEG);
        assert_eq!(DmLimits::for_joint(13), DmLimits::ARM);
        assert_eq!(DmLimits::for_joint(22), DmLimits::ARM);
    }
}
