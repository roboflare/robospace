//! Host depth: 480x270 Z16 from the official torso camera pose.

use crate::protocol::DepthFrame;

pub const WIDTH: u16 = 480;
pub const HEIGHT: u16 = 270;
pub const MAGIC: &[u8; 4] = b"DPTH";

pub fn pixel_direction(
    column: u16,
    row: u16,
    width: u16,
    height: u16,
    hfov_deg: f64,
    vfov_deg: f64,
) -> [f64; 3] {
    let width = f64::from(width.max(1));
    let height = f64::from(height.max(1));
    let fx = (width / 2.0) / (hfov_deg.to_radians() / 2.0).tan();
    let fy = (height / 2.0) / (vfov_deg.to_radians() / 2.0).tan();
    let x = (f64::from(column) + 0.5 - width / 2.0) / fx;
    let y = (f64::from(row) + 0.5 - height / 2.0) / fy;
    // Isaac `world` convention: +X forward, +Y left, +Z up.
    // Image u grows right (−Y) and v grows down (−Z).
    let dir = [1.0, -x, -y];
    let norm = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
    [dir[0] / norm, dir[1] / norm, dir[2] / norm]
}

pub fn rotate(rotation: [f32; 9], vector: [f64; 3]) -> [f64; 3] {
    [
        f64::from(rotation[0]) * vector[0]
            + f64::from(rotation[1]) * vector[1]
            + f64::from(rotation[2]) * vector[2],
        f64::from(rotation[3]) * vector[0]
            + f64::from(rotation[4]) * vector[1]
            + f64::from(rotation[5]) * vector[2],
        f64::from(rotation[6]) * vector[0]
            + f64::from(rotation[7]) * vector[1]
            + f64::from(rotation[8]) * vector[2],
    ]
}

pub struct Cast {
    pub origin: [f32; 3],
    pub rotation: [f32; 9],
    pub width: u16,
    pub height: u16,
    pub hfov_deg: f64,
    pub vfov_deg: f64,
    pub seq: u32,
}

pub fn cast_frame(
    cast: Cast,
    mut ray: impl FnMut([f64; 3], [f64; 3]) -> Option<f64>,
) -> DepthFrame {
    let origin = cast.origin;
    let rotation = cast.rotation;
    let width = cast.width;
    let height = cast.height;
    let hfov_deg = cast.hfov_deg;
    let vfov_deg = cast.vfov_deg;
    let seq = cast.seq;
    let mut millimetres = Vec::with_capacity(usize::from(width) * usize::from(height));
    let origin = [
        f64::from(origin[0]),
        f64::from(origin[1]),
        f64::from(origin[2]),
    ];
    for row in 0..height {
        for column in 0..width {
            let local = pixel_direction(column, row, width, height, hfov_deg, vfov_deg);
            let world = rotate(rotation, local);
            let millimetre = z16(ray(origin, world), local[0]);
            millimetres.push(millimetre);
        }
    }
    DepthFrame {
        status: "online".into(),
        width,
        height,
        seq,
        millimetres,
    }
}

pub fn z16(hit: Option<f64>, axis_x: f64) -> u16 {
    let Some(distance) = hit else {
        return 0;
    };
    if !distance.is_finite() || distance <= 0.0 {
        return 0;
    }
    // RealSense Z16 is depth along the optical axis.
    let axis = (distance * axis_x * 1000.0).round();
    if axis <= 0.0 {
        0
    } else if axis >= f64::from(u16::MAX) {
        u16::MAX
    } else {
        axis as u16
    }
}

pub fn encode(frame: &DepthFrame) -> Vec<u8> {
    let mut out = Vec::with_capacity(12 + frame.millimetres.len() * 2);
    out.extend_from_slice(MAGIC);
    out.extend_from_slice(&frame.width.to_le_bytes());
    out.extend_from_slice(&frame.height.to_le_bytes());
    out.extend_from_slice(&frame.seq.to_le_bytes());
    for value in &frame.millimetres {
        out.extend_from_slice(&value.to_le_bytes());
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn centre_ray_looks_forward_and_z16_uses_the_optical_axis() {
        let centre = pixel_direction(239, 134, 480, 270, 87.0, 58.0);
        assert!(centre[0] > 0.99);
        assert!(centre[1].abs() < 0.01);
        assert!(centre[2].abs() < 0.01);
        let right = pixel_direction(479, 134, 480, 270, 87.0, 58.0);
        assert!(right[1] < 0.0);
        let down = pixel_direction(239, 269, 480, 270, 87.0, 58.0);
        assert!(down[2] < 0.0);
        let _ = pixel_direction(0, 0, 0, 0, 87.0, 58.0);

        let identity = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        let turned = rotate(identity, [1.0, 0.0, 0.0]);
        assert!((turned[0] - 1.0).abs() < 1e-9);

        let sample = |width, height, seq| Cast {
            origin: [0.0, 0.0, 1.0],
            rotation: identity,
            width,
            height,
            hfov_deg: 87.0,
            vfov_deg: 58.0,
            seq,
        };
        let frame = cast_frame(sample(4, 2, 7), |_, _| Some(1.0));
        assert_eq!(frame.width, 4);
        assert_eq!(frame.millimetres.len(), 8);
        assert!(frame.millimetres.iter().any(|value| *value > 900));
        let miss = cast_frame(sample(1, 1, 1), |_, _| Some(f64::NAN));
        assert_eq!(miss.millimetres, vec![0]);
        let none = cast_frame(sample(1, 1, 1), |_, _| None);
        assert_eq!(none.millimetres, vec![0]);
        let tiny = cast_frame(sample(1, 1, 1), |_, _| Some(0.0001));
        assert_eq!(tiny.millimetres, vec![0]);
        let far = cast_frame(sample(1, 1, 1), |_, _| Some(100.0));
        assert_eq!(far.millimetres, vec![u16::MAX]);
        let behind = cast_frame(sample(1, 1, 1), |_, _| Some(-1.0));
        assert_eq!(behind.millimetres, vec![0]);
        assert_eq!(z16(None, 1.0), 0);
        assert_eq!(z16(Some(f64::NAN), 1.0), 0);
        assert_eq!(z16(Some(-1.0), 1.0), 0);
        assert_eq!(z16(Some(0.0001), 1.0), 0);
        assert_eq!(z16(Some(1.0), 1.0), 1000);
        assert_eq!(z16(Some(100.0), 1.0), u16::MAX);
        let bytes = encode(&frame);
        assert_eq!(&bytes[..4], MAGIC);
        assert_eq!(u16::from_le_bytes([bytes[4], bytes[5]]), 4);
        assert_eq!(bytes.len(), 12 + 16);
    }
}
