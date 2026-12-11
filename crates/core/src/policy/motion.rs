//! Motion clips for `motion_command` observation layouts.
//!
//! A clip is a `.npz` with `joint_pos` and `joint_vel` arrays of shape
//! `frames × 23`, exactly what `MotionLoader` reads on the robot. Each
//! inference tick consumes one frame and holds the last frame at the end of the
//! clip, which is the deploy stack's behaviour.

#[cfg(feature = "policy")]
use ndarray::{Array2, Ix0, OwnedRepr};
#[cfg(feature = "policy")]
use ndarray_npy::NpzReader;
#[cfg(feature = "policy")]
use std::fs::File;
#[cfg(feature = "policy")]
use std::path::Path;

use crate::protocol::Pose;
use crate::{Error, JOINT_COUNT, Result};

/// Values in one observation frame: positions then velocities.
pub const FRAME_LEN: usize = 2 * JOINT_COUNT;

/// A loaded motion clip.
#[derive(Debug, Clone, PartialEq)]
pub struct MotionClip {
    fps: i32,
    frames: Vec<[f32; FRAME_LEN]>,
    /// World pose of the base at frame 0, when the clip records it.
    start_base: Option<Pose>,
}

impl MotionClip {
    /// Build a clip from frames that are already in `[pos, vel]` order.
    pub fn from_frames(fps: i32, frames: Vec<[f32; FRAME_LEN]>) -> Result<Self> {
        if frames.is_empty() {
            return Err(Error::Policy("motion clip has no frames".into()));
        }
        Ok(Self {
            fps,
            frames,
            start_base: None,
        })
    }

    /// World pose of the base at the first frame.
    ///
    /// Get-up clips are recorded from a lying start, and the base pose is what
    /// makes that start reproducible; a clip without `body_pos_w`/
    /// `body_quat_w` cannot say where it begins.
    pub fn start_base(&self) -> Option<Pose> {
        self.start_base
    }

    /// Read a `.npz` clip.
    #[cfg(feature = "policy")]
    pub fn load(path: &Path) -> Result<Self> {
        let file = File::open(path).map_err(|error| Error::io(path, error))?;
        let mut npz = NpzReader::new(file)
            .map_err(|error| Error::Policy(format!("{}: {error}", path.display())))?;

        let fps = read_fps(&mut npz);
        let positions = read_matrix(&mut npz, path, "joint_pos")?;
        let velocities = read_matrix(&mut npz, path, "joint_vel")?;

        if positions.nrows() != velocities.nrows() {
            return Err(Error::Policy(format!(
                "{}: joint_pos has {} frames but joint_vel has {}",
                path.display(),
                positions.nrows(),
                velocities.nrows()
            )));
        }
        for (name, array) in [("joint_pos", &positions), ("joint_vel", &velocities)] {
            if array.ncols() != JOINT_COUNT {
                return Err(Error::Policy(format!(
                    "{}: {name} has {} columns, expected {JOINT_COUNT}",
                    path.display(),
                    array.ncols()
                )));
            }
        }

        let frames = positions
            .rows()
            .into_iter()
            .zip(velocities.rows())
            .map(|(position, velocity)| {
                let mut frame = [0.0f32; FRAME_LEN];
                for (slot, value) in frame.iter_mut().zip(position.iter().chain(velocity.iter())) {
                    *slot = *value;
                }
                frame
            })
            .collect();

        let start_base = read_start_base(&mut npz);

        Ok(Self {
            fps,
            frames,
            start_base,
        })
    }

    /// Frames per second as recorded in the clip; `0` when it was not readable.
    pub fn fps(&self) -> i32 {
        self.fps
    }

    pub fn len(&self) -> usize {
        self.frames.len()
    }

    pub fn is_empty(&self) -> bool {
        self.frames.is_empty()
    }

    /// Frame `index`, held at the last frame past the end.
    pub fn frame(&self, index: usize) -> &[f32] {
        let last = self.frames.len() - 1;
        &self.frames[index.min(last)]
    }
}

#[cfg(feature = "policy")]
fn read_matrix(npz: &mut NpzReader<File>, path: &Path, name: &str) -> Result<Array2<f32>> {
    npz.by_name(name).map_err(|error| {
        Error::Policy(format!(
            "{}: no readable `{name}` array ({error}); expected a frames×{JOINT_COUNT} float \
             array (the archive holds: {})",
            path.display(),
            entry_names(path)
        ))
    })
}

/// Entry names in the archive, for the error message when an array is missing.
///
/// Reading the directory also proves the archive itself is usable, which is
/// the usual failure: an upstream clip compressed with a codec this build does
/// not carry.
#[cfg(feature = "policy")]
fn entry_names(path: &Path) -> String {
    let Ok(file) = File::open(path) else {
        return "unreadable file".to_string();
    };
    let Ok(mut archive) = zip::ZipArchive::new(file) else {
        return "not a zip archive".to_string();
    };
    let names: Vec<String> = (0..archive.len())
        .filter_map(|index| {
            archive
                .by_index(index)
                .ok()
                .map(|entry| entry.name().to_string())
        })
        .collect();
    if names.is_empty() {
        "nothing".to_string()
    } else {
        names.join(", ")
    }
}

/// Base pose at the first frame, from Isaac Lab's `body_*_w` arrays.
///
/// Those arrays are `frames × bodies × values` and hold `w, x, y, z`
/// quaternions; the protocol uses ROS `x, y, z, w`. Missing arrays are not an
/// error — only get-up and motion-tracking scenarios need them.
#[cfg(feature = "policy")]
fn read_start_base(npz: &mut NpzReader<File>) -> Option<Pose> {
    use ndarray::Ix3;

    let positions = npz.by_name::<OwnedRepr<f32>, Ix3>("body_pos_w").ok()?;
    let quaternions = npz.by_name::<OwnedRepr<f32>, Ix3>("body_quat_w").ok()?;
    let position = positions.index_axis(ndarray::Axis(0), 0);
    let quaternion = quaternions.index_axis(ndarray::Axis(0), 0);
    let (p, q) = (position.row(0), quaternion.row(0));
    Some(Pose {
        position: [p[0], p[1], p[2]],
        orientation: [q[1], q[2], q[3], q[0]],
    })
}

/// `fps` is metadata only, so an unexpected integer width is not an error.
#[cfg(feature = "policy")]
fn read_fps(npz: &mut NpzReader<File>) -> i32 {
    if let Ok(value) = npz.by_name::<OwnedRepr<i32>, Ix0>("fps") {
        return value.into_scalar();
    }
    if let Ok(value) = npz.by_name::<OwnedRepr<i64>, Ix0>("fps") {
        return value.into_scalar() as i32;
    }
    0
}

#[cfg(all(test, feature = "policy"))]
mod tests {
    use super::*;
    use ndarray::{Array0, Array3};
    use ndarray_npy::NpzWriter;

    fn scratch(name: &str) -> std::path::PathBuf {
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        std::env::temp_dir().join(format!("robospace-motion-{name}-{nanos}.npz"))
    }

    fn write_clip(path: &Path, frames: usize, joints: usize) {
        let file = File::create(path).unwrap();
        let mut npz = NpzWriter::new(file);
        npz.add_array("fps", &Array0::from_elem((), 30i32)).unwrap();
        let positions = Array2::from_shape_fn((frames, joints), |(frame, joint)| {
            (frame * 100 + joint) as f32
        });
        let velocities = Array2::from_shape_fn((frames, joints), |(frame, joint)| {
            -((frame * 100 + joint) as f32)
        });
        npz.add_array("joint_pos", &positions).unwrap();
        npz.add_array("joint_vel", &velocities).unwrap();
        npz.finish().unwrap();
    }

    #[test]
    fn reads_positions_then_velocities() {
        let path = scratch("ok");
        write_clip(&path, 3, JOINT_COUNT);
        let clip = MotionClip::load(&path).unwrap();
        assert_eq!(clip.fps(), 30);
        assert_eq!(clip.len(), 3);

        let frame = clip.frame(1);
        assert_eq!(frame.len(), FRAME_LEN);
        assert!((frame[0] - 100.0).abs() < 1e-6);
        assert!((frame[JOINT_COUNT] + 100.0).abs() < 1e-6);
        // Past the end the last frame is held.
        assert_eq!(clip.frame(99), clip.frame(2));
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn rejects_the_wrong_joint_count() {
        let path = scratch("columns");
        write_clip(&path, 2, JOINT_COUNT - 1);
        let error = MotionClip::load(&path).unwrap_err().to_string();
        assert!(error.contains("columns"), "{error}");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn rejects_a_file_without_the_arrays() {
        let path = scratch("empty");
        let file = File::create(&path).unwrap();
        let npz = NpzWriter::new(file);
        npz.finish().unwrap();
        let error = MotionClip::load(&path).unwrap_err().to_string();
        assert!(error.contains("joint_pos"), "{error}");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn builds_a_clip_from_frames() {
        let clip = MotionClip::from_frames(50, vec![[0.0; FRAME_LEN]; 2]).unwrap();
        assert_eq!(clip.fps(), 50);
        assert_eq!(clip.len(), 2);
        assert!(!clip.is_empty());
        assert!(clip.start_base().is_none());
        assert!(clip.frame(0).iter().all(|value| *value == 0.0));

        let error = MotionClip::from_frames(50, Vec::new())
            .unwrap_err()
            .to_string();
        assert!(error.contains("no frames"), "{error}");
    }

    #[test]
    fn rejects_a_clip_whose_arrays_disagree() {
        let path = scratch("mismatch");
        let file = File::create(&path).unwrap();
        let mut npz = NpzWriter::new(file);
        let positions = Array2::from_elem((2, JOINT_COUNT), 0.0f32);
        let velocities = Array2::from_elem((3, JOINT_COUNT), 0.0f32);
        npz.add_array("joint_pos", &positions).unwrap();
        npz.add_array("joint_vel", &velocities).unwrap();
        npz.finish().unwrap();

        let error = MotionClip::load(&path).unwrap_err().to_string();
        assert!(error.contains("joint_pos has 2 frames"), "{error}");
        assert!(error.contains("joint_vel has 3"), "{error}");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn names_the_arrays_the_archive_holds() {
        let path = scratch("only-pos");
        let file = File::create(&path).unwrap();
        let mut npz = NpzWriter::new(file);
        npz.add_array("joint_pos", &Array2::from_elem((1, JOINT_COUNT), 0.0f32))
            .unwrap();
        npz.finish().unwrap();

        let error = MotionClip::load(&path).unwrap_err().to_string();
        assert!(error.contains("joint_vel"), "{error}");
        assert!(error.contains("joint_pos"), "{error}");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn reads_the_recorded_base_pose_and_a_64_bit_fps() {
        let path = scratch("base");
        let file = File::create(&path).unwrap();
        let mut npz = NpzWriter::new(file);
        npz.add_array("fps", &Array0::from_elem((), 60i64)).unwrap();
        npz.add_array("joint_pos", &Array2::from_elem((2, JOINT_COUNT), 0.0f32))
            .unwrap();
        npz.add_array("joint_vel", &Array2::from_elem((2, JOINT_COUNT), 0.0f32))
            .unwrap();
        let positions = Array3::from_shape_fn((2, 1, 3), |(_, _, axis)| axis as f32 + 1.0);
        let quaternions = Array3::from_shape_fn(
            (2, 1, 4),
            |(_, _, axis)| {
                if axis == 0 { 1.0f32 } else { 0.0f32 }
            },
        );
        npz.add_array("body_pos_w", &positions).unwrap();
        npz.add_array("body_quat_w", &quaternions).unwrap();
        npz.finish().unwrap();

        let clip = MotionClip::load(&path).unwrap();
        assert_eq!(clip.fps(), 60);
        let base = clip.start_base().expect("base pose");
        assert_eq!(base.position, [1.0, 2.0, 3.0]);
        // Isaac Lab stores `w, x, y, z`; the protocol uses `x, y, z, w`.
        assert_eq!(base.orientation, [0.0, 0.0, 0.0, 1.0]);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn a_clip_without_an_fps_array_reports_zero() {
        let path = scratch("no-fps");
        let file = File::create(&path).unwrap();
        let mut npz = NpzWriter::new(file);
        npz.add_array("joint_pos", &Array2::from_elem((1, JOINT_COUNT), 0.0f32))
            .unwrap();
        npz.add_array("joint_vel", &Array2::from_elem((1, JOINT_COUNT), 0.0f32))
            .unwrap();
        npz.finish().unwrap();

        let clip = MotionClip::load(&path).unwrap();
        assert_eq!(clip.fps(), 0);
        assert_eq!(clip.len(), 1);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn entry_names_explains_an_unreadable_archive() {
        assert_eq!(
            entry_names(Path::new("/nonexistent/robospace/none.npz")),
            "unreadable file"
        );

        let path = scratch("not-a-zip");
        std::fs::write(&path, b"plain text").unwrap();
        assert_eq!(entry_names(&path), "not a zip archive");

        let path = scratch("empty-zip");
        let file = File::create(&path).unwrap();
        NpzWriter::new(file).finish().unwrap();
        assert_eq!(entry_names(&path), "nothing");
        std::fs::remove_file(&path).ok();
    }
}
