//! Motion clips for `motion_command` observation layouts.
//!
//! A clip is a `.npz` with `joint_pos` and `joint_vel` arrays of shape
//! `frames × 23`, exactly what `MotionLoader` reads on the robot. Each
//! inference tick consumes one frame and holds the last frame at the end of the
//! clip, which is the deploy stack's behaviour.

use std::path::Path;

#[cfg(feature = "policy")]
use ndarray::{Array2, Ix0, OwnedRepr};
#[cfg(feature = "policy")]
use ndarray_npy::NpzReader;
#[cfg(feature = "policy")]
use std::fs::File;

use crate::{Error, JOINT_COUNT, Result};

/// Values in one observation frame: positions then velocities.
pub const FRAME_LEN: usize = 2 * JOINT_COUNT;

/// A loaded motion clip.
#[derive(Debug, Clone, PartialEq)]
pub struct MotionClip {
    fps: i32,
    frames: Vec<[f32; FRAME_LEN]>,
}

impl MotionClip {
    /// Build a clip from frames that are already in `[pos, vel]` order.
    pub fn from_frames(fps: i32, frames: Vec<[f32; FRAME_LEN]>) -> Result<Self> {
        if frames.is_empty() {
            return Err(Error::Policy("motion clip has no frames".into()));
        }
        Ok(Self { fps, frames })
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

        Self::from_frames(fps, frames)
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
            "{}: no readable `{name}` array ({error}); expected a frames×{JOINT_COUNT} float array",
            path.display()
        ))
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
    use ndarray::Array0;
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
}
