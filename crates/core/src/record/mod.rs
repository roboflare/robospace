//! `.rosrec` recordings: one snapshot per tick, plus the provenance needed to
//! say what produced them.
//!
//! The file is deliberately simple: a magic string, one postcard-encoded
//! header and a length-prefixed postcard snapshot per tick. Postcard is
//! compact, versioned by the schema field in the header, and needs no schema
//! registry, which keeps replay working years later without a dependency that
//! can drift.
//!
//! ```text
//! "ROSREC01"            8 bytes
//! u32 LE header length
//! header                RecordingHeader
//! { u32 LE len, snapshot } * ticks
//! ```
//!
//! The header carries the policy source, spec name and model SHA-256, so a
//! recording always says which policy produced it — the same guarantee the run
//! report makes.

use std::fs::File;
use std::io::{BufWriter, Read, Write};
use std::path::Path;

use crate::errors::{Error, Result};
use crate::policy::ActuatorMode;
use crate::protocol::{PolicyState, Snapshot, Terrain};
use crate::{JOINT_COUNT, SCHEMA_VERSION};

/// File magic; the trailing version is bumped only if the framing changes.
pub const MAGIC: [u8; 8] = *b"ROSREC01";

/// Engine settings that affect the recorded run.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RecordedConfig {
    pub rate_hz: u32,
    pub fixed_base: bool,
    pub seed: u64,
    pub actuator_mode: ActuatorMode,
    pub obs_noise: f32,
    pub act_latency_ms: f32,
    pub init_jitter: f32,
    pub cmd_ramp_s: f32,
    pub clip_cmd: [f32; 6],
}

/// What a recording says about itself.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RecordingHeader {
    /// Wire schema of the snapshots inside.
    pub schema: u32,
    /// Version of the binary that wrote the file.
    pub writer: String,
    pub scenario: String,
    pub terrain: Terrain,
    /// Backend that produced the snapshots, e.g. `mujoco`.
    pub backend: String,
    /// The policy that actually ran.
    pub policy: PolicyState,
    pub config: RecordedConfig,
    /// Number of joints per snapshot; a guard against a mismatched build.
    pub joint_count: usize,
    /// Requested duration, seconds.
    pub duration_s: f32,
}

impl RecordingHeader {
    /// Refuse a file this build cannot read.
    pub fn validate(&self) -> Result<()> {
        if self.schema != SCHEMA_VERSION {
            return Err(Error::Config(format!(
                "recording was written with schema {} but this build speaks {SCHEMA_VERSION}; \
                 re-record it with the current `robospace`",
                self.schema
            )));
        }
        if self.joint_count != JOINT_COUNT {
            return Err(Error::Config(format!(
                "recording has {} joints but this build has {JOINT_COUNT}",
                self.joint_count
            )));
        }
        Ok(())
    }
}

/// Streams snapshots into a `.rosrec` file.
pub struct RecordingWriter {
    out: BufWriter<File>,
    frames: u64,
}

impl RecordingWriter {
    /// Create `path` and write the header.
    pub fn create(path: &Path, header: &RecordingHeader) -> Result<Self> {
        header.validate()?;
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent).map_err(|error| Error::io(parent, error))?;
            }
        }
        let file = File::create(path).map_err(|error| Error::io(path, error))?;
        let mut writer = Self {
            out: BufWriter::new(file),
            frames: 0,
        };
        writer.write_all(&MAGIC)?;
        let bytes = postcard::to_stdvec(header)
            .map_err(|error| Error::Config(format!("encoding the recording header: {error}")))?;
        writer.write_all(&(bytes.len() as u32).to_le_bytes())?;
        writer.write_all(&bytes)?;
        Ok(writer)
    }

    /// Append one snapshot.
    pub fn push(&mut self, snapshot: &Snapshot) -> Result<()> {
        let bytes = postcard::to_stdvec(snapshot)
            .map_err(|error| Error::Config(format!("encoding a snapshot: {error}")))?;
        self.write_all(&(bytes.len() as u32).to_le_bytes())?;
        self.write_all(&bytes)?;
        self.frames += 1;
        Ok(())
    }

    /// Number of snapshots written so far.
    pub fn frames(&self) -> u64 {
        self.frames
    }

    /// Flush and close; returns the frame count.
    pub fn finish(mut self) -> Result<u64> {
        self.out
            .flush()
            .map_err(|error| Error::Config(format!("flushing the recording: {error}")))?;
        Ok(self.frames)
    }

    fn write_all(&mut self, bytes: &[u8]) -> Result<()> {
        self.out
            .write_all(bytes)
            .map_err(|error| Error::Config(format!("writing the recording: {error}")))
    }
}

impl Drop for RecordingWriter {
    fn drop(&mut self) {
        // A dropped writer still flushes what it has; `finish` only reports
        // the count, so an early return in the caller cannot lose data.
        let _ = self.out.flush();
    }
}

/// A recording held in memory.
#[derive(Debug, Clone, PartialEq)]
pub struct Recording {
    pub header: RecordingHeader,
    pub frames: Vec<Snapshot>,
}

impl Recording {
    /// Read and validate a `.rosrec` file.
    pub fn open(path: &Path) -> Result<Self> {
        let mut bytes = Vec::new();
        File::open(path)
            .map_err(|error| Error::io(path, error))?
            .read_to_end(&mut bytes)
            .map_err(|error| Error::io(path, error))?;
        Self::from_bytes(&bytes)
            .map_err(|error| Error::Config(format!("{}: {error}", path.display())))
    }

    /// Parse a recording from memory; also used by the unit tests.
    pub fn from_bytes(bytes: &[u8]) -> Result<Self> {
        if bytes.len() < MAGIC.len() || bytes[..MAGIC.len()] != MAGIC {
            return Err(Error::Config(
                "not a robospace recording (bad magic)".to_string(),
            ));
        }
        let mut cursor = MAGIC.len();
        let header_len = read_u32(bytes, &mut cursor)? as usize;
        let header: RecordingHeader = postcard::from_bytes(slice(bytes, &mut cursor, header_len)?)
            .map_err(|error| Error::Config(format!("decoding the header: {error}")))?;
        header.validate()?;

        let mut frames = Vec::new();
        while cursor < bytes.len() {
            let len = read_u32(bytes, &mut cursor)? as usize;
            let snapshot: Snapshot = postcard::from_bytes(slice(bytes, &mut cursor, len)?)
                .map_err(|error| {
                    Error::Config(format!("decoding frame {}: {error}", frames.len()))
                })?;
            frames.push(snapshot);
        }
        Ok(Self { header, frames })
    }

    /// Simulated time covered by the frames.
    pub fn sim_time(&self) -> f64 {
        self.frames.last().map_or(0.0, |snapshot| snapshot.sim_time)
    }

    /// The last frame, when the recording is not empty.
    pub fn last(&self) -> Option<&Snapshot> {
        self.frames.last()
    }

    /// A one-line description for `replay`.
    pub fn summary(&self) -> String {
        let last = self.last();
        let distance = last.map_or(0.0, |snapshot| snapshot.gait.distance_m);
        let fell = last
            .and_then(|snapshot| snapshot.gait.fall_time)
            .map_or_else(|| "no".to_string(), |time| format!("at {time:.2} s"));
        format!(
            "{}  {} frames  {:.2} s  terrain {}  fell {}  distance {:.2} m",
            self.header.scenario,
            self.frames.len(),
            self.sim_time(),
            self.header.terrain,
            fell,
            distance
        )
    }
}

fn read_u32(bytes: &[u8], cursor: &mut usize) -> Result<u32> {
    let slice = slice(bytes, cursor, 4)?;
    Ok(u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]))
}

fn slice<'a>(bytes: &'a [u8], cursor: &mut usize, len: usize) -> Result<&'a [u8]> {
    let end = cursor
        .checked_add(len)
        .filter(|end| *end <= bytes.len())
        .ok_or_else(|| {
            Error::Config(format!(
                "truncated recording at byte {cursor} (wanted {len} more of {} total)",
                bytes.len()
            ))
        })?;
    let slice = &bytes[*cursor..end];
    *cursor = end;
    Ok(slice)
}

#[cfg(test)]
mod tests_support {
    use super::*;

    pub(super) fn header() -> RecordingHeader {
        RecordingHeader {
            schema: SCHEMA_VERSION,
            writer: "test".to_string(),
            scenario: "walk-straight".to_string(),
            terrain: Terrain::Flat,
            backend: "mujoco".to_string(),
            policy: PolicyState {
                source: crate::protocol::PolicySource::OfficialFallback,
                spec: "default".to_string(),
                model: "policy.onnx".to_string(),
                sha256: Some("abc".to_string()),
                ..PolicyState::default()
            },
            config: RecordedConfig {
                rate_hz: 1000,
                fixed_base: false,
                seed: 3,
                actuator_mode: ActuatorMode::PdTorque,
                obs_noise: 0.0,
                act_latency_ms: 0.0,
                init_jitter: 0.0,
                cmd_ramp_s: 0.0,
                clip_cmd: [-0.4, 0.6, -0.4, 0.4, -0.8, 0.8],
            },
            joint_count: JOINT_COUNT,
            duration_s: 1.0,
        }
    }

    fn scratch(name: &str) -> std::path::PathBuf {
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        std::env::temp_dir().join(format!("robospace-rec-{name}-{nanos}.rosrec"))
    }

    #[test]
    fn a_recording_round_trips() {
        let path = scratch("round-trip");
        let mut writer = RecordingWriter::create(&path, &header()).unwrap();
        for tick in 0..5 {
            let snapshot = Snapshot {
                seq: tick,
                sim_time: tick as f64 * 0.001,
                ..Snapshot::default()
            };
            writer.push(&snapshot).unwrap();
        }
        assert_eq!(writer.finish().unwrap(), 5);

        let recording = Recording::open(&path).unwrap();
        assert_eq!(recording.frames.len(), 5);
        assert_eq!(recording.frames[4].seq, 4);
        assert_eq!(recording.header.policy.sha256.as_deref(), Some("abc"));
        assert_eq!(recording.header.config.seed, 3);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn a_foreign_file_is_rejected() {
        let error = Recording::from_bytes(b"not a recording at all").unwrap_err();
        assert!(error.to_string().contains("bad magic"), "{error}");
    }

    #[test]
    fn a_truncated_frame_is_reported() {
        let path = scratch("truncated");
        let mut writer = RecordingWriter::create(&path, &header()).unwrap();
        writer.push(&Snapshot::default()).unwrap();
        writer.finish().unwrap();

        let mut bytes = std::fs::read(&path).unwrap();
        bytes.truncate(bytes.len() - 4);
        let error = Recording::from_bytes(&bytes).unwrap_err();
        assert!(error.to_string().contains("truncated"), "{error}");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn a_different_schema_is_refused() {
        let mut header = header();
        header.schema = SCHEMA_VERSION + 1;
        let error = header.validate().unwrap_err();
        assert!(error.to_string().contains("schema"), "{error}");
    }
}

#[cfg(test)]
mod more_tests {
    use super::tests_support::*;
    use super::*;

    #[test]
    fn a_different_joint_count_is_refused() {
        let mut header = header();
        header.joint_count = JOINT_COUNT - 1;
        let error = header.validate().unwrap_err();
        assert!(error.to_string().contains("joints"), "{error}");
    }

    #[test]
    fn nested_directories_are_created() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("a/b/run.rosrec");
        let mut writer = RecordingWriter::create(&path, &header()).unwrap();
        assert_eq!(writer.frames(), 0);
        writer.push(&Snapshot::default()).unwrap();
        assert_eq!(writer.frames(), 1);
        // Dropping without `finish` still flushes what was written.
        drop(writer);
        let recording = Recording::open(&path).unwrap();
        assert_eq!(recording.frames.len(), 1);
    }

    #[test]
    fn the_summary_describes_the_run() {
        let mut recording = Recording {
            header: header(),
            frames: Vec::new(),
        };
        assert_eq!(recording.sim_time(), 0.0);
        assert!(recording.last().is_none());
        assert!(
            recording.summary().contains("0 frames"),
            "{}",
            recording.summary()
        );
        assert!(recording.summary().contains("fell no"));

        recording.frames.push(Snapshot {
            sim_time: 1.25,
            gait: crate::protocol::GaitState {
                distance_m: 0.75,
                fall_time: Some(1.1),
                ..Default::default()
            },
            ..Snapshot::default()
        });
        assert_eq!(recording.sim_time(), 1.25);
        assert_eq!(recording.last().unwrap().sim_time, 1.25);
        let summary = recording.summary();
        assert!(summary.contains("1 frames"), "{summary}");
        assert!(summary.contains("1.25 s"), "{summary}");
        assert!(summary.contains("fell at 1.10 s"), "{summary}");
        assert!(summary.contains("distance 0.75 m"), "{summary}");
    }

    #[test]
    fn open_reports_a_missing_file() {
        let error = Recording::open(std::path::Path::new("/definitely/not/here.rosrec"))
            .unwrap_err()
            .to_string();
        assert!(error.contains("io error"), "{error}");
    }

    #[test]
    fn a_corrupt_header_is_reported() {
        let mut bytes = MAGIC.to_vec();
        let garbage = [0xffu8, 0xff, 0xff];
        bytes.extend_from_slice(&(garbage.len() as u32).to_le_bytes());
        bytes.extend_from_slice(&garbage);
        let error = Recording::from_bytes(&bytes).unwrap_err().to_string();
        assert!(error.contains("decoding the header"), "{error}");
    }

    #[test]
    fn a_corrupt_frame_is_reported() {
        let mut bytes = MAGIC.to_vec();
        let header_bytes = postcard::to_stdvec(&header()).unwrap();
        bytes.extend_from_slice(&(header_bytes.len() as u32).to_le_bytes());
        bytes.extend_from_slice(&header_bytes);
        bytes.extend_from_slice(&4u32.to_le_bytes());
        bytes.extend_from_slice(&[0xff; 4]);
        let error = Recording::from_bytes(&bytes).unwrap_err().to_string();
        assert!(error.contains("decoding frame 0"), "{error}");
    }

    #[test]
    fn a_header_length_past_the_end_is_truncated() {
        let mut bytes = MAGIC.to_vec();
        bytes.extend_from_slice(&1024u32.to_le_bytes());
        let error = Recording::from_bytes(&bytes).unwrap_err().to_string();
        assert!(error.contains("truncated"), "{error}");
    }

    #[test]
    fn a_recording_with_no_frames_opens() {
        let mut bytes = MAGIC.to_vec();
        let header_bytes = postcard::to_stdvec(&header()).unwrap();
        bytes.extend_from_slice(&(header_bytes.len() as u32).to_le_bytes());
        bytes.extend_from_slice(&header_bytes);
        let recording = Recording::from_bytes(&bytes).unwrap();
        assert!(recording.frames.is_empty());
    }
}
