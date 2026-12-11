//! `/odom`: where the robot thinks it is.
//!
//! The deploy stack publishes leg odometry, not a motion-capture pose, so the
//! simulator has to model the difference. `ground_truth` copies the physics
//! pose exactly (useful for tuning and for comparing against a real log);
//! `noisy` integrates the same motion through a small, deterministic error
//! model — a scale error, a lateral bias and a yaw bias per metre travelled —
//! which produces the unbounded drift a real legged estimator shows on a long
//! walk.
//!
//! The error model is seeded, so two runs of the same scenario produce byte
//! identical odometry, which is what the recorder and the benchmarks need.

use crate::errors::{Error, Result};
use crate::protocol::{OdomState, Pose};

use super::gait::{body_velocity, wrap_pi, yaw_of};

/// How `/odom` is produced.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum OdomMode {
    /// Copy the physics pose.
    #[default]
    GroundTruth,
    /// Integrate the motion with a leg-odometry error model.
    Noisy,
}

impl OdomMode {
    pub fn parse(value: &str) -> Result<Self> {
        match value.trim().to_ascii_lowercase().replace('-', "_").as_str() {
            "ground_truth" | "groundtruth" | "truth" => Ok(Self::GroundTruth),
            "noisy" | "leg" | "leg_odometry" => Ok(Self::Noisy),
            other => Err(Error::Config(format!(
                "unknown odometry mode `{other}` (expected `ground_truth` or `noisy`)"
            ))),
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::GroundTruth => "ground_truth",
            Self::Noisy => "noisy",
        }
    }
}

/// Deterministic leg-odometry error model.
#[derive(Debug, Clone, Copy)]
struct ErrorModel {
    /// Fractional error on the forward distance, e.g. `0.02` for +2 %.
    scale: f32,
    /// Lateral drift per metre travelled, m/m.
    lateral: f32,
    /// Yaw drift per metre travelled, rad/m.
    yaw: f32,
}

impl ErrorModel {
    /// Nothing is perfect, but the signs come from the seed so two seeds do not
    /// fail the same way.
    fn from_seed(seed: u64) -> Self {
        let sign = if seed & 1 == 0 { 1.0 } else { -1.0 };
        let other = if seed & 2 == 0 { 1.0 } else { -1.0 };
        Self {
            scale: 0.02 * sign,
            lateral: 0.03 * other,
            yaw: 0.01 * sign,
        }
    }
}

/// Integrates `/odom` from the physics motion.
#[derive(Debug, Clone)]
pub struct Odometry {
    mode: OdomMode,
    model: ErrorModel,
    state: OdomState,
    /// Unwrapped yaw of the estimate.
    yaw: f32,
    truth: OdomState,
    previous: Option<Pose>,
}

impl Odometry {
    pub fn new(mode: OdomMode, seed: u64) -> Self {
        Self {
            mode,
            model: ErrorModel::from_seed(seed),
            state: OdomState::default(),
            yaw: 0.0,
            truth: OdomState::default(),
            previous: None,
        }
    }

    pub fn mode(&self) -> OdomMode {
        self.mode
    }

    pub fn set_mode(&mut self, mode: OdomMode) {
        self.mode = mode;
    }

    /// Start a new run at the given pose.
    pub fn reset(&mut self, pose: &Pose) {
        let yaw = yaw_of(pose.orientation);
        self.state = OdomState {
            position: [pose.position[0], pose.position[1]],
            yaw,
            distance_m: 0.0,
            drift_m: 0.0,
        };
        self.truth = self.state;
        self.yaw = yaw;
        self.previous = Some(*pose);
    }

    /// The published estimate.
    pub fn state(&self) -> OdomState {
        self.state
    }

    /// Feed one tick of physics pose.
    pub fn update(&mut self, pose: &Pose) {
        let yaw = yaw_of(pose.orientation);
        match self.mode {
            OdomMode::GroundTruth => {
                self.truth = OdomState {
                    position: [pose.position[0], pose.position[1]],
                    yaw,
                    distance_m: self.truth.distance_m,
                    drift_m: 0.0,
                };
                self.state = self.truth;
                self.yaw = yaw;
            }
            OdomMode::Noisy => {
                if let Some(previous) = self.previous {
                    self.integrate(&previous, pose);
                }
                self.truth.position = [pose.position[0], pose.position[1]];
                self.truth.yaw = yaw;
                let dx = self.state.position[0] - pose.position[0];
                let dy = self.state.position[1] - pose.position[1];
                self.state.drift_m = (dx * dx + dy * dy).sqrt();
            }
        }
        self.previous = Some(*pose);
    }

    fn integrate(&mut self, previous: &Pose, pose: &Pose) {
        let previous_yaw = yaw_of(previous.orientation);
        let dx = pose.position[0] - previous.position[0];
        let dy = pose.position[1] - previous.position[1];
        let (forward, lateral) = body_velocity(&[dx, dy, 0.0], previous_yaw);
        let delta_yaw = wrap_pi(yaw_of(pose.orientation) - previous_yaw);
        let travelled = (forward * forward + lateral * lateral).sqrt();
        self.truth.distance_m += travelled;

        let forward = forward * (1.0 + self.model.scale);
        let lateral = lateral + self.model.lateral * forward.abs();
        let delta_yaw = delta_yaw + self.model.yaw * forward.abs();

        // Walk the error-free rotation and translation back into the world.
        let (sin, cos) = self.yaw.sin_cos();
        self.state.position[0] += cos * forward - sin * lateral;
        self.state.position[1] += sin * forward + cos * lateral;
        self.yaw += delta_yaw;
        self.state.yaw = wrap_pi(self.yaw);
        self.state.distance_m += (forward * forward + lateral * lateral).sqrt();
    }

    /// Ground-truth path length, which the metrics report.
    pub fn truth_distance_m(&self) -> f32 {
        self.truth.distance_m
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pose(x: f32, y: f32, yaw: f32) -> Pose {
        Pose {
            position: [x, y, 0.7],
            orientation: [0.0, 0.0, (yaw / 2.0).sin(), (yaw / 2.0).cos()],
        }
    }

    #[test]
    fn ground_truth_tracks_the_physics_pose() {
        let mut odom = Odometry::new(OdomMode::GroundTruth, 0);
        odom.reset(&pose(0.0, 0.0, 0.0));
        odom.update(&pose(1.0, 0.5, 0.3));

        let state = odom.state();
        assert!((state.position[0] - 1.0).abs() < 1e-6);
        assert!((state.position[1] - 0.5).abs() < 1e-6);
        assert!((state.yaw - 0.3).abs() < 1e-5);
        assert_eq!(state.drift_m, 0.0);
    }

    #[test]
    fn noisy_odometry_drifts_more_the_further_it_walks() {
        let mut odom = Odometry::new(OdomMode::Noisy, 0);
        odom.reset(&pose(0.0, 0.0, 0.0));
        let mut drift = Vec::new();
        for step in 1..=10 {
            odom.update(&pose(step as f32, 0.0, 0.0));
            drift.push(odom.state().drift_m);
        }
        assert!(drift[9] > drift[0], "drift must grow: {drift:?}");
        assert!(
            drift[9] > 0.1,
            "10 m of walking must show visible drift: {drift:?}"
        );
        // A straight walk with no yaw command must not invent heading.
        assert!(odom.state().yaw.abs() < 0.3);
    }

    #[test]
    fn noisy_odometry_is_reproducible_for_a_seed() {
        let run = |seed: u64| {
            let mut odom = Odometry::new(OdomMode::Noisy, seed);
            odom.reset(&pose(0.0, 0.0, 0.0));
            for step in 1..=20 {
                odom.update(&pose(step as f32 * 0.1, 0.01, 0.0));
            }
            odom.state()
        };
        assert_eq!(run(7), run(7));
        assert_ne!(run(7), run(8));
    }

    #[test]
    fn modes_parse_from_the_cli_spelling() {
        assert_eq!(
            OdomMode::parse("ground_truth").unwrap(),
            OdomMode::GroundTruth
        );
        assert_eq!(
            OdomMode::parse("ground-truth").unwrap(),
            OdomMode::GroundTruth
        );
        assert_eq!(OdomMode::parse("noisy").unwrap(), OdomMode::Noisy);
        assert!(OdomMode::parse("slam").is_err());
    }

    #[test]
    fn the_mode_parses_and_is_reported() {
        for (text, mode) in [
            ("ground_truth", OdomMode::GroundTruth),
            ("GROUND-TRUTH", OdomMode::GroundTruth),
            ("truth", OdomMode::GroundTruth),
            ("noisy", OdomMode::Noisy),
            ("leg_odometry", OdomMode::Noisy),
        ] {
            assert_eq!(OdomMode::parse(text).unwrap(), mode);
        }
        let error = OdomMode::parse("slam").unwrap_err().to_string();
        assert!(error.contains("ground_truth"), "{error}");
        assert_eq!(OdomMode::GroundTruth.as_str(), "ground_truth");
        assert_eq!(OdomMode::Noisy.as_str(), "noisy");

        let mut odometry = Odometry::new(OdomMode::GroundTruth, 1);
        assert_eq!(odometry.mode(), OdomMode::GroundTruth);
        odometry.set_mode(OdomMode::Noisy);
        assert_eq!(odometry.mode(), OdomMode::Noisy);
        assert_eq!(odometry.truth_distance_m(), 0.0);
    }

    #[test]
    fn the_noisy_mode_integrates_and_reports_drift() {
        let mut odometry = Odometry::new(OdomMode::Noisy, 7);
        odometry.reset(&pose(0.0, 0.0, 0.0));
        for step in 1..=10 {
            odometry.update(&pose(step as f32 * 0.1, 0.0, 0.0));
        }

        let state = odometry.state();
        assert!(state.distance_m > 0.0, "{state:?}");
        assert!(state.drift_m >= 0.0, "{state:?}");
        assert!(odometry.truth_distance_m() > 0.0);
    }
}
