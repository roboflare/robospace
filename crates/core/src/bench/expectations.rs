//! Thresholds a benchmark must meet.
//!
//! The file is deliberately flat: one set of limits applied to every case, so
//! a bench is a regression gate rather than a second, hidden specification.
//! A partial file works — every field has a default.

use serde::{Deserialize, Serialize};

use crate::errors::{Error, Result};

use super::BenchReport;

/// Limits a [`BenchReport`] is gated against.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Expectations {
    /// Mean distance over the cases that ran, m.
    #[serde(default = "default_min_distance")]
    pub min_distance_m: f32,
    /// Fraction of cases that may fall, `0.0` means none.
    #[serde(default)]
    pub max_fall_rate: f32,
    /// Largest acceptable velocity-tracking RMSE, `[vx, vy, yaw]`.
    #[serde(default = "default_max_rmse")]
    pub max_rmse: [f32; 3],
    /// Largest acceptable body tilt, rad.
    #[serde(default = "default_max_tilt")]
    pub max_tilt_rad: f32,
    /// Mean foot slip per case, m.
    #[serde(default = "default_max_slip")]
    pub max_slip_m: f32,
    /// Largest acceptable yaw drift, rad.
    #[serde(default = "default_max_yaw_drift")]
    pub max_yaw_drift_rad: f32,
}

fn default_min_distance() -> f32 {
    2.0
}

fn default_max_rmse() -> [f32; 3] {
    [0.4, 0.4, 0.8]
}

fn default_max_tilt() -> f32 {
    0.8
}

fn default_max_slip() -> f32 {
    3.0
}

fn default_max_yaw_drift() -> f32 {
    1.0
}

impl Default for Expectations {
    fn default() -> Self {
        Self {
            min_distance_m: default_min_distance(),
            max_fall_rate: 0.0,
            max_rmse: default_max_rmse(),
            max_tilt_rad: default_max_tilt(),
            max_slip_m: default_max_slip(),
            max_yaw_drift_rad: default_max_yaw_drift(),
        }
    }
}

impl Expectations {
    /// Load from YAML.
    pub fn load(path: &std::path::Path) -> Result<Self> {
        let text = std::fs::read_to_string(path).map_err(|error| Error::io(path, error))?;
        serde_yaml_ng::from_str(&text)
            .map_err(|error| Error::Config(format!("{}: {error}", path.display())))
    }
}

/// One gate and whether the report passed it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ExpectationResult {
    pub name: String,
    /// The value the report produced.
    pub value: f32,
    /// The limit it was compared against.
    pub limit: f32,
    pub ok: bool,
}

impl Expectations {
    /// Compare a report against every limit.
    ///
    /// Cases that aborted are ignored here: they are reported as failures by
    /// [`BenchReport::ok`] instead, because a policy that cannot run at all is
    /// not a gait-quality question.
    pub fn check(&self, report: &BenchReport) -> Vec<ExpectationResult> {
        let ran: Vec<&super::BenchCaseResult> = report
            .cases
            .iter()
            .filter(|case| case.error.is_none())
            .collect();
        let count = ran.len().max(1) as f32;

        let mean_distance = ran.iter().map(|case| case.gait.distance_m).sum::<f32>() / count;
        let fall_rate = ran.iter().filter(|case| case.fell).count() as f32 / count;
        let max_rmse = ran.iter().fold([0.0f32; 3], |mut worst, case| {
            for (slot, value) in worst.iter_mut().zip(case.gait.rmse) {
                *slot = slot.max(value);
            }
            worst
        });
        let max_tilt = ran
            .iter()
            .map(|case| case.gait.max_tilt_rad)
            .fold(0.0, f32::max);
        let mean_slip = ran.iter().map(|case| case.gait.slip_m).sum::<f32>() / count;
        let max_yaw_drift = ran
            .iter()
            .map(|case| case.gait.yaw_drift_rad.abs())
            .fold(0.0, f32::max);

        vec![
            gate("distance_m", mean_distance, self.min_distance_m, true),
            gate("fall_rate", fall_rate, self.max_fall_rate, false),
            gate("rmse_vx", max_rmse[0], self.max_rmse[0], false),
            gate("rmse_vy", max_rmse[1], self.max_rmse[1], false),
            gate("rmse_yaw", max_rmse[2], self.max_rmse[2], false),
            gate("max_tilt_rad", max_tilt, self.max_tilt_rad, false),
            gate("slip_m", mean_slip, self.max_slip_m, false),
            gate(
                "yaw_drift_rad",
                max_yaw_drift,
                self.max_yaw_drift_rad,
                false,
            ),
        ]
    }
}

/// A gate: `at_least` flips the comparison for "more is better" metrics.
fn gate(name: &str, value: f32, limit: f32, at_least: bool) -> ExpectationResult {
    ExpectationResult {
        name: name.to_string(),
        value,
        limit,
        ok: if at_least {
            value >= limit
        } else {
            value <= limit
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::SCHEMA_VERSION;
    use crate::bench::BenchCaseResult;
    use crate::metrics::GaitMetrics;
    use crate::protocol::{OdomState, PolicyState, Terrain};

    #[test]
    fn a_partial_file_falls_back_to_the_defaults() {
        let expectations: Expectations = serde_yaml_ng::from_str("min_distance_m: 5.0").unwrap();
        assert_eq!(expectations.min_distance_m, 5.0);
        assert_eq!(expectations.max_fall_rate, 0.0);
        assert_eq!(expectations.max_rmse, default_max_rmse());
    }

    #[test]
    fn unknown_keys_are_rejected() {
        assert!(serde_yaml_ng::from_str::<Expectations>("min_distnce_m: 5.0").is_err());
    }

    #[test]
    fn a_gate_knows_which_direction_is_good() {
        assert!(gate("distance", 5.0, 4.0, true).ok);
        assert!(!gate("distance", 3.0, 4.0, true).ok);
        assert!(gate("tilt", 0.2, 0.5, false).ok);
        assert!(!gate("tilt", 0.9, 0.5, false).ok);
    }

    #[test]
    fn the_defaults_are_the_documented_limits() {
        let expectations = Expectations::default();
        assert_eq!(expectations.min_distance_m, 2.0);
        assert_eq!(expectations.max_fall_rate, 0.0);
        assert_eq!(expectations.max_rmse, [0.4, 0.4, 0.8]);
        assert_eq!(expectations.max_tilt_rad, 0.8);
        assert_eq!(expectations.max_slip_m, 3.0);
        assert_eq!(expectations.max_yaw_drift_rad, 1.0);
    }

    #[test]
    fn loads_from_a_file_and_reports_io_and_parse_errors() {
        let root = crate::assets::tests_support::scratch("expectations");
        let path = root.join("expect.yaml");
        std::fs::write(&path, "min_distance_m: 4.5\nmax_fall_rate: 0.25\n").unwrap();

        let expectations = Expectations::load(&path).unwrap();
        assert_eq!(expectations.min_distance_m, 4.5);
        assert_eq!(expectations.max_fall_rate, 0.25);
        assert_eq!(expectations.max_tilt_rad, 0.8);

        let missing = Expectations::load(&root.join("absent.yaml")).unwrap_err();
        assert!(missing.to_string().contains("io error"), "{missing}");

        std::fs::write(&path, "not_a_gate: 1\n").unwrap();
        let broken = Expectations::load(&path).unwrap_err().to_string();
        assert!(broken.contains("expect.yaml"), "{broken}");
        std::fs::remove_dir_all(&root).ok();
    }

    fn case(distance: f32, fell: bool, gait: GaitMetrics, error: Option<&str>) -> BenchCaseResult {
        BenchCaseResult {
            scenario: "walk-straight".to_string(),
            velocity: 0.3,
            terrain: Terrain::Flat,
            seed: 1,
            fell,
            fall_time: None,
            distance_m: distance,
            gait,
            odom: OdomState::default(),
            policy: PolicyState::default(),
            error: error.map(str::to_string),
        }
    }

    fn report(cases: Vec<BenchCaseResult>) -> BenchReport {
        BenchReport {
            schema: SCHEMA_VERSION,
            scenario: "walk-straight".to_string(),
            policy: PolicyState::default(),
            cases,
            expectations: Vec::new(),
        }
    }

    fn gate_named<'a>(gates: &'a [ExpectationResult], name: &str) -> &'a ExpectationResult {
        gates
            .iter()
            .find(|gate| gate.name == name)
            .unwrap_or_else(|| panic!("no gate named {name}"))
    }

    #[test]
    fn check_gates_every_metric_and_ignores_aborted_cases() {
        let good = GaitMetrics {
            distance_m: 3.0,
            rmse: [0.1, 0.2, 0.3],
            max_tilt_rad: 0.2,
            slip_m: 1.0,
            yaw_drift_rad: 0.5,
            ..GaitMetrics::default()
        };
        let bad = GaitMetrics {
            distance_m: 1.0,
            rmse: [0.5, 0.1, 0.9],
            max_tilt_rad: 0.9,
            slip_m: 5.0,
            yaw_drift_rad: -1.2,
            ..GaitMetrics::default()
        };
        let aborted = GaitMetrics {
            distance_m: 1000.0,
            rmse: [9.0, 9.0, 9.0],
            max_tilt_rad: 9.0,
            slip_m: 900.0,
            yaw_drift_rad: 90.0,
            ..GaitMetrics::default()
        };
        let report = report(vec![
            case(3.0, false, good, None),
            case(1.0, true, bad, None),
            case(1000.0, false, aborted, Some("joint 11 outside its range")),
        ]);

        let gates = Expectations {
            min_distance_m: 2.0,
            max_fall_rate: 0.4,
            max_rmse: [0.4, 0.4, 0.8],
            max_tilt_rad: 0.8,
            max_slip_m: 3.0,
            max_yaw_drift_rad: 1.0,
        }
        .check(&report);

        assert_eq!(
            gates
                .iter()
                .map(|gate| gate.name.as_str())
                .collect::<Vec<_>>(),
            [
                "distance_m",
                "fall_rate",
                "rmse_vx",
                "rmse_vy",
                "rmse_yaw",
                "max_tilt_rad",
                "slip_m",
                "yaw_drift_rad",
            ]
        );

        // The aborted case is excluded from every average.
        let distance = gate_named(&gates, "distance_m");
        assert!((distance.value - 2.0).abs() < 1e-6, "{distance:?}");
        assert!(distance.ok, "2 m of mean distance meets a 2 m limit");

        let fall_rate = gate_named(&gates, "fall_rate");
        assert!((fall_rate.value - 0.5).abs() < 1e-6, "{fall_rate:?}");
        assert!(!fall_rate.ok);

        assert!(!gate_named(&gates, "rmse_vx").ok);
        assert!(gate_named(&gates, "rmse_vy").ok);
        assert!(!gate_named(&gates, "rmse_yaw").ok);
        assert!(!gate_named(&gates, "max_tilt_rad").ok);
        assert!(gate_named(&gates, "slip_m").ok);
        // The gate compares the magnitude, so a leftward drift counts too.
        let drift = gate_named(&gates, "yaw_drift_rad");
        assert!((drift.value - 1.2).abs() < 1e-6, "{drift:?}");
        assert!(!drift.ok);
    }

    #[test]
    fn a_report_that_only_aborted_still_produces_every_gate() {
        let report = report(vec![case(
            0.0,
            false,
            GaitMetrics::default(),
            Some("the policy refused to run"),
        )]);
        let gates = Expectations::default().check(&report);
        assert_eq!(gates.len(), 8);
        assert!(!gate_named(&gates, "distance_m").ok);
        assert!(gate_named(&gates, "fall_rate").ok);
        assert!(gate_named(&gates, "slip_m").ok);
    }

    #[test]
    fn a_clean_report_passes_every_gate() {
        let gait = GaitMetrics {
            distance_m: 4.0,
            rmse: [0.1, 0.1, 0.1],
            max_tilt_rad: 0.1,
            slip_m: 0.1,
            yaw_drift_rad: 0.1,
            ..GaitMetrics::default()
        };
        let report = report(vec![case(4.0, false, gait, None)]);
        let gates = Expectations::default().check(&report);
        assert!(gates.iter().all(|gate| gate.ok), "{gates:?}");
    }
}
