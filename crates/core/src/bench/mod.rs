//! Batch evaluation: many seeds, speeds and terrains in one report.
//!
//! A bench answers "does this policy still walk?" for the whole grid at once,
//! so every case runs the same code path as `sim run` — same engine, same
//! scenario, same metrics — and the report records the policy that actually
//! ran (source, spec, sha256) next to the numbers.
//!
//! Cases run in parallel with `rayon`. Each worker builds its own engine and
//! its own MuJoCo model, because a physics instance is single threaded; the
//! inputs are plain data, so nothing is shared.

pub mod expectations;

use std::fmt::Write as _;

use rayon::prelude::*;

use crate::assets::AssetLayout;
use crate::config::RobotConfig;
use crate::metrics::GaitMetrics;
use crate::policy::{self, PdController, PolicyRequest, StandController};
use crate::protocol::{OdomState, PolicyState, Terrain};
use crate::sim::{self, Engine, EngineConfig, RobotModel, Scenario, ScenarioSpec, TerrainSpec};
use crate::{Error, Result, SCHEMA_VERSION};

pub use expectations::{ExpectationResult, Expectations};

/// One run in the grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BenchCase {
    pub velocity: f32,
    pub terrain: Terrain,
    pub seed: u64,
    pub duration_s: f32,
}

/// Everything the workers need; built once by the caller.
#[derive(Debug, Clone)]
pub struct BenchJob {
    pub layout: AssetLayout,
    pub request: PolicyRequest,
    pub scenario: Scenario,
    pub cases: Vec<BenchCase>,
    pub expectations: Expectations,
    /// Observation noise standard deviation; the seed decides the draws.
    pub obs_noise: f32,
    /// Actuator latency, ms.
    pub act_latency_ms: f32,
    /// Initial pose jitter, rad.
    pub init_jitter: f32,
    /// Worker threads; `0` picks a conservative default.
    pub jobs: usize,
}

impl BenchJob {
    /// Disturbances that make each seed a different run without breaking a
    /// policy that walks on the real robot.
    pub const DEFAULT_OBS_NOISE: f32 = 0.01;
    pub const DEFAULT_ACT_LATENCY_MS: f32 = 5.0;
    pub const DEFAULT_INIT_JITTER: f32 = 0.01;

    /// Workers used when the caller does not choose.
    ///
    /// Each worker owns a MuJoCo model and an ONNX runtime, which is hundreds
    /// of megabytes; one per core will exhaust a laptop. Four keeps a 20-case
    /// grid quick without starving the machine.
    pub fn default_jobs() -> usize {
        std::thread::available_parallelism()
            .map_or(1, |threads| threads.get())
            .min(4)
    }
}

/// One case's outcome.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BenchCaseResult {
    pub scenario: String,
    pub velocity: f32,
    pub terrain: Terrain,
    pub seed: u64,
    pub fell: bool,
    pub fall_time: Option<f64>,
    pub distance_m: f32,
    pub gait: GaitMetrics,
    pub odom: OdomState,
    pub policy: PolicyState,
    /// Set when the case could not run to completion, e.g. the policy aborted
    /// on a joint limit, exactly as the deploy stack would.
    pub error: Option<String>,
}

impl BenchCaseResult {
    fn failed(case: &BenchCase, scenario: Scenario, error: Error) -> Self {
        Self {
            scenario: scenario.as_str().to_string(),
            velocity: case.velocity,
            terrain: case.terrain,
            seed: case.seed,
            fell: false,
            fall_time: None,
            distance_m: 0.0,
            gait: GaitMetrics::default(),
            odom: OdomState::default(),
            policy: PolicyState::default(),
            error: Some(error.to_string()),
        }
    }

    /// True when the case ran and the robot stayed up.
    pub fn passed(&self) -> bool {
        self.error.is_none() && !self.fell
    }
}

/// The whole grid, plus the provenance needed to reproduce it.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BenchReport {
    pub schema: u32,
    pub scenario: String,
    /// The policy that ran; identical for every case by construction.
    pub policy: PolicyState,
    pub cases: Vec<BenchCaseResult>,
    pub expectations: Vec<ExpectationResult>,
}

impl BenchReport {
    /// True when every case ran, none fell and every gate passed.
    pub fn ok(&self) -> bool {
        self.cases.iter().all(BenchCaseResult::passed)
            && self.expectations.iter().all(|gate| gate.ok)
    }

    /// The cases that did not run or fell.
    pub fn failures(&self) -> impl Iterator<Item = &BenchCaseResult> {
        self.cases.iter().filter(|case| !case.passed())
    }

    pub fn to_json(&self) -> Result<String> {
        serde_json::to_string_pretty(self).map_err(Error::from)
    }

    /// One row per case, for spreadsheets and diffing between runs.
    pub fn to_csv(&self) -> String {
        let mut out = String::from(
            "scenario,velocity,terrain,seed,fell,distance_m,steps,cadence_hz,stride_m,slip_m,\
             rmse_vx,rmse_vy,rmse_yaw,yaw_drift_rad,cot,max_tilt_rad,error\n",
        );
        for case in &self.cases {
            let _ = writeln!(
                out,
                "{},{:.3},{},{},{},{:.4},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{}",
                case.scenario,
                case.velocity,
                case.terrain,
                case.seed,
                case.fell,
                case.distance_m,
                case.gait.steps,
                case.gait.cadence_hz,
                case.gait.stride_m,
                case.gait.slip_m,
                case.gait.rmse[0],
                case.gait.rmse[1],
                case.gait.rmse[2],
                case.gait.yaw_drift_rad,
                case.gait.cot,
                case.gait.max_tilt_rad,
                case.error.as_deref().unwrap_or(""),
            );
        }
        out
    }
}

/// Run every case, in parallel, and gate the result.
pub fn run(job: &BenchJob) -> Result<BenchReport> {
    if job.cases.is_empty() {
        return Err(Error::Config("the benchmark has no cases".into()));
    }

    // Resolve once up front so a broken policy fails before any physics runs.
    let policy = policy::resolve(&job.request, &job.layout)?.state();

    let threads = if job.jobs == 0 {
        BenchJob::default_jobs()
    } else {
        job.jobs
    };
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(threads)
        .build()
        .map_err(|error| Error::Config(format!("building the bench worker pool: {error}")))?;
    let cases: Vec<BenchCaseResult> = pool.install(|| {
        job.cases
            .par_iter()
            .map(|case| run_case(job, case))
            .collect()
    });

    let mut report = BenchReport {
        schema: SCHEMA_VERSION,
        scenario: job.scenario.as_str().to_string(),
        policy,
        cases,
        expectations: Vec::new(),
    };
    report.expectations = job.expectations.check(&report);
    Ok(report)
}

fn run_case(job: &BenchJob, case: &BenchCase) -> BenchCaseResult {
    run_case_inner(job, case)
        .unwrap_or_else(|error| BenchCaseResult::failed(case, job.scenario, error))
}

fn run_case_inner(job: &BenchJob, case: &BenchCase) -> Result<BenchCaseResult> {
    let resolution = policy::resolve(&job.request, &job.layout)?;
    let state = resolution.state();
    let spec = resolution.spec().clone();

    let robot_config = RobotConfig::load(job.layout.bundle_dir().join("robot.yaml"))?;
    let robot = RobotModel::load(
        &job.layout.bundle_dir().join("description/urdf/rpo.urdf"),
        &robot_config,
    )?;
    let controller = PdController::from_spec(&spec, &robot)?;
    let default_angle = controller.default_angle();
    let terrain = sim::terrain::resolve(&job.layout, case.terrain, None, None)?;

    let config = EngineConfig {
        realtime_factor: 0.0,
        seed: case.seed,
        obs_noise: job.obs_noise,
        act_latency_ms: job.act_latency_ms,
        init_jitter: job.init_jitter,
        ..EngineConfig::default()
    };
    let mut engine = build_engine(robot, controller, terrain, config)?;
    match resolution.into_runner() {
        Some(runner) => engine.attach_policy(runner),
        None => engine.attach_balance(StandController::new(default_angle)),
    }
    engine.set_policy_state(state.clone());
    engine.set_cmd_limits(spec.params().clip_cmd_range()?, 0.0);

    let mut cmd = job.scenario.default_cmd();
    cmd.vx = case.velocity;
    let report = sim::scenario::run(
        &mut engine,
        &ScenarioSpec {
            name: job.scenario,
            duration_s: case.duration_s,
            cmd: Some(cmd),
            terrain: case.terrain,
        },
    )?;

    Ok(BenchCaseResult {
        scenario: report.scenario,
        velocity: case.velocity,
        terrain: case.terrain,
        seed: case.seed,
        fell: report.fell,
        fall_time: report.fall_time,
        distance_m: report.distance_m,
        gait: report.gait,
        odom: report.odom,
        policy: report.policy,
        error: None,
    })
}

#[cfg(feature = "mujoco")]
fn build_engine(
    robot: RobotModel,
    controller: PdController,
    terrain: TerrainSpec,
    config: EngineConfig,
) -> Result<Engine> {
    let mjcf = terrain.path.clone();
    Engine::with_mujoco(robot, controller, terrain, config, &mjcf)
}

#[cfg(not(feature = "mujoco"))]
fn build_engine(
    _robot: RobotModel,
    _controller: PdController,
    _terrain: TerrainSpec,
    _config: EngineConfig,
) -> Result<Engine> {
    Err(Error::Physics(
        "the benchmark needs the MuJoCo backend; rebuild with `--features mujoco`".into(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn case(velocity: f32, seed: u64) -> BenchCase {
        BenchCase {
            velocity,
            terrain: Terrain::Flat,
            seed,
            duration_s: 5.0,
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

    fn result(velocity: f32, distance: f32, fell: bool) -> BenchCaseResult {
        BenchCaseResult {
            scenario: "walk-straight".to_string(),
            velocity,
            terrain: Terrain::Flat,
            seed: 0,
            fell,
            fall_time: None,
            distance_m: distance,
            gait: GaitMetrics {
                distance_m: distance,
                ..GaitMetrics::default()
            },
            odom: OdomState::default(),
            policy: PolicyState::default(),
            error: None,
        }
    }

    #[test]
    fn a_clean_grid_passes() {
        let report = report(vec![result(0.3, 1.5, false), result(0.5, 2.5, false)]);
        assert!(report.ok());
        assert_eq!(report.failures().count(), 0);
    }

    #[test]
    fn a_fall_or_an_abort_fails_the_run() {
        let fallen = report(vec![result(0.3, 1.5, true)]);
        assert!(!fallen.ok());

        let mut aborted = result(0.3, 0.0, false);
        aborted.error = Some("joint 11 outside its range".to_string());
        let report = report(vec![aborted]);
        assert!(!report.ok());
        assert_eq!(report.failures().count(), 1);
    }

    #[test]
    fn the_csv_has_a_header_and_one_row_per_case() {
        let csv = report(vec![result(0.3, 1.5, false), result(0.5, 2.5, true)]).to_csv();
        let lines: Vec<&str> = csv.lines().collect();
        assert_eq!(lines.len(), 3);
        assert!(lines[0].starts_with("scenario,velocity,terrain,seed,fell"));
        assert!(lines[1].contains("0.300"));
        assert!(lines[2].ends_with(','));
    }

    #[test]
    fn cases_are_built_from_a_velocity_grid() {
        let cases: Vec<BenchCase> = [0.3, 0.6]
            .into_iter()
            .flat_map(|velocity| (0..2).map(move |seed| case(velocity, seed)))
            .collect();
        assert_eq!(cases.len(), 4);
        assert_eq!(cases[3].velocity, 0.6);
        assert_eq!(cases[3].seed, 1);
    }

    #[test]
    fn a_failed_case_keeps_the_error_and_the_identity() {
        let case = case(0.4, 7);
        let failed = BenchCaseResult::failed(
            &case,
            Scenario::WalkTurn,
            Error::Policy("the policy aborted".to_string()),
        );

        assert!(!failed.passed());
        assert!(!failed.fell);
        assert_eq!(failed.scenario, "walk-turn");
        assert_eq!(failed.velocity, 0.4);
        assert_eq!(failed.seed, 7);
        assert_eq!(failed.terrain, Terrain::Flat);
        assert_eq!(failed.distance_m, 0.0);
        assert_eq!(failed.gait, GaitMetrics::default());
        assert_eq!(failed.odom, OdomState::default());
        assert_eq!(failed.policy, PolicyState::default());
        assert!(
            failed
                .error
                .as_deref()
                .unwrap()
                .contains("the policy aborted"),
            "{:?}",
            failed.error
        );
    }

    #[test]
    fn the_report_round_trips_through_json() {
        let report = report(vec![result(0.3, 1.5, false)]);
        let text = report.to_json().unwrap();
        assert!(text.contains("\"scenario\": \"walk-straight\""), "{text}");
        let parsed: BenchReport = serde_json::from_str(&text).unwrap();
        assert_eq!(parsed, report);
    }

    #[test]
    fn an_empty_grid_is_rejected() {
        let job = BenchJob {
            layout: AssetLayout::at(std::env::temp_dir().join("robospace-bench-empty")),
            request: PolicyRequest::default(),
            scenario: Scenario::WalkStraight,
            cases: Vec::new(),
            expectations: Expectations::default(),
            obs_noise: BenchJob::DEFAULT_OBS_NOISE,
            act_latency_ms: BenchJob::DEFAULT_ACT_LATENCY_MS,
            init_jitter: BenchJob::DEFAULT_INIT_JITTER,
            jobs: 1,
        };
        let error = run(&job).unwrap_err().to_string();
        assert!(error.contains("no cases"), "{error}");
    }

    #[test]
    fn a_missing_bundle_fails_before_any_physics_runs() {
        let root = crate::assets::tests_support::scratch("bench-missing");
        let job = BenchJob {
            layout: AssetLayout::at(&root),
            request: PolicyRequest::default(),
            scenario: Scenario::WalkStraight,
            cases: vec![case(0.3, 1)],
            expectations: Expectations::default(),
            obs_noise: BenchJob::DEFAULT_OBS_NOISE,
            act_latency_ms: BenchJob::DEFAULT_ACT_LATENCY_MS,
            init_jitter: BenchJob::DEFAULT_INIT_JITTER,
            jobs: 1,
        };
        let error = run(&job).unwrap_err().to_string();
        assert!(error.contains("no asset bundle"), "{error}");
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn the_default_worker_count_stays_within_the_memory_budget() {
        let jobs = BenchJob::default_jobs();
        assert!((1..=4).contains(&jobs), "{jobs}");
    }

    /// The full path needs the pinned bundle and MuJoCo; without either the
    /// test reports why it was skipped, like the other acceptance tests.
    #[cfg(feature = "mujoco")]
    #[test]
    fn a_one_case_grid_runs_end_to_end() {
        let layout = AssetLayout::discover();
        let installed = layout
            .verify(crate::assets::ModelSelection::Default, false)
            .map(|report| report.is_ok())
            .unwrap_or(false);
        if !installed {
            eprintln!(
                "skipping a_one_case_grid_runs_end_to_end: no verified bundle under {}",
                layout.root().display()
            );
            return;
        }

        let job = BenchJob {
            layout,
            request: PolicyRequest::default(),
            scenario: Scenario::StandBalance,
            cases: vec![BenchCase {
                velocity: 0.0,
                terrain: Terrain::Flat,
                seed: 3,
                duration_s: 0.2,
            }],
            expectations: Expectations {
                min_distance_m: 0.0,
                ..Expectations::default()
            },
            obs_noise: BenchJob::DEFAULT_OBS_NOISE,
            act_latency_ms: BenchJob::DEFAULT_ACT_LATENCY_MS,
            init_jitter: BenchJob::DEFAULT_INIT_JITTER,
            jobs: 1,
        };

        let report = run(&job).unwrap();
        assert_eq!(report.schema, SCHEMA_VERSION);
        assert_eq!(report.scenario, "stand-balance");
        assert_eq!(report.cases.len(), 1);
        assert_eq!(report.cases[0].seed, 3);
        assert_eq!(report.cases[0].terrain, Terrain::Flat);
        assert!(
            report.cases[0].error.is_none(),
            "the case must run: {:?}",
            report.cases[0].error
        );
        assert_eq!(report.expectations.len(), 8);
        assert!(report.ok(), "{:?}", report.failures().collect::<Vec<_>>());
    }
}
