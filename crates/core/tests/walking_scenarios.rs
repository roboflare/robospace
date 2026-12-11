//! P4 acceptance: the official policy walks, turns and tracks a motion clip on
//! the pinned bundle.
//!
//! These are the plan's acceptance numbers, encoded: `walk-straight` covers at
//! least 8 m in 20 s without falling, `walk-turn` holds its heading to better
//! than 0.15 rad/m, and `motion-track` follows its reference to better than
//! 0.15 rad.
//!
//! They need MuJoCo, the ONNX runtime and the pinned bundle, so a build without
//! any of those skips them with a reason instead of failing.

#![cfg(all(feature = "mujoco", feature = "policy"))]

use robospace_core::assets::{AssetLayout, ModelSelection};
use robospace_core::policy::{self, PdController, PolicyRequest};
use robospace_core::sim::{self, Engine, EngineConfig, RobotModel, Scenario, ScenarioSpec};
use robospace_core::{CmdVel, RobotConfig, Terrain};

/// The plan's minimum forward distance, m.
const MIN_DISTANCE_M: f32 = 8.0;
/// The plan's maximum heading error while turning, rad per metre travelled.
const MAX_YAW_ERROR_PER_M: f32 = 0.15;
/// The plan's maximum reference-tracking error, rad.
const MAX_MOTION_RMSE: f32 = 0.15;

fn bundle_or_skip() -> Option<AssetLayout> {
    let layout = AssetLayout::discover();
    let installed = layout
        .verify(ModelSelection::Default, false)
        .map(|report| report.is_ok())
        .unwrap_or(false);
    if !installed {
        eprintln!(
            "skipping walking_scenarios: no verified bundle under {}; run `robospace assets \
             fetch rpo` first",
            layout.root().display()
        );
        return None;
    }
    Some(layout)
}

/// A walking engine with the official policy attached, exactly as `sim run`.
fn engine(layout: &AssetLayout, request: &PolicyRequest, terrain: Terrain) -> Engine {
    let robot_config =
        RobotConfig::load(layout.bundle_dir().join("robot.yaml")).expect("robot.yaml");
    let robot = RobotModel::load(
        &layout.bundle_dir().join("description/urdf/rpo.urdf"),
        &robot_config,
    )
    .expect("rpo.urdf");

    let resolution = policy::resolve(request, layout).expect("policy resolution");
    let state = resolution.state();
    assert_ne!(
        state.source,
        robospace_core::protocol::PolicySource::Stand,
        "the official policy must resolve; run `robospace assets fetch rpo`"
    );
    let spec = resolution.spec().clone();
    let controller = PdController::from_spec(&spec, &robot).expect("PD gains");
    let terrain = sim::terrain::resolve(layout, terrain, None, None).expect("terrain");
    let mjcf = terrain.path.clone();

    let mut engine = Engine::with_mujoco(
        robot,
        controller,
        terrain,
        EngineConfig {
            realtime_factor: 0.0,
            ..EngineConfig::default()
        },
        &mjcf,
    )
    .expect("mujoco engine");
    engine.attach_policy(resolution.into_runner().expect("a runner"));
    engine.set_policy_state(state);
    engine.set_cmd_limits(spec.params().clip_cmd_range().expect("clip_cmd"), 0.0);
    engine
}

fn request(index: usize, spec: Option<&str>) -> PolicyRequest {
    PolicyRequest {
        spec: spec.map(str::to_string),
        index,
        ..PolicyRequest::default()
    }
}

fn walking(name: Scenario, duration_s: f32, cmd: CmdVel) -> ScenarioSpec {
    ScenarioSpec {
        name,
        duration_s,
        cmd: Some(cmd),
        terrain: name.default_terrain(),
    }
}

#[test]
fn walk_straight_covers_eight_metres_without_falling() {
    let Some(layout) = bundle_or_skip() else {
        return;
    };
    let request = request(0, None);
    let mut engine = engine(&layout, &request, Terrain::Flat);

    let report = sim::run(
        &mut engine,
        &walking(
            Scenario::WalkStraight,
            20.0,
            CmdVel {
                vx: 0.5,
                ..CmdVel::zero()
            },
        ),
    )
    .expect("walk-straight");

    assert!(!report.fell, "the robot fell at {:?} s", report.fall_time);
    assert!(
        report.distance_m >= MIN_DISTANCE_M,
        "covered {:.2} m, expected at least {MIN_DISTANCE_M} m",
        report.distance_m
    );
    assert!(
        report.gait.steps > 20,
        "only {} steps in 20 s",
        report.gait.steps
    );
    assert!(
        report.gait.max_tilt_rad < 0.6,
        "the body tilted {:.2} rad while walking straight",
        report.gait.max_tilt_rad
    );
    // The policy that ran is named, with the hash of the file that ran.
    assert_eq!(report.policy.spec, "default");
    assert!(report.policy.sha256.is_some());
}

#[test]
fn walk_turn_keeps_its_heading_within_the_limit() {
    let Some(layout) = bundle_or_skip() else {
        return;
    };
    let request = request(0, None);
    let mut engine = engine(&layout, &request, Terrain::Flat);

    let report = sim::run(
        &mut engine,
        &walking(Scenario::WalkTurn, 15.0, Scenario::WalkTurn.default_cmd()),
    )
    .expect("walk-turn");

    assert!(!report.fell);
    assert!(
        report.distance_m > 2.0,
        "a turning walk must still travel, covered {:.2} m",
        report.distance_m
    );
    let yaw_error_per_m = report.gait.yaw_drift_rad.abs() / report.distance_m;
    assert!(
        yaw_error_per_m < MAX_YAW_ERROR_PER_M,
        "heading error {yaw_error_per_m:.3} rad/m exceeds {MAX_YAW_ERROR_PER_M} rad/m"
    );
}

#[test]
fn motion_track_follows_the_reference_clip() {
    let Some(layout) = bundle_or_skip() else {
        return;
    };
    let request = request(1, Some("beyondmimic"));
    let mut engine = engine(&layout, &request, Terrain::Flat);

    // The spec declares `wave.npz` for index 1, exactly as `prepare_run` does.
    let clip = layout
        .motion("wave.npz")
        .filter(|path| path.is_file())
        .expect("wave.npz; run `robospace assets fetch rpo --motions`");
    engine
        .attach_motion(robospace_core::policy::MotionClip::load(&clip).expect("clip"))
        .expect("attach the clip");

    let report = sim::run(&mut engine, &ScenarioSpec::new(Scenario::MotionTrack, 6.0))
        .expect("motion-track");

    assert!(!report.fell);
    let rmse = report.motion_rmse.expect("the run tracked a clip");
    assert!(
        rmse < MAX_MOTION_RMSE,
        "reference RMSE {rmse:.3} rad exceeds {MAX_MOTION_RMSE} rad"
    );
}
