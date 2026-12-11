//! P2 acceptance: the `stand` scenario converges on the pinned asset bundle,
//! on the kinematic fallback and (with the `mujoco` feature) on MuJoCo.
//!
//! The tests need the pinned bundle on disk, which `robospace assets fetch rpo`
//! installs into the cache directory. Without it they report why they were
//! skipped instead of failing, so a fresh checkout still builds and tests.

use robospace_core::assets::{AssetLayout, ModelSelection};
use robospace_core::sim::{self, Engine, EngineConfig, RobotModel, Scenario, ScenarioSpec};
use robospace_core::{PdController, PolicySpec, RobotConfig, Terrain};

/// Joint tracking error the deploy stack requires at steady state, rad.
const TRACKING_TOLERANCE_RAD: f32 = 0.05;

fn bundle_or_skip() -> Option<AssetLayout> {
    let layout = AssetLayout::discover();
    let installed = layout
        .verify(ModelSelection::Default, false)
        .map(|report| report.is_ok())
        .unwrap_or(false);
    if !installed {
        eprintln!(
            "skipping stand_scenario: no verified bundle under {}; \
             run `robospace assets fetch rpo` first",
            layout.root().display()
        );
        return None;
    }
    Some(layout)
}

/// Robot, controller and terrain, wired exactly like `robospace sim run`.
fn parts(layout: &AssetLayout, terrain: Terrain) -> (RobotModel, PdController, sim::TerrainSpec) {
    let robot_config =
        RobotConfig::load(layout.bundle_dir().join("robot.yaml")).expect("robot.yaml");
    let robot = RobotModel::load(
        &layout.bundle_dir().join("description/urdf/rpo.urdf"),
        &robot_config,
    )
    .expect("rpo.urdf");
    let spec = PolicySpec::load(layout.bundle_dir().join("configs/default.yaml")).expect("spec");
    let controller = PdController::from_spec(&spec, &robot).expect("PD gains");
    let terrain = sim::terrain::resolve(layout, terrain, None, None).expect("terrain");
    (robot, controller, terrain)
}

fn config() -> EngineConfig {
    EngineConfig {
        realtime_factor: 0.0,
        ..EngineConfig::default()
    }
}

fn kinematic_engine(layout: &AssetLayout, terrain: Terrain) -> Engine {
    let (robot, controller, terrain) = parts(layout, terrain);
    Engine::new(robot, controller, terrain, config()).expect("kinematic engine")
}

#[cfg(feature = "mujoco")]
fn mujoco_engine(layout: &AssetLayout, terrain: Terrain, fixed_base: bool) -> Engine {
    let (robot, controller, terrain_spec) = parts(layout, terrain);
    let mjcf = terrain_spec.path.clone();
    let config = EngineConfig {
        fixed_base,
        ..config()
    };
    Engine::with_mujoco(robot, controller, terrain_spec, config, &mjcf).expect("mujoco engine")
}

fn stand(duration_s: f32) -> ScenarioSpec {
    ScenarioSpec {
        name: Scenario::Stand,
        duration_s,
        cmd: Default::default(),
        terrain: Terrain::Flat,
    }
}

#[test]
fn stand_scenario_tracks_the_default_pose() {
    let Some(layout) = bundle_or_skip() else {
        return;
    };
    let mut engine = kinematic_engine(&layout, Terrain::Flat);

    let report = sim::run(&mut engine, &stand(3.0)).expect("stand scenario");

    assert_eq!(report.backend, "kinematic");
    assert!(!report.fell, "a fixed-base stand must not fall");
    // The run starts at the boot pose, so the transient has to be real; a run
    // that starts on target would make the tolerance below meaningless.
    assert!(
        report.max_tracking_error > 0.1,
        "expected a boot transient, got max error {}",
        report.max_tracking_error
    );
    assert!(
        report.final_tracking_error < TRACKING_TOLERANCE_RAD,
        "final tracking error {} rad exceeds {} rad",
        report.final_tracking_error,
        TRACKING_TOLERANCE_RAD
    );
    assert_eq!(report.policy.action_dim, robospace_core::JOINT_COUNT);
}

#[test]
fn walking_scenarios_refuse_to_run_without_a_policy() {
    let Some(layout) = bundle_or_skip() else {
        return;
    };
    let mut engine = kinematic_engine(&layout, Terrain::Flat);

    let error = sim::run(
        &mut engine,
        &ScenarioSpec {
            name: Scenario::WalkStraight,
            ..ScenarioSpec::new(Scenario::WalkStraight, 1.0)
        },
    )
    .expect_err("a walking scenario must not silently stand still");

    let message = error.to_string();
    assert!(
        message.contains("walk-straight"),
        "unexpected error: {message}"
    );
    assert!(
        message.contains("neural policy"),
        "unexpected error: {message}"
    );
}

#[cfg(feature = "mujoco")]
#[test]
fn mujoco_stand_tracks_the_default_pose_with_a_fixed_base() {
    let Some(layout) = bundle_or_skip() else {
        return;
    };
    let mut engine = mujoco_engine(&layout, Terrain::Flat, true);

    let report = sim::run(&mut engine, &stand(3.0)).expect("mujoco stand");

    assert_eq!(report.backend, "mujoco");
    assert!(!report.gravity_fallback, "the free joint must be removable");
    assert!(!report.fell);
    assert!(
        report.max_tracking_error > 0.1,
        "expected a boot transient, got max error {}",
        report.max_tracking_error
    );
    assert!(
        report.final_tracking_error < TRACKING_TOLERANCE_RAD,
        "final tracking error {} rad exceeds {} rad",
        report.final_tracking_error,
        TRACKING_TOLERANCE_RAD
    );
    assert!(
        report.contacts.iter().any(|contact| contact.with_world),
        "a standing robot must touch the ground"
    );
}

#[cfg(feature = "mujoco")]
#[test]
fn every_terrain_loads_and_reports_contacts() {
    let Some(layout) = bundle_or_skip() else {
        return;
    };
    for terrain in [Terrain::Flat, Terrain::Rough, Terrain::Stairs] {
        let mut engine = mujoco_engine(&layout, terrain, true);
        let report = sim::run(
            &mut engine,
            &ScenarioSpec {
                terrain,
                ..stand(1.0)
            },
        )
        .expect("terrain run");
        assert_eq!(report.terrain, terrain);
        assert!(
            report.contacts.iter().any(|contact| contact.with_world),
            "{terrain}: no contact with the world"
        );
    }
}
