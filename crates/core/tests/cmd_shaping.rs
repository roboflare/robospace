//! The velocity command path: `/cmd_vel`, keyboard and joystick all reach the
//! engine through `Engine::set_cmd`, which must clip against the active spec's
//! `clip_cmd` and only ramp when the caller asked for one.
//!
//! Like the other bundle tests these skip (with a reason) when the pinned
//! assets are not installed.

use robospace_core::assets::{AssetLayout, ModelSelection};
use robospace_core::sim::{self, Engine, EngineConfig, RobotModel};
use robospace_core::{CmdVel, PdController, PolicySpec, RobotConfig, Terrain};

const CLIP: [f32; 6] = [-0.4, 0.6, -0.4, 0.4, -0.8, 0.8];

fn bundle_or_skip() -> Option<AssetLayout> {
    let layout = AssetLayout::discover();
    let installed = layout
        .verify(ModelSelection::Default, false)
        .map(|report| report.is_ok())
        .unwrap_or(false);
    if !installed {
        eprintln!(
            "skipping cmd_shaping: no verified bundle under {}; run `robospace assets fetch rpo`",
            layout.root().display()
        );
        return None;
    }
    Some(layout)
}

fn engine(layout: &AssetLayout) -> Engine {
    let robot_config =
        RobotConfig::load(layout.bundle_dir().join("robot.yaml")).expect("robot.yaml");
    let robot = RobotModel::load(
        &layout.bundle_dir().join("description/urdf/rpo.urdf"),
        &robot_config,
    )
    .expect("rpo.urdf");
    let spec = PolicySpec::load(layout.bundle_dir().join("configs/default.yaml")).expect("spec");
    let controller = PdController::from_spec(&spec, &robot).expect("PD gains");
    let terrain = sim::terrain::resolve(layout, Terrain::Flat, None, None).expect("terrain");
    Engine::new(
        robot,
        controller,
        terrain,
        EngineConfig {
            realtime_factor: 0.0,
            ..EngineConfig::default()
        },
    )
    .expect("kinematic engine")
}

#[test]
fn the_engine_clips_the_command_against_the_spec() {
    let Some(layout) = bundle_or_skip() else {
        return;
    };
    let mut engine = engine(&layout);
    engine.set_cmd_limits(CLIP, 0.0);

    engine.set_cmd(CmdVel {
        vx: 2.0,
        vy: -2.0,
        yaw: -3.0,
    });

    // Published at once: the deploy stack has no slew limiter.
    assert_eq!(
        engine.cmd(),
        CmdVel {
            vx: 0.6,
            vy: -0.4,
            yaw: -0.8
        }
    );
    assert_eq!(engine.snapshot().cmd, engine.cmd());
}

#[test]
fn a_ramp_holds_the_policy_back_until_it_has_elapsed() {
    let Some(layout) = bundle_or_skip() else {
        return;
    };
    let mut engine = engine(&layout);
    engine.set_cmd_limits(CLIP, 1.0);

    engine.set_cmd(CmdVel {
        vx: 0.6,
        ..CmdVel::zero()
    });
    assert_eq!(engine.cmd().vx, 0.0, "the ramp starts from rest");

    for _ in 0..500 {
        engine.step(0.001).expect("step");
    }
    assert!(
        (engine.cmd().vx - 0.3).abs() < 1e-3,
        "half the ramp should be half the command, got {}",
        engine.cmd().vx
    );

    for _ in 0..500 {
        engine.step(0.001).expect("step");
    }
    assert!((engine.cmd().vx - 0.6).abs() < 1e-6);
    assert_eq!(engine.snapshot().cmd.vx, 0.6);
}
