//! Scenario definitions and the runner that drives the engine.
//!
//! Scenarios are named after the deploy workflows they reproduce. A scenario
//! that a later stage owns is rejected with that stage named, instead of
//! silently running something that looks plausible.
//!
//! Each walking scenario owns a default command and terrain, so `sim run
//! --scenario walk-turn` does the obvious thing; `--cmd-vel` and `--terrain`
//! override them.

use crate::cmd::VelocitySource;
use crate::protocol::{CmdVel, PolicySource, Terrain};
use crate::rng::SplitMix64;
use crate::{Error, JOINT_COUNT, Result};

use super::engine::{Engine, RunReport};

/// A named simulation scenario.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Scenario {
    /// Hold the default pose with PD control.
    Stand,
    /// Hold the default pose with the built-in balance controller.
    StandBalance,
    /// Run the official policy and hold position.
    PolicyStand,
    WalkStraight,
    WalkTurn,
    WalkOmni,
    WalkRough,
    WalkStairs,
    WalkCmdStep,
    Getup,
    MotionTrack,
    WalkCanDrop,
}

impl Scenario {
    pub const ALL: [Scenario; 12] = [
        Scenario::Stand,
        Scenario::StandBalance,
        Scenario::PolicyStand,
        Scenario::WalkStraight,
        Scenario::WalkTurn,
        Scenario::WalkOmni,
        Scenario::WalkRough,
        Scenario::WalkStairs,
        Scenario::WalkCmdStep,
        Scenario::Getup,
        Scenario::MotionTrack,
        Scenario::WalkCanDrop,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            Scenario::Stand => "stand",
            Scenario::StandBalance => "stand-balance",
            Scenario::PolicyStand => "policy-stand",
            Scenario::WalkStraight => "walk-straight",
            Scenario::WalkTurn => "walk-turn",
            Scenario::WalkOmni => "walk-omni",
            Scenario::WalkRough => "walk-rough",
            Scenario::WalkStairs => "walk-stairs",
            Scenario::WalkCmdStep => "walk-cmd-step",
            Scenario::Getup => "getup",
            Scenario::MotionTrack => "motion-track",
            Scenario::WalkCanDrop => "walk-can-drop",
        }
    }

    /// Stage that will implement this scenario.
    pub const fn stage(self) -> &'static str {
        match self {
            Scenario::Stand => "P2",
            Scenario::StandBalance | Scenario::PolicyStand => "P3",
            _ => "P4",
        }
    }

    pub fn parse(value: &str) -> Result<Self> {
        let normalised = value.trim().to_ascii_lowercase().replace('_', "-");
        Self::ALL
            .into_iter()
            .find(|scenario| scenario.as_str() == normalised)
            .ok_or_else(|| {
                Error::Scenario(format!(
                    "unknown scenario `{value}` (available: {})",
                    Self::ALL
                        .iter()
                        .map(|scenario| scenario.as_str())
                        .collect::<Vec<_>>()
                        .join(", ")
                ))
            })
    }

    /// True when the scenario walks, i.e. needs a neural policy.
    pub const fn is_walking(self) -> bool {
        matches!(
            self,
            Scenario::WalkStraight
                | Scenario::WalkTurn
                | Scenario::WalkOmni
                | Scenario::WalkRough
                | Scenario::WalkStairs
                | Scenario::WalkCmdStep
                | Scenario::WalkCanDrop
        )
    }

    /// Command used when `--cmd-vel` is not given.
    pub const fn default_cmd(self) -> CmdVel {
        match self {
            Scenario::WalkStraight | Scenario::WalkCmdStep => CmdVel {
                vx: 0.5,
                vy: 0.0,
                yaw: 0.0,
            },
            Scenario::WalkTurn => CmdVel {
                vx: 0.3,
                vy: 0.0,
                yaw: 0.3,
            },
            Scenario::WalkOmni => CmdVel {
                vx: 0.3,
                vy: 0.2,
                yaw: 0.0,
            },
            Scenario::WalkRough | Scenario::WalkCanDrop => CmdVel {
                vx: 0.4,
                vy: 0.0,
                yaw: 0.0,
            },
            Scenario::WalkStairs => CmdVel {
                vx: 0.3,
                vy: 0.0,
                yaw: 0.0,
            },
            _ => CmdVel::zero(),
        }
    }

    /// Terrain used when `--terrain` is not given.
    pub const fn default_terrain(self) -> Terrain {
        match self {
            Scenario::WalkRough => Terrain::Rough,
            Scenario::WalkStairs => Terrain::Stairs,
            _ => Terrain::Flat,
        }
    }
}

impl std::fmt::Display for Scenario {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// One scenario invocation.
#[derive(Debug, Clone, PartialEq)]
pub struct ScenarioSpec {
    pub name: Scenario,
    pub duration_s: f32,
    /// `--cmd-vel`; `None` uses the scenario's own default.
    pub cmd: Option<CmdVel>,
    pub terrain: Terrain,
}

impl ScenarioSpec {
    /// A spec with the scenario's own command and terrain.
    pub fn new(name: Scenario, duration_s: f32) -> Self {
        Self {
            name,
            duration_s,
            cmd: None,
            terrain: name.default_terrain(),
        }
    }

    /// The command this run will actually ask for.
    pub fn cmd(&self) -> CmdVel {
        self.cmd.unwrap_or_else(|| self.name.default_cmd())
    }
}

/// Run a scenario to completion.
pub fn run(engine: &mut Engine, spec: &ScenarioSpec) -> Result<RunReport> {
    run_each(engine, spec, |_| Ok(()))
}

/// [`run`], handing every published snapshot to `on_tick`.
///
/// The recorder needs the snapshots the run publishes; everything else about a
/// scenario — the start pose, the command, the schedule — stays here so a
/// recorded run and a plain run cannot drift apart.
pub fn run_each<F>(engine: &mut Engine, spec: &ScenarioSpec, on_tick: F) -> Result<RunReport>
where
    F: FnMut(&crate::protocol::Snapshot) -> Result<()>,
{
    if spec.duration_s <= 0.0 {
        return Err(Error::Scenario("duration must be positive".into()));
    }
    engine.set_scenario(spec.name.as_str());

    match spec.name {
        Scenario::Stand => {
            // Boot pose: every joint at zero, as reported by the motors before
            // the deploy stack commands the default angles.
            engine.reset_pose([0.0; JOINT_COUNT]);
            let targets = engine.default_targets();
            engine.set_targets(targets);
            engine.set_cmd(CmdVel::zero());
            engine.run_each(spec.duration_s, on_tick)
        }
        Scenario::StandBalance => {
            // A robot that is already standing at its default pose, which is
            // where the motors are when the deploy stack takes over.
            let pose = engine.default_targets();
            engine.reset_pose(pose);
            engine.set_targets(pose);
            engine.set_cmd(CmdVel::zero());
            engine.run_each(spec.duration_s, on_tick)
        }
        Scenario::PolicyStand => {
            require_policy(engine, Scenario::PolicyStand)?;
            let pose = engine.default_targets();
            engine.reset_pose(pose);
            engine.set_cmd(CmdVel::zero());
            engine.run_each(spec.duration_s, on_tick)
        }
        walking if walking.is_walking() => run_walk(engine, spec, walking, on_tick),
        Scenario::Getup => {
            require_policy(engine, Scenario::Getup)?;
            let pose = require_motion(engine, Scenario::Getup)?;
            // The policy expects to start on the floor, not standing. The clip
            // knows the base pose it was recorded from; without one, lie back.
            match engine.motion_start_base() {
                Some(base) => engine.reset_pose_at(pose, base),
                None => engine.reset_pose_lying(pose),
            }
            engine.set_cmd(CmdVel::zero());
            engine.run_each(spec.duration_s, on_tick)
        }
        Scenario::MotionTrack => {
            require_policy(engine, Scenario::MotionTrack)?;
            require_motion(engine, Scenario::MotionTrack)?;
            let pose = engine.default_targets();
            engine.reset_pose(pose);
            engine.set_cmd(CmdVel::zero());
            engine.run_each(spec.duration_s, on_tick)
        }
        other => Err(Error::Scenario(format!(
            "scenario `{}` is not implemented yet (planned for {}); the engine can currently run \
             `stand`, `stand-balance`, `policy-stand`, the walking scenarios, `getup` and \
             `motion-track`",
            other.as_str(),
            other.stage()
        ))),
    }
}

/// The motion clip's starting pose, which is where a get-up run begins.
fn require_motion(engine: &Engine, scenario: Scenario) -> Result<[f32; JOINT_COUNT]> {
    engine.motion_reference().ok_or_else(|| {
        Error::Scenario(format!(
            "`{}` needs a motion clip, but the policy has none; pass `--motion <clip.npz>` or \
             select a model index that declares one, e.g. `--spec getup --index 1` or `--spec \
             beyondmimic --index 1`",
            scenario.as_str()
        ))
    })
}

/// Walking scenarios share the deploy stack's start-up: stand at the default
/// pose, then feed the policy a velocity command.
fn run_walk<F>(
    engine: &mut Engine,
    spec: &ScenarioSpec,
    scenario: Scenario,
    on_tick: F,
) -> Result<RunReport>
where
    F: FnMut(&crate::protocol::Snapshot) -> Result<()>,
{
    require_policy(engine, scenario)?;

    let pose = engine.default_targets();
    engine.reset_pose(pose);

    let cmd = spec.cmd();
    engine.set_cmd(cmd);
    if let Some(schedule) = schedule_for(scenario, cmd, engine.config().seed) {
        engine.set_velocity_source(schedule);
    }
    engine.run_each(spec.duration_s, on_tick)
}

fn require_policy(engine: &Engine, scenario: Scenario) -> Result<()> {
    if engine.policy_source() == PolicySource::Stand {
        return Err(Error::Scenario(format!(
            "`{}` needs a neural policy, but the run degraded to the standing controller; pass \
             `--policy <spec.yaml|model.onnx>` or run `robospace assets fetch rpo`",
            scenario.as_str()
        )));
    }
    Ok(())
}

/// The timed command schedule a scenario needs, if any.
fn schedule_for(scenario: Scenario, cmd: CmdVel, seed: u64) -> Option<VelocitySource> {
    match scenario {
        Scenario::WalkCmdStep => Some(VelocitySource::Schedule(vec![
            // Stand, walk, stop, walk slower: the deploy stack's step input.
            (2.0, cmd),
            (6.0, CmdVel::zero()),
            (
                10.0,
                CmdVel {
                    vx: cmd.vx * 0.6,
                    vy: cmd.vy,
                    yaw: cmd.yaw,
                },
            ),
        ])),
        Scenario::WalkCanDrop => Some(can_drop_schedule(cmd, seed)),
        _ => None,
    }
}

/// Commands that vanish for a moment, as they do when a CAN frame is lost.
///
/// The drops come from the seed, so the same seed always produces the same
/// schedule and a benchmark comparison is fair.
fn can_drop_schedule(cmd: CmdVel, seed: u64) -> VelocitySource {
    let mut rng = SplitMix64::new(seed ^ 0x9e37_79b9_7f4a_7c15);
    let mut entries = vec![(0.0, cmd)];
    let mut time = 0.0;
    for _ in 0..64 {
        // Between 2.5 s and 5.5 s of walking, then a 0.3–0.6 s outage.
        time += 2.5 + rng.unit() * 3.0;
        entries.push((time, CmdVel::zero()));
        time += 0.3 + rng.unit() * 0.3;
        entries.push((time, cmd));
    }
    VelocitySource::Schedule(entries)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_every_scenario_name() {
        for scenario in Scenario::ALL {
            assert_eq!(Scenario::parse(scenario.as_str()).unwrap(), scenario);
        }
        assert_eq!(
            Scenario::parse("walk_straight").unwrap(),
            Scenario::WalkStraight
        );
        assert!(Scenario::parse("moonwalk").is_err());
    }

    #[test]
    fn error_lists_the_available_scenarios() {
        let message = Scenario::parse("nope").unwrap_err().to_string();
        assert!(message.contains("stand"));
        assert!(message.contains("walk-straight"));
    }

    #[test]
    fn walking_scenarios_default_to_a_command_and_terrain() {
        for scenario in Scenario::ALL {
            let spec = ScenarioSpec::new(scenario, 5.0);
            assert_eq!(spec.terrain, scenario.default_terrain());
            if scenario.is_walking() {
                assert!(
                    !scenario.default_cmd().is_zero(),
                    "{scenario} must ask for motion"
                );
            }
        }
        assert_eq!(Scenario::WalkRough.default_terrain(), Terrain::Rough);
        assert_eq!(Scenario::WalkStairs.default_terrain(), Terrain::Stairs);
        assert_eq!(Scenario::WalkStraight.default_terrain(), Terrain::Flat);
        // The default forward speed is inside the official clip range.
        let vx = Scenario::WalkStraight.default_cmd().vx;
        assert!((0.4..=0.6).contains(&vx), "default vx {vx}");
    }

    #[test]
    fn an_explicit_command_wins_over_the_default() {
        let mut spec = ScenarioSpec::new(Scenario::WalkStraight, 5.0);
        assert_eq!(spec.cmd(), Scenario::WalkStraight.default_cmd());
        let cmd = CmdVel {
            vx: 0.2,
            ..CmdVel::zero()
        };
        spec.cmd = Some(cmd);
        assert_eq!(spec.cmd(), cmd);
    }

    #[test]
    fn the_command_step_schedule_starts_still_and_ends_slower() {
        let cmd = Scenario::WalkStraight.default_cmd();
        let schedule = schedule_for(Scenario::WalkCmdStep, cmd, 0).expect("schedule");
        assert_eq!(schedule.at(0.0), CmdVel::zero());
        assert_eq!(schedule.at(1.9), CmdVel::zero());
        assert_eq!(schedule.at(2.0), cmd);
        assert_eq!(schedule.at(6.0), CmdVel::zero());
        assert!((schedule.at(10.0).vx - cmd.vx * 0.6).abs() < 1e-6);
    }

    #[test]
    fn the_can_drop_schedule_is_seeded_and_returns_to_the_command() {
        let cmd = Scenario::WalkRough.default_cmd();
        let schedule = schedule_for(Scenario::WalkCanDrop, cmd, 3).expect("schedule");
        let same = schedule_for(Scenario::WalkCanDrop, cmd, 3).expect("schedule");
        assert_eq!(schedule, same, "the same seed must replay identically");
        assert_ne!(
            schedule,
            schedule_for(Scenario::WalkCanDrop, cmd, 4).expect("schedule")
        );

        assert_eq!(schedule.at(0.0), cmd);
        // Somewhere in the first ten seconds the command must vanish.
        assert!(
            (0..10_000)
                .map(|tick| schedule.at(tick as f32 * 0.001))
                .any(|value| value.is_zero()),
            "a CAN drop must zero the command"
        );
        // And it must come back.
        assert_eq!(schedule.at(60.0), cmd);
    }

    #[test]
    fn only_walking_scenarios_are_marked_as_walking() {
        assert!(Scenario::WalkStraight.is_walking());
        assert!(Scenario::WalkCanDrop.is_walking());
        assert!(!Scenario::Stand.is_walking());
        assert!(!Scenario::PolicyStand.is_walking());
        assert!(!Scenario::Getup.is_walking());
    }
}
