//! Scenario definitions and the runner that drives the engine.
//!
//! Scenarios are named after the deploy workflows they reproduce. A scenario
//! that a later stage owns is rejected with that stage named, instead of
//! silently running something that looks plausible.

use crate::protocol::{CmdVel, Terrain};
use crate::{Error, JOINT_COUNT, Result};

use super::engine::{Engine, RunReport};

/// A named simulation scenario.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Scenario {
    /// Hold the default pose with PD control.
    Stand,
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
    pub const ALL: [Scenario; 11] = [
        Scenario::Stand,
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
            Scenario::PolicyStand => "P3",
            Scenario::Getup | Scenario::MotionTrack => "P4",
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
    pub cmd: CmdVel,
    pub terrain: Terrain,
}

/// Run a scenario to completion.
pub fn run(engine: &mut Engine, spec: &ScenarioSpec) -> Result<RunReport> {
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
            engine.run(spec.duration_s)
        }
        other => Err(Error::Scenario(format!(
            "scenario `{}` is not implemented yet (planned for {}); the engine can currently run \
             `stand`",
            other.as_str(),
            other.stage()
        ))),
    }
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
}
