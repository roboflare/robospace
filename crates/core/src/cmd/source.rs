//! Where a scenario's velocity command comes from.
//!
//! At runtime the topic, keyboard and joystick sources all end up calling
//! [`crate::sim::Engine::set_cmd`]; a scenario only needs to produce the target
//! over time. Keeping that here makes `walk-cmd-step` and a future scripted
//! demo share one implementation.

use crate::protocol::CmdVel;

/// A command as a function of simulated time.
#[derive(Debug, Clone, PartialEq)]
pub enum VelocitySource {
    /// One command for the whole run.
    Fixed(CmdVel),
    /// Piecewise constant; entries must be sorted by time and the first one
    /// applies from `t = 0` (before that the command is zero).
    Schedule(Vec<(f32, CmdVel)>),
}

impl VelocitySource {
    pub fn fixed(cmd: CmdVel) -> Self {
        Self::Fixed(cmd)
    }

    /// A single step at `at` seconds.
    pub fn step(at: f32, cmd: CmdVel) -> Self {
        Self::Schedule(vec![(at, cmd)])
    }

    /// The command in force at `time`.
    pub fn at(&self, time: f32) -> CmdVel {
        match self {
            Self::Fixed(cmd) => *cmd,
            Self::Schedule(entries) => entries
                .iter()
                .take_while(|(at, _)| *at <= time)
                .last()
                .map_or_else(CmdVel::zero, |(_, cmd)| *cmd),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn forward(vx: f32) -> CmdVel {
        CmdVel {
            vx,
            ..CmdVel::zero()
        }
    }

    #[test]
    fn a_fixed_source_never_changes() {
        let source = VelocitySource::fixed(forward(0.5));
        assert_eq!(source.at(0.0), forward(0.5));
        assert_eq!(source.at(100.0), forward(0.5));
    }

    #[test]
    fn a_schedule_steps_at_its_times() {
        let source = VelocitySource::Schedule(vec![(2.0, forward(0.5)), (6.0, forward(0.0))]);
        assert_eq!(source.at(0.0), CmdVel::zero());
        assert_eq!(source.at(1.999), CmdVel::zero());
        assert_eq!(source.at(2.0), forward(0.5));
        assert_eq!(source.at(5.9), forward(0.5));
        assert_eq!(source.at(6.0), CmdVel::zero());
    }

    #[test]
    fn a_single_step_source_holds_after_the_step() {
        let source = VelocitySource::step(1.0, forward(0.3));
        assert_eq!(source.at(0.5), CmdVel::zero());
        assert_eq!(source.at(10.0), forward(0.3));
    }
}
