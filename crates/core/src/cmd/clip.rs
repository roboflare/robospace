//! Command clipping and the optional ramp.
//!
//! The deploy stack clamps `/cmd_vel` against the active policy's `clip_cmd`
//! and publishes it as-is; there is no slew limiter. `--cmd-ramp` keeps that
//! behaviour by default (`0`) and only adds a linear ramp when the caller asks
//! for one, so a run with the default settings matches the robot exactly.

use crate::protocol::CmdVel;

/// `[vx_min, vx_max, vy_min, vy_max, yaw_min, yaw_max]`.
pub type ClipRange = [f32; 6];

/// Clamp a command against a spec's `clip_cmd`.
pub fn clip_command(cmd: CmdVel, clip: &ClipRange) -> CmdVel {
    cmd.clamped(clip)
}

/// Clips a target command and, when asked, ramps the published value to it.
///
/// The ramp is linear: `ramp_s` is the time the value takes to reach a new
/// target from wherever it is when that target arrives, so a step command
/// reaches its target exactly at `ramp_s` and never overshoots.
#[derive(Debug, Clone, PartialEq)]
pub struct CmdLimiter {
    clip: ClipRange,
    ramp_s: f32,
    target: CmdVel,
    current: CmdVel,
    /// Per-axis slew rate, `units/s`, recomputed whenever the target moves.
    rate: CmdVel,
}

impl CmdLimiter {
    /// `ramp_s == 0` publishes the clipped target on the next tick.
    pub fn new(clip: ClipRange, ramp_s: f32) -> Self {
        Self {
            clip,
            ramp_s: ramp_s.max(0.0),
            target: CmdVel::zero(),
            current: CmdVel::zero(),
            rate: CmdVel::zero(),
        }
    }

    pub fn clip(&self) -> &ClipRange {
        &self.clip
    }

    pub fn ramp_s(&self) -> f32 {
        self.ramp_s
    }

    /// Replace the clip range, keeping the current value.
    pub fn set_clip(&mut self, clip: ClipRange) {
        self.clip = clip;
        self.current = clip_command(self.current, &clip);
        self.target = clip_command(self.target, &clip);
        self.refresh_rate();
    }

    /// Change the ramp time; `0` restores pure clipping.
    pub fn set_ramp_s(&mut self, ramp_s: f32) {
        self.ramp_s = ramp_s.max(0.0);
        self.refresh_rate();
    }

    /// The command the caller wants; it is clipped when published.
    pub fn set_target(&mut self, cmd: CmdVel) {
        self.target = clip_command(cmd, &self.clip);
        self.refresh_rate();
    }

    pub fn target(&self) -> CmdVel {
        self.target
    }

    /// The value published on the last tick.
    pub fn current(&self) -> CmdVel {
        self.current
    }

    /// Advance `dt` seconds and return the value to publish.
    pub fn step(&mut self, dt: f32) -> CmdVel {
        let target = clip_command(self.target, &self.clip);
        if self.ramp_s <= 0.0 {
            self.current = target;
            return self.current;
        }
        if dt <= 0.0 {
            return self.current;
        }
        let max_step = CmdVel {
            vx: self.rate.vx * dt,
            vy: self.rate.vy * dt,
            yaw: self.rate.yaw * dt,
        };
        self.current = CmdVel {
            vx: advance(self.current.vx, target.vx, max_step.vx),
            vy: advance(self.current.vy, target.vy, max_step.vy),
            yaw: advance(self.current.yaw, target.yaw, max_step.yaw),
        };
        self.current
    }

    /// Spread the remaining distance over `ramp_s` so the ramp is linear.
    fn refresh_rate(&mut self) {
        if self.ramp_s <= 0.0 {
            self.rate = CmdVel::zero();
            return;
        }
        self.rate = CmdVel {
            vx: (self.target.vx - self.current.vx) / self.ramp_s,
            vy: (self.target.vy - self.current.vy) / self.ramp_s,
            yaw: (self.target.yaw - self.current.yaw) / self.ramp_s,
        };
    }
}

/// Move `current` towards `target` by at most `step`, never overshooting.
fn advance(current: f32, target: f32, step: f32) -> f32 {
    let delta = target - current;
    if delta.abs() <= step.abs() {
        target
    } else {
        current + step
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CLIP: ClipRange = [-0.4, 0.6, -0.4, 0.4, -0.8, 0.8];

    #[test]
    fn clipping_matches_the_spec_range() {
        let cmd = CmdVel {
            vx: 2.0,
            vy: -2.0,
            yaw: 0.3,
        };
        assert_eq!(
            clip_command(cmd, &CLIP),
            CmdVel {
                vx: 0.6,
                vy: -0.4,
                yaw: 0.3
            }
        );
    }

    #[test]
    fn zero_ramp_publishes_the_target_immediately() {
        let mut limiter = CmdLimiter::new(CLIP, 0.0);
        limiter.set_target(CmdVel {
            vx: 0.5,
            ..CmdVel::zero()
        });
        assert_eq!(limiter.step(0.004).vx, 0.5);
    }

    #[test]
    fn a_ramp_reaches_the_target_after_ramp_s() {
        let mut limiter = CmdLimiter::new(CLIP, 0.5);
        limiter.set_target(CmdVel {
            vx: 0.5,
            ..CmdVel::zero()
        });
        // Half way through the ramp.
        for _ in 0..125 {
            limiter.step(0.002);
        }
        assert!((limiter.current().vx - 0.25).abs() < 1e-3);
        for _ in 0..125 {
            limiter.step(0.002);
        }
        assert!((limiter.current().vx - 0.5).abs() < 1e-6);
        // It does not overshoot.
        limiter.step(0.002);
        assert!((limiter.current().vx - 0.5).abs() < 1e-6);
    }

    #[test]
    fn the_target_is_clipped_before_ramping() {
        let mut limiter = CmdLimiter::new(CLIP, 1.0);
        limiter.set_target(CmdVel {
            vx: 10.0,
            ..CmdVel::zero()
        });
        for _ in 0..1000 {
            limiter.step(0.001);
        }
        assert!((limiter.current().vx - 0.6).abs() < 1e-6);
    }

    #[test]
    fn changing_the_clip_reclamps_the_current_value() {
        let mut limiter = CmdLimiter::new(CLIP, 0.0);
        limiter.set_target(CmdVel {
            vx: 0.6,
            ..CmdVel::zero()
        });
        limiter.step(0.004);
        limiter.set_clip([-0.4, 0.2, -0.4, 0.4, -0.8, 0.8]);
        assert_eq!(limiter.current().vx, 0.2);
    }

    #[test]
    fn a_retarget_mid_ramp_takes_ramp_s_from_the_current_value() {
        let mut limiter = CmdLimiter::new(CLIP, 1.0);
        limiter.set_target(CmdVel {
            vx: 0.6,
            ..CmdVel::zero()
        });
        for _ in 0..250 {
            limiter.step(0.001);
        }
        assert!((limiter.current().vx - 0.15).abs() < 1e-4);
        // Reversing now has 0.15 + 0.4 to cover, in one second.
        limiter.set_target(CmdVel {
            vx: -0.4,
            ..CmdVel::zero()
        });
        limiter.step(0.5);
        assert!((limiter.current().vx - (-0.125)).abs() < 1e-4);
        for _ in 0..500 {
            limiter.step(0.001);
        }
        assert!((limiter.current().vx - (-0.4)).abs() < 1e-6);
    }

    #[test]
    fn dropping_the_ramp_publishes_the_target_at_once() {
        let mut limiter = CmdLimiter::new(CLIP, 10.0);
        limiter.set_target(CmdVel {
            vx: 0.5,
            ..CmdVel::zero()
        });
        limiter.step(0.001);
        limiter.set_ramp_s(0.0);
        assert_eq!(limiter.step(0.001).vx, 0.5);
    }

    #[test]
    fn accessors_report_the_clip_and_the_pending_target() {
        let mut limiter = CmdLimiter::new(CLIP, -1.0);
        assert_eq!(limiter.clip(), &CLIP);
        assert_eq!(limiter.ramp_s(), 0.0, "negative ramps are clamped to zero");
        assert_eq!(limiter.target(), CmdVel::zero());
        assert_eq!(limiter.current(), CmdVel::zero());

        let target = CmdVel {
            vx: 0.3,
            vy: -0.2,
            yaw: 0.1,
        };
        limiter.set_target(target);
        assert_eq!(limiter.target(), target);
    }

    #[test]
    fn a_non_positive_step_preserves_the_published_command() {
        let mut limiter = CmdLimiter::new(CLIP, 0.5);
        limiter.set_target(CmdVel {
            vx: 0.6,
            ..CmdVel::zero()
        });
        assert_eq!(limiter.step(0.25).vx, 0.3);
        let published = limiter.current();
        assert_eq!(limiter.step(0.0), published);
        assert_eq!(limiter.step(-0.25), published);
        assert_eq!(limiter.current(), published);
    }
}
