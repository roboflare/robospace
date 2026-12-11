//! RDK X5 compute board: power budget and lumped thermal model.
//!
//! The SoC is not simulated cycle-accurately. What matters for the deploy stack
//! is the envelope: how much power the board pulls at a given load, how hot it
//! gets, and when it throttles — because a throttled X5 is exactly the failure
//! mode that makes a policy miss its control deadline on real hardware.

use crate::{Error, Result};

use super::BoardSpec;

/// RDK X5 as a power/thermal budget model.
#[derive(Debug, Clone, PartialEq)]
pub struct RdkX5 {
    spec: BoardSpec,
}

impl RdkX5 {
    pub const ID: &'static str = "rdk_x5";

    /// Parse and validate the embedded board description.
    pub fn load() -> Result<Self> {
        let spec = BoardSpec::from_yaml_str(super::RDK_X5_YAML)?;
        if spec.id != Self::ID {
            return Err(Error::Board(format!(
                "expected board id `{}`, found `{}`",
                Self::ID,
                spec.id
            )));
        }
        Ok(Self { spec })
    }

    pub fn spec(&self) -> &BoardSpec {
        &self.spec
    }

    /// Dissipation for a normalised compute load (`0..=1`), watts.
    ///
    /// Linear between the idle and peak figures in the board description; the
    /// real curve is load-dependent but the linear envelope is what the power
    /// panel needs.
    pub fn power_w(&self, load: f32) -> f32 {
        let limits = &self.spec.limits;
        let load = load.clamp(0.0, 1.0);
        limits.power_idle_w + (limits.power_peak_w - limits.power_idle_w) * load
    }

    /// One explicit-Euler step of the lumped RC thermal model.
    ///
    /// `dT/dt = (P - (T - T_ambient) / R_th) / C_th`
    ///
    /// Returns `temp_c` unchanged when the board description has no thermal
    /// parameters, so a missing calibration degrades to "no thermal model"
    /// rather than a division by zero.
    pub fn thermal_step(&self, temp_c: f32, power_w: f32, ambient_c: f32, dt_s: f32) -> f32 {
        let limits = &self.spec.limits;
        let resistance = limits.thermal_resistance_c_per_w;
        let capacity = limits.thermal_capacity_j_per_k;
        if resistance <= 0.0 || capacity <= 0.0 || dt_s <= 0.0 {
            return temp_c;
        }
        let dissipated = (temp_c - ambient_c) / resistance;
        temp_c + (power_w - dissipated) / capacity * dt_s
    }

    /// Equilibrium temperature for a sustained load.
    pub fn steady_temp_c(&self, power_w: f32, ambient_c: f32) -> f32 {
        ambient_c + power_w * self.spec.limits.thermal_resistance_c_per_w
    }

    /// True once the SoC crosses its throttle temperature.
    pub fn is_throttled(&self, temp_c: f32) -> bool {
        let limit = self.spec.limits.throttle_temp_c;
        limit > 0.0 && temp_c >= limit
    }

    /// True when the board would shut down.
    pub fn is_shutdown(&self, temp_c: f32) -> bool {
        let limit = self.spec.limits.shutdown_temp_c;
        limit > 0.0 && temp_c >= limit
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loads_embedded_description() {
        let board = RdkX5::load().expect("embedded rdk_x5.yaml must validate");
        assert_eq!(board.spec().kind, crate::boards::BoardKind::Compute);
        assert!(board.spec().rail("vin5v").is_some());
    }

    #[test]
    fn power_follows_load_and_clamps() {
        let board = RdkX5::load().unwrap();
        let idle = board.spec().limits.power_idle_w;
        let peak = board.spec().limits.power_peak_w;
        assert!((board.power_w(0.0) - idle).abs() < 1e-6);
        assert!((board.power_w(1.0) - peak).abs() < 1e-6);
        assert!((board.power_w(2.0) - peak).abs() < 1e-6);
        assert!(board.power_w(0.5) > idle && board.power_w(0.5) < peak);
    }

    #[test]
    fn thermal_step_approaches_steady_state() {
        let board = RdkX5::load().unwrap();
        let ambient = 25.0;
        let power = board.spec().limits.power_peak_w;
        let target = board.steady_temp_c(power, ambient);

        let mut temp = ambient;
        // The lumped time constant is R_th * C_th = 157 s, so integrate for
        // roughly six time constants before comparing.
        for _ in 0..100_000 {
            temp = board.thermal_step(temp, power, ambient, 0.01);
        }
        assert!(
            (temp - target).abs() < 0.5,
            "expected ~{target} °C, settled at {temp} °C"
        );
    }

    #[test]
    fn throttles_at_the_documented_temperature() {
        let board = RdkX5::load().unwrap();
        let limit = board.spec().limits.throttle_temp_c;
        assert!(!board.is_throttled(limit - 0.1));
        assert!(board.is_throttled(limit));
        assert!(board.is_throttled(limit + 5.0));
    }

    #[test]
    fn shuts_down_at_the_documented_temperature() {
        let board = RdkX5::load().unwrap();
        let limit = board.spec().limits.shutdown_temp_c;
        assert!(!board.is_shutdown(limit - 0.1));
        assert!(board.is_shutdown(limit));
        assert!(board.is_shutdown(limit + 5.0));
    }

    #[test]
    fn a_zero_length_step_holds_the_temperature() {
        let board = RdkX5::load().unwrap();
        assert_eq!(board.thermal_step(41.0, 12.0, 25.0, 0.0), 41.0);
    }
}
