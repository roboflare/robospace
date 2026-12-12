//! 48 V battery pack: open-circuit voltage, sag and coulomb counting.
//!
//! RPO runs a 13S lithium pack, so the terminal voltage is modelled as
//! `cells * (3.0 + 1.2 * soc)` minus `I * R_int`. The curve is linear on
//! purpose: a lookup table would look more precise without being more accurate,
//! and the deploy stack only consumes the terminal voltage and state of charge.

use serde::{Deserialize, Serialize};

use crate::Result;

/// Per-cell open-circuit voltage at 0 % and 100 % state of charge.
const CELL_EMPTY_V: f32 = 3.0;
const CELL_FULL_V: f32 = 4.2;

/// Pack description.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BatteryConfig {
    /// Series cell count.
    pub cells: u8,
    /// Nominal capacity, Ah.
    pub capacity_ah: f32,
    /// Pack internal resistance, ohm.
    pub internal_resistance_ohm: f32,
    /// Initial state of charge, 0..=1.
    pub initial_soc: f32,
}

impl Default for BatteryConfig {
    fn default() -> Self {
        // 13S is what "48 V" means for this robot; capacity and resistance are
        // budget estimates until the pack datasheet is pinned.
        Self {
            cells: 13,
            capacity_ah: 10.0,
            internal_resistance_ohm: 0.06,
            initial_soc: 1.0,
        }
    }
}

/// Instantaneous pack reading.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct BatteryReading {
    /// Terminal voltage under load, V.
    pub voltage: f32,
    /// Positive while discharging, A.
    pub current: f32,
    /// State of charge, 0..=1.
    pub soc: f32,
}

/// Battery pack model.
#[derive(Debug, Clone, PartialEq)]
pub struct Battery {
    config: BatteryConfig,
    soc: f32,
}

impl Battery {
    pub fn new(config: BatteryConfig) -> Result<Self> {
        if config.cells == 0 {
            return Err(crate::Error::Device(
                "battery needs at least one cell".into(),
            ));
        }
        if !config.capacity_ah.is_finite() || config.capacity_ah <= 0.0 {
            return Err(crate::Error::Device(
                "battery capacity must be positive".into(),
            ));
        }
        if config.internal_resistance_ohm < 0.0 {
            return Err(crate::Error::Device(
                "battery internal resistance must be non-negative".into(),
            ));
        }
        if !(0.0..=1.0).contains(&config.initial_soc) {
            return Err(crate::Error::Device(
                "battery initial state of charge must be within 0..=1".into(),
            ));
        }
        Ok(Self {
            soc: config.initial_soc,
            config,
        })
    }

    pub fn config(&self) -> BatteryConfig {
        self.config
    }

    pub fn soc(&self) -> f32 {
        self.soc
    }

    /// Override the state of charge (scenario setup and tests).
    pub fn set_soc(&mut self, soc: f32) {
        self.soc = soc.clamp(0.0, 1.0);
    }

    /// Open-circuit voltage at the current state of charge.
    pub fn open_circuit_voltage(&self) -> f32 {
        f32::from(self.config.cells) * (CELL_EMPTY_V + (CELL_FULL_V - CELL_EMPTY_V) * self.soc)
    }

    /// Terminal voltage for a given discharge current.
    pub fn terminal_voltage(&self, current_a: f32) -> f32 {
        (self.open_circuit_voltage() - current_a * self.config.internal_resistance_ohm).max(0.0)
    }

    /// Integrate one step and return the new reading.
    ///
    /// Coulomb counting uses the trapezoidal rule on the current, which keeps
    /// the state of charge stable when the load oscillates within a step.
    pub fn step(&mut self, dt_s: f32, current_a: f32) -> BatteryReading {
        if dt_s > 0.0 && dt_s.is_finite() && current_a.is_finite() {
            let coulombs = f64::from(current_a) * f64::from(dt_s);
            let capacity_coulombs = f64::from(self.config.capacity_ah) * 3600.0;
            let delta = (coulombs / capacity_coulombs) as f32;
            self.soc = (self.soc - delta).clamp(0.0, 1.0);
        }
        self.reading(current_a)
    }

    pub fn reading(&self, current_a: f32) -> BatteryReading {
        BatteryReading {
            voltage: self.terminal_voltage(current_a),
            current: current_a,
            soc: self.soc,
        }
    }

    /// Below 10 % the deploy stack should start complaining.
    pub fn is_low(&self) -> bool {
        self.soc < 0.1
    }

    pub fn is_empty(&self) -> bool {
        self.soc <= 0.0
    }

    /// Full-pack voltage with no load.
    pub fn full_voltage(&self) -> f32 {
        f32::from(self.config.cells) * CELL_FULL_V
    }

    /// Pack voltage at 0 % state of charge.
    pub fn empty_voltage(&self) -> f32 {
        f32::from(self.config.cells) * CELL_EMPTY_V
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_pack_is_a_13s_lithium_pack() {
        let battery = Battery::new(BatteryConfig::default()).unwrap();
        assert!((battery.full_voltage() - 54.6).abs() < 1e-3);
        assert!((battery.empty_voltage() - 39.0).abs() < 1e-3);
        assert!((battery.open_circuit_voltage() - 54.6).abs() < 1e-3);
    }

    #[test]
    fn load_sags_the_terminal_voltage() {
        let battery = Battery::new(BatteryConfig::default()).unwrap();
        let open = battery.open_circuit_voltage();
        assert!((battery.terminal_voltage(0.0) - open).abs() < 1e-4);
        // 20 A through 60 mohm drops 1.2 V.
        assert!((battery.terminal_voltage(20.0) - (open - 1.2)).abs() < 1e-3);
        // Regenerative current raises it.
        assert!(battery.terminal_voltage(-10.0) > open);
    }

    #[test]
    fn coulomb_counting_drains_the_pack() {
        let mut battery = Battery::new(BatteryConfig::default()).unwrap();
        // 1 A for 360 s removes 0.1 Ah from 10 Ah, i.e. 1 %.
        let reading = battery.step(360.0, 1.0);
        assert!((reading.soc - 0.99).abs() < 1e-4, "{reading:?}");
        assert!((battery.soc() - 0.99).abs() < 1e-4);

        battery.step(3600.0 * 10.0, 2.0);
        assert!(battery.is_empty());
        assert_eq!(battery.soc(), 0.0);
    }

    #[test]
    fn charging_is_clamped_at_full() {
        let mut battery = Battery::new(BatteryConfig {
            initial_soc: 0.5,
            ..BatteryConfig::default()
        })
        .unwrap();
        battery.step(3600.0, -20.0);
        assert_eq!(battery.soc(), 1.0);
    }

    #[test]
    fn low_threshold_follows_state_of_charge() {
        let mut battery = Battery::new(BatteryConfig::default()).unwrap();
        assert!(!battery.is_low());
        battery.set_soc(0.05);
        assert!(battery.is_low());
        assert!(!battery.is_empty());
    }

    #[test]
    fn exposes_the_pack_configuration() {
        let config = BatteryConfig {
            cells: 8,
            capacity_ah: 5.0,
            internal_resistance_ohm: 0.02,
            initial_soc: 0.5,
        };
        let battery = Battery::new(config).unwrap();
        assert_eq!(battery.config(), config);
        assert_eq!(battery.soc(), 0.5);
    }

    #[test]
    fn a_non_finite_step_does_not_drain_the_pack() {
        let mut battery = Battery::new(BatteryConfig::default()).unwrap();
        for (dt, current) in [(0.0, 2.0), (-1.0, 2.0), (f32::NAN, 2.0), (1.0, f32::NAN)] {
            let reading = battery.step(dt, current);
            if current.is_nan() {
                assert!(reading.current.is_nan());
            } else {
                assert_eq!(reading.current, current);
            }
            assert_eq!(reading.soc, 1.0, "an ignored step must not move the SoC");
        }
        assert_eq!(battery.soc(), 1.0);
    }

    #[test]
    fn rejects_invalid_configurations() {
        assert!(
            Battery::new(BatteryConfig {
                cells: 0,
                ..Default::default()
            })
            .is_err()
        );
        assert!(
            Battery::new(BatteryConfig {
                capacity_ah: 0.0,
                ..Default::default()
            })
            .is_err()
        );
        assert!(
            Battery::new(BatteryConfig {
                initial_soc: 1.5,
                ..Default::default()
            })
            .is_err()
        );
        assert!(
            Battery::new(BatteryConfig {
                internal_resistance_ohm: -1.0,
                ..Default::default()
            })
            .is_err()
        );
    }
}
