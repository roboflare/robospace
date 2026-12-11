//! Tri-in-one board: 48 V distribution, 48→5 V buck, four CAN channels.
//!
//! The board is the single point where electrical behaviour is observable, so
//! the numbers computed here feed the power panel, the battery model and the
//! `doctor` output.

use crate::{Error, Result};

use super::BoardSpec;

/// Rail ids referenced by the model.
const BATTERY_RAIL: &str = "bat48";
const LOGIC_RAIL: &str = "rail5v";

/// Tri-in-one board as a power model.
#[derive(Debug, Clone, PartialEq)]
pub struct TriOne {
    spec: BoardSpec,
    battery_voltage_v: f32,
    logic_voltage_v: f32,
    logic_current_limit_a: f32,
    efficiency: f32,
}

impl TriOne {
    pub const ID: &'static str = "tri_one";

    pub fn load() -> Result<Self> {
        let spec = BoardSpec::from_yaml_str(super::TRI_ONE_YAML)?;
        if spec.id != Self::ID {
            return Err(Error::Board(format!(
                "expected board id `{}`, found `{}`",
                Self::ID,
                spec.id
            )));
        }
        let battery = spec
            .rail(BATTERY_RAIL)
            .ok_or_else(|| Error::Board(format!("tri-one board has no `{BATTERY_RAIL}` rail")))?;
        let logic = spec
            .rail(LOGIC_RAIL)
            .ok_or_else(|| Error::Board(format!("tri-one board has no `{LOGIC_RAIL}` rail")))?;
        let converter = logic
            .converter
            .ok_or_else(|| Error::Board(format!("rail `{LOGIC_RAIL}` has no 48->5 V converter")))?;
        Ok(Self {
            battery_voltage_v: battery.voltage_v,
            logic_voltage_v: logic.voltage_v,
            logic_current_limit_a: logic.max_current_a,
            efficiency: converter.efficiency,
            spec,
        })
    }

    pub fn spec(&self) -> &BoardSpec {
        &self.spec
    }

    /// 5 V current after the buck's hard current limit, amps.
    pub fn rail5v_current(&self, requested_a: f32) -> f32 {
        requested_a.clamp(0.0, self.logic_current_limit_a)
    }

    /// Heat dissipated by the buck at a given 5 V load, watts.
    pub fn converter_loss_w(&self, load5v_a: f32) -> f32 {
        let current = self.rail5v_current(load5v_a);
        self.logic_voltage_v * current * (1.0 / self.efficiency - 1.0)
    }

    /// Total draw at the battery terminals: the 5 V branch plus the four 48 V
    /// XT30 outputs, watts.
    pub fn input_power_w(&self, load5v_a: f32, branches_a: [f32; 4]) -> f32 {
        let current = self.rail5v_current(load5v_a);
        let logic_input = self.logic_voltage_v * current / self.efficiency;
        let branch_input: f32 = branches_a.iter().map(|a| self.battery_voltage_v * a).sum();
        logic_input + branch_input
    }

    /// Total draw at the battery terminals, amps.
    pub fn input_current_a(&self, load5v_a: f32, branches_a: [f32; 4]) -> f32 {
        self.input_power_w(load5v_a, branches_a) / self.battery_voltage_v
    }

    /// Number of CAN segments hosted by the board.
    pub fn can_channels(&self) -> u8 {
        self.spec.can.as_ref().map_or(0, |can| can.channels)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loads_embedded_description() {
        let board = TriOne::load().expect("embedded tri_one.yaml must validate");
        assert_eq!(board.can_channels(), 4);
        let can = board.spec().can.as_ref().unwrap();
        assert_eq!(can.bitrate, 1_000_000);
        assert_eq!(can.master_id_offset, 16);
        assert_eq!(
            board
                .spec()
                .ports_of(crate::boards::PortKind::PowerOut)
                .count(),
            1
        );
    }

    #[test]
    fn clamps_logic_current_at_the_buck_limit() {
        let board = TriOne::load().unwrap();
        assert!((board.rail5v_current(20.0) - 8.0).abs() < 1e-6);
        assert!((board.rail5v_current(-1.0)).abs() < 1e-6);
        assert!((board.rail5v_current(4.0) - 4.0).abs() < 1e-6);
    }

    #[test]
    fn input_power_sums_logic_and_branches() {
        let board = TriOne::load().unwrap();
        let branches = [1.0, 0.5, 0.0, 2.0];
        let expected = 5.0 * 4.0 / 0.92 + 48.0 * 3.5;
        let actual = board.input_power_w(4.0, branches);
        assert!(
            (actual - expected).abs() < 1e-3,
            "expected {expected} W, got {actual} W"
        );
        assert!((board.converter_loss_w(4.0) - (expected - 20.0 - 48.0 * 3.5)).abs() < 1e-3);
        assert!((board.input_current_a(4.0, branches) - expected / 48.0).abs() < 1e-6);
    }

    #[test]
    fn loss_is_zero_without_load() {
        let board = TriOne::load().unwrap();
        assert!((board.converter_loss_w(0.0)).abs() < 1e-9);
    }
}
