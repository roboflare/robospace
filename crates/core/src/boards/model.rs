//! Declarative board topology.
//!
//! The two boards that matter for RPO are described as data in
//! [`super::RDK_X5_YAML`] and [`super::TRI_ONE_YAML`], every value annotated
//! with where it came from. Keeping the topology declarative means the power
//! model, the 2D web panel and `doctor` all read the same numbers instead of
//! each hardcoding a different guess.

use std::collections::HashSet;

use serde::{Deserialize, Serialize};

use crate::{Error, Result};

/// What kind of board this is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BoardKind {
    /// Runs ROS and the policy (RDK X5).
    Compute,
    /// Distributes power and hosts the CAN transceivers (tri-in-one board).
    PowerHub,
    /// Energy storage.
    Battery,
    /// IMU and similar peripherals.
    Sensor,
}

impl BoardKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            BoardKind::Compute => "compute",
            BoardKind::PowerHub => "power_hub",
            BoardKind::Battery => "battery",
            BoardKind::Sensor => "sensor",
        }
    }
}

/// What a connector carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PortKind {
    /// Power enters the board here.
    PowerIn,
    /// Power leaves the board here.
    PowerOut,
    Can,
    Ethernet,
    Usb,
    Serial,
    Fan,
    Debug,
}

impl PortKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            PortKind::PowerIn => "power_in",
            PortKind::PowerOut => "power_out",
            PortKind::Can => "can",
            PortKind::Ethernet => "ethernet",
            PortKind::Usb => "usb",
            PortKind::Serial => "serial",
            PortKind::Fan => "fan",
            PortKind::Debug => "debug",
        }
    }
}

/// Current flow of a port, used to sanity check [`PortKind`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PortDirection {
    In,
    Out,
    Bidirectional,
}

/// A voltage domain on the board.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rail {
    pub id: String,
    pub voltage_v: f32,
    pub max_current_a: f32,
    /// Rail this one is derived from; absent for the board's input rail.
    #[serde(default)]
    pub parent: Option<String>,
    /// Converter feeding this rail from its parent.
    #[serde(default)]
    pub converter: Option<Converter>,
    /// Where the numbers come from.
    #[serde(default)]
    pub source: String,
}

/// A DC/DC converter between two rails.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Converter {
    /// `0..=1`; `0.92` means 8% is lost as heat.
    pub efficiency: f32,
    /// Output current limit of the converter.
    pub max_current_a: f32,
}

/// A physical connector on the board.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Port {
    pub id: String,
    pub kind: PortKind,
    pub direction: PortDirection,
    /// Rail this port is attached to.
    pub rail: String,
    pub max_current_a: f32,
    /// Number of identical connectors, e.g. four XT30 outputs.
    #[serde(default = "one")]
    pub count: u8,
    #[serde(default)]
    pub connector: String,
    #[serde(default)]
    pub source: String,
}

/// Thermal and power envelope of the board.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Limits {
    /// Dissipation with the SoC idle, W.
    #[serde(default)]
    pub power_idle_w: f32,
    /// Dissipation at full load, W.
    #[serde(default)]
    pub power_peak_w: f32,
    /// Clock throttling starts here, °C.
    #[serde(default)]
    pub throttle_temp_c: f32,
    /// Emergency shutdown here, °C.
    #[serde(default)]
    pub shutdown_temp_c: f32,
    /// Lumped thermal resistance to ambient, K/W.
    #[serde(default)]
    pub thermal_resistance_c_per_w: f32,
    /// Lumped thermal capacity, J/K.
    #[serde(default)]
    pub thermal_capacity_j_per_k: f32,
}

/// CAN segment hosted by the board.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CanBus {
    pub channels: u8,
    pub bitrate: u32,
    /// Motor protocol spoken on the bus (`DM`).
    #[serde(default)]
    pub protocol: String,
    /// Feedback id offset (`16` on RPO).
    #[serde(default)]
    pub master_id_offset: u16,
}

/// One board, as data.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoardSpec {
    pub id: String,
    pub name: String,
    pub kind: BoardKind,
    /// `[x, y, z]` in millimetres.
    #[serde(default)]
    pub dimensions_mm: [f32; 3],
    #[serde(default)]
    pub rails: Vec<Rail>,
    #[serde(default)]
    pub ports: Vec<Port>,
    #[serde(default)]
    pub limits: Limits,
    #[serde(default)]
    pub can: Option<CanBus>,
    /// Documents the numbers come from.
    #[serde(default)]
    pub sources: Vec<String>,
    /// Free-form caveats, e.g. which figures are budget estimates.
    #[serde(default)]
    pub notes: Vec<String>,
}

impl BoardSpec {
    pub fn from_yaml_str(text: &str) -> Result<Self> {
        let spec: Self = serde_yaml_ng::from_str(text)?;
        spec.validate()?;
        Ok(spec)
    }

    pub fn rail(&self, id: &str) -> Option<&Rail> {
        self.rails.iter().find(|rail| rail.id == id)
    }

    pub fn port(&self, id: &str) -> Option<&Port> {
        self.ports.iter().find(|port| port.id == id)
    }

    /// Ports of a given kind.
    pub fn ports_of(&self, kind: PortKind) -> impl Iterator<Item = &Port> {
        self.ports.iter().filter(move |port| port.kind == kind)
    }

    /// Total current the board may draw on `rail_id` through its outputs.
    pub fn rail_load_a(&self, rail_id: &str) -> f32 {
        self.ports
            .iter()
            .filter(|port| port.rail == rail_id && port.kind == PortKind::PowerOut)
            .map(|port| port.max_current_a * f32::from(port.count))
            .sum()
    }

    /// Structural and budget checks.
    ///
    /// These catch the mistakes that otherwise only show up as a wrong number
    /// in the 2D panel: dangling rails, a converter that feeds a higher
    /// voltage, output connectors that exceed their rail, parent cycles.
    pub fn validate(&self) -> Result<()> {
        if self.id.trim().is_empty() {
            return Err(Error::Board("board id must not be empty".into()));
        }
        if !self
            .id
            .chars()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_')
        {
            return Err(Error::Board(format!(
                "board id `{}` must be lower_snake_case",
                self.id
            )));
        }
        if self.name.trim().is_empty() {
            return Err(Error::Board(format!("board `{}` has no name", self.id)));
        }
        if self.rails.is_empty() {
            return Err(Error::Board(format!("board `{}` has no rails", self.id)));
        }

        let mut rail_ids = HashSet::new();
        for rail in &self.rails {
            if !rail_ids.insert(rail.id.as_str()) {
                return Err(Error::Board(format!(
                    "board `{}` declares rail `{}` twice",
                    self.id, rail.id
                )));
            }
            if !rail.voltage_v.is_finite() || rail.voltage_v <= 0.0 {
                return Err(Error::Board(format!(
                    "rail `{}` has an invalid voltage",
                    rail.id
                )));
            }
            if !rail.max_current_a.is_finite() || rail.max_current_a <= 0.0 {
                return Err(Error::Board(format!(
                    "rail `{}` has an invalid current limit",
                    rail.id
                )));
            }
        }

        for rail in &self.rails {
            if let Some(parent_id) = &rail.parent {
                let parent = self.rail(parent_id).ok_or_else(|| {
                    Error::Board(format!(
                        "rail `{}` refers to unknown parent `{parent_id}`",
                        rail.id
                    ))
                })?;
                if parent.voltage_v < rail.voltage_v {
                    return Err(Error::Board(format!(
                        "rail `{}` ({} V) is fed by a lower voltage parent `{}` ({} V)",
                        rail.id, rail.voltage_v, parent.id, parent.voltage_v
                    )));
                }
                if (parent.voltage_v - rail.voltage_v).abs() > f32::EPSILON
                    && rail.converter.is_none()
                {
                    return Err(Error::Board(format!(
                        "rail `{}` changes voltage from {} V to {} V without a converter",
                        rail.id, parent.voltage_v, rail.voltage_v
                    )));
                }
            }
            if let Some(converter) = &rail.converter {
                if rail.parent.is_none() {
                    return Err(Error::Board(format!(
                        "rail `{}` has a converter but no parent rail",
                        rail.id
                    )));
                }
                if !(converter.efficiency > 0.0 && converter.efficiency <= 1.0) {
                    return Err(Error::Board(format!(
                        "rail `{}` has an efficiency outside 0..=1",
                        rail.id
                    )));
                }
                if converter.max_current_a > rail.max_current_a + 1e-3 {
                    return Err(Error::Board(format!(
                        "rail `{}` allows {} A but its converter is limited to {} A",
                        rail.id, rail.max_current_a, converter.max_current_a
                    )));
                }
            }
        }
        self.check_cycles()?;

        let mut port_ids = HashSet::new();
        for port in &self.ports {
            if !port_ids.insert(port.id.as_str()) {
                return Err(Error::Board(format!(
                    "board `{}` declares port `{}` twice",
                    self.id, port.id
                )));
            }
            if port.count == 0 {
                return Err(Error::Board(format!(
                    "port `{}` declares zero connectors",
                    port.id
                )));
            }
            if !port.max_current_a.is_finite() || port.max_current_a < 0.0 {
                return Err(Error::Board(format!(
                    "port `{}` has an invalid current rating",
                    port.id
                )));
            }
            let rail = self.rail(&port.rail).ok_or_else(|| {
                Error::Board(format!(
                    "port `{}` refers to unknown rail `{}`",
                    port.id, port.rail
                ))
            })?;
            if port.max_current_a > rail.max_current_a + 1e-3 {
                return Err(Error::Board(format!(
                    "port `{}` allows {} A on rail `{}` which only supplies {} A",
                    port.id, port.max_current_a, rail.id, rail.max_current_a
                )));
            }
            let consistent = match port.kind {
                PortKind::PowerIn => port.direction == PortDirection::In,
                PortKind::PowerOut => port.direction == PortDirection::Out,
                _ => true,
            };
            if !consistent {
                return Err(Error::Board(format!(
                    "port `{}` is a {} but is marked {:?}",
                    port.id,
                    port.kind.as_str(),
                    port.direction
                )));
            }
        }

        for rail in &self.rails {
            let load = self.rail_load_a(&rail.id);
            if load > rail.max_current_a + 1e-3 {
                return Err(Error::Board(format!(
                    "rail `{}` supplies {:.1} A but its outputs draw {:.1} A",
                    rail.id, rail.max_current_a, load
                )));
            }
        }

        let needs_power = matches!(self.kind, BoardKind::Compute | BoardKind::PowerHub);
        if needs_power && self.ports_of(PortKind::PowerIn).next().is_none() {
            return Err(Error::Board(format!(
                "board `{}` has no power input",
                self.id
            )));
        }
        if let Some(can) = &self.can {
            if can.channels == 0 {
                return Err(Error::Board(format!(
                    "board `{}` declares a CAN bus with zero channels",
                    self.id
                )));
            }
            if can.bitrate == 0 {
                return Err(Error::Board(format!(
                    "board `{}` declares a CAN bus with zero bitrate",
                    self.id
                )));
            }
            if self.ports_of(PortKind::Can).next().is_none() {
                return Err(Error::Board(format!(
                    "board `{}` declares CAN but has no CAN ports",
                    self.id
                )));
            }
        }
        Ok(())
    }

    fn check_cycles(&self) -> Result<()> {
        for rail in &self.rails {
            let mut seen = HashSet::new();
            let mut current = rail;
            while let Some(parent_id) = &current.parent {
                if !seen.insert(current.id.as_str()) {
                    return Err(Error::Board(format!(
                        "rail `{}` is part of a parent cycle",
                        rail.id
                    )));
                }
                current = self.rail(parent_id).ok_or_else(|| {
                    Error::Board(format!(
                        "rail `{}` refers to unknown parent `{parent_id}`",
                        rail.id
                    ))
                })?;
            }
        }
        Ok(())
    }
}

fn one() -> u8 {
    1
}

#[cfg(test)]
mod tests {
    use super::*;

    const MINIMAL: &str = r#"
id: demo
name: "Demo board"
kind: compute
rails:
  - id: vin
    voltage_v: 5.0
    max_current_a: 8.0
    source: "test"
  - id: vcore
    voltage_v: 0.9
    max_current_a: 20.0
    parent: vin
    converter: { efficiency: 0.9, max_current_a: 20.0 }
ports:
  - id: usbc
    kind: power_in
    direction: in
    rail: vin
    max_current_a: 8.0
  - id: usb_out
    kind: usb
    direction: out
    rail: vin
    max_current_a: 1.0
    count: 2
limits:
  power_idle_w: 1.0
  power_peak_w: 5.0
"#;

    #[test]
    fn accepts_minimal_board() {
        let spec = BoardSpec::from_yaml_str(MINIMAL).unwrap();
        assert_eq!(spec.rail_load_a("vin"), 0.0);
        assert_eq!(spec.ports_of(PortKind::Usb).count(), 1);
    }

    #[test]
    fn rejects_dangling_rail_reference() {
        let yaml = MINIMAL.replace(
            "rail: vin\n    max_current_a: 1.0",
            "rail: nope\n    max_current_a: 1.0",
        );
        let error = BoardSpec::from_yaml_str(&yaml).unwrap_err().to_string();
        assert!(error.contains("unknown rail"), "unexpected error: {error}");
    }

    #[test]
    fn rejects_voltage_jump_without_converter() {
        let yaml = MINIMAL.replace(
            "    parent: vin\n    converter: { efficiency: 0.9, max_current_a: 20.0 }\n",
            "    parent: vin\n",
        );
        let error = BoardSpec::from_yaml_str(&yaml).unwrap_err().to_string();
        assert!(
            error.contains("without a converter"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn rejects_output_current_over_rail_budget() {
        let yaml = MINIMAL.replace(
            "    kind: usb\n    direction: out\n    rail: vin\n    max_current_a: 1.0\n    count: 2",
            "    kind: power_out\n    direction: out\n    rail: vin\n    max_current_a: 6.0\n    count: 2",
        );
        let error = BoardSpec::from_yaml_str(&yaml).unwrap_err().to_string();
        assert!(error.contains("outputs draw"), "unexpected error: {error}");
    }

    #[test]
    fn rejects_parent_cycle() {
        let yaml = r#"
id: loop
name: "Loop board"
kind: power_hub
rails:
  - id: a
    voltage_v: 5.0
    max_current_a: 8.0
    parent: b
  - id: b
    voltage_v: 5.0
    max_current_a: 8.0
    parent: a
ports:
  - id: usbc
    kind: power_in
    direction: in
    rail: a
    max_current_a: 8.0
"#;
        let error = BoardSpec::from_yaml_str(yaml).unwrap_err().to_string();
        assert!(error.contains("cycle"), "unexpected error: {error}");
    }

    #[test]
    fn rejects_inconsistent_power_port_direction() {
        let yaml = MINIMAL.replace(
            "kind: power_in\n    direction: in",
            "kind: power_in\n    direction: out",
        );
        let error = BoardSpec::from_yaml_str(&yaml).unwrap_err().to_string();
        assert!(error.contains("power_in"), "unexpected error: {error}");
    }
}
