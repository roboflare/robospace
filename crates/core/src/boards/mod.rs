//! Board topologies for the RPO hardware chain.
//!
//! Two boards are modelled: the RDK X5 main controller and the tri-in-one
//! power/CAN board. Both are described by embedded YAML so the same numbers
//! drive the power model, the web panel and `doctor`.

pub mod model;
pub mod rdk_x5;
pub mod tri_one;

pub use model::{
    BoardKind, BoardSpec, CanBus, Converter, Limits, Port, PortDirection, PortKind, Rail,
};
pub use rdk_x5::RdkX5;
pub use tri_one::TriOne;

/// RDK X5 description, see [`model`] for the field semantics.
pub const RDK_X5_YAML: &str = include_str!("rdk_x5.yaml");
/// Tri-in-one board description.
pub const TRI_ONE_YAML: &str = include_str!("tri_one.yaml");

/// Both boards, parsed and validated.
pub fn builtin() -> crate::Result<Vec<BoardSpec>> {
    let boards = vec![
        BoardSpec::from_yaml_str(RDK_X5_YAML)?,
        BoardSpec::from_yaml_str(TRI_ONE_YAML)?,
    ];
    for board in &boards {
        board.validate()?;
    }
    Ok(boards)
}

/// Human readable topology dump used by `robospace boards`.
pub fn summary(boards: &[BoardSpec]) -> String {
    let mut out = String::new();
    for board in boards {
        out.push_str(&format!(
            "{}  {}  [{}]\n",
            board.id,
            board.name,
            board.kind.as_str()
        ));

        let rails: Vec<String> = board
            .rails
            .iter()
            .map(|rail| {
                let parent = rail
                    .parent
                    .as_ref()
                    .map(|parent| format!(" <- {parent}"))
                    .unwrap_or_default();
                format!(
                    "{} {:.2}V/{:.1}A{parent}",
                    rail.id, rail.voltage_v, rail.max_current_a
                )
            })
            .collect();
        out.push_str(&format!("  rails: {}\n", rails.join(", ")));

        let ports: Vec<String> = board
            .ports
            .iter()
            .map(|port| {
                format!(
                    "{}({}, {:.1}A) x{}",
                    port.id,
                    port.kind.as_str(),
                    port.max_current_a,
                    port.count
                )
            })
            .collect();
        out.push_str(&format!("  ports: {}\n", ports.join(", ")));

        match &board.can {
            Some(can) => out.push_str(&format!(
                "  can:   {} ch @ {} bps, {}, master id +{}\n",
                can.channels, can.bitrate, can.protocol, can.master_id_offset
            )),
            None => out.push_str("  can:   none\n"),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn both_embedded_boards_validate() {
        let boards = builtin().expect("embedded board descriptions must validate");
        assert_eq!(boards.len(), 2);
        assert_eq!(boards[0].id, RdkX5::ID);
        assert_eq!(boards[1].id, TriOne::ID);
    }

    #[test]
    fn tri_one_matches_the_documented_hardware() {
        let board = TriOne::load().unwrap();
        let spec = board.spec();
        assert_eq!(board.can_channels(), 4);
        assert_eq!(spec.port("xt60_in").unwrap().connector, "XT60");
        assert_eq!(spec.port("xt30_out").unwrap().count, 4);
        assert_eq!(spec.port("fan").unwrap().connector, "GH1.25 5 V");
        assert!((spec.rail("bat48").unwrap().voltage_v - 48.0).abs() < 1e-6);
        assert!((spec.rail("rail5v").unwrap().max_current_a - 8.0).abs() < 1e-6);
    }

    #[test]
    fn summary_mentions_can_and_rails() {
        let text = summary(&builtin().unwrap());
        assert!(text.contains("rdk_x5"));
        assert!(text.contains("tri_one"));
        assert!(text.contains("4 ch @ 1000000 bps"));
        assert!(text.contains("rail5v"));
    }
}
