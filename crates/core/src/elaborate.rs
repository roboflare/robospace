//! Flatten board modules and interconnects into one ngspice deck and one scene.

use crate::error::{Error, Result};
use crate::joints::JOINT_NAMES;
use crate::model::{Board, BoardKind, BoardSide, Feed, Link, LinkKind, PortKind, Winding};
use crate::protocol::{ModuleView, Scene, SceneWire, SlotView, SCHEMA_VERSION};

#[derive(Debug, Clone)]
pub struct Probe {
    pub id: String,
    pub spice: String,
    pub node: Option<String>,
    pub module: Option<String>,
    pub rail: Option<String>,
    pub wire: Option<String>,
}

#[derive(Debug, Clone)]
pub struct Elaborated {
    pub lines: Vec<String>,
    pub deck: String,
    pub probes: Vec<Probe>,
    pub scene: Scene,
    pub externals: Vec<String>,
}

pub fn elaborate(
    boards: &[Board],
    feeds: &[Feed],
    links: &[Link],
    windings: &[Winding],
) -> Result<Elaborated> {
    validate(boards, feeds, links, windings)?;

    let mut lines = vec![
        "robospace".into(),
        "* grounds of every module share node 0".into(),
    ];
    let mut probes = Vec::new();
    let mut externals = Vec::new();

    for board in boards {
        for rail in &board.rails {
            let node = node_name(&board.id, &rail.id);
            let live = rail_powered(board, &rail.id, feeds, links);
            if let Some(converter) = &rail.converter {
                let parent = rail.parent.as_deref().unwrap_or("");
                let source = format!("vreg_{}_{}", spice_id(&board.id), spice_id(&rail.id));
                let voltage = if live { rail.voltage_v } else { 0.0 };
                lines.push(format!("{source} {node} 0 DC {}", trim(voltage)));
                let parent_v = board
                    .rail(parent)
                    .map(|item| item.voltage_v)
                    .unwrap_or(rail.voltage_v);
                let load = downstream_power(board, rail.id.as_str(), boards, links)
                    + local_load_on(board, &rail.id);
                if live && load > 0.05 && parent_v > 0.0 && converter.efficiency > 0.0 {
                    let current = load / (converter.efficiency * parent_v);
                    let parent_node = node_name(&board.id, parent);
                    lines.push(format!(
                        "ibuck_{}_{} {parent_node} 0 DC {}",
                        spice_id(&board.id),
                        spice_id(&rail.id),
                        trim(current)
                    ));
                }
            } else if !live {
                lines.push(format!(
                    "voff_{}_{} {node} 0 DC 0",
                    spice_id(&board.id),
                    spice_id(&rail.id)
                ));
            }
            probes.push(Probe {
                id: node.clone(),
                spice: format!("v({node})"),
                node: Some(node),
                module: Some(board.id.clone()),
                rail: Some(rail.id.clone()),
                wire: None,
            });
        }
        if let Some(power) = load_power(board) {
            if power > 0.05 {
                if let Some(rail_id) = load_rail(board) {
                    let voltage = board
                        .rail(&rail_id)
                        .map(|rail| rail.voltage_v)
                        .unwrap_or(1.0);
                    let resistance = voltage * voltage / power;
                    lines.push(format!(
                        "rload_{} {} 0 {}",
                        spice_id(&board.id),
                        node_name(&board.id, &rail_id),
                        trim(resistance)
                    ));
                }
            }
        }
    }

    for feed in feeds {
        let board = find_board(boards, &feed.module)?;
        let port = board.port(&feed.port).expect("validated");
        let rail = port.rail.as_deref().unwrap_or("");
        let source = format!("vfeed_{}_{}", spice_id(&feed.module), spice_id(&feed.port));
        lines.push(format!(
            "{source} {} 0 DC {}",
            node_name(&feed.module, rail),
            trim(feed.voltage_v)
        ));
        lines.push(format!("* feed {} : {}", source, feed.source));
    }

    for link in links {
        if link.kind != LinkKind::Power {
            continue;
        }
        let from_board = find_board(boards, &link.from.module)?;
        let to_board = find_board(boards, &link.to.module)?;
        let from_rail = from_board
            .port(&link.from.port)
            .unwrap()
            .rail
            .clone()
            .unwrap();
        let to_rail = to_board.port(&link.to.port).unwrap().rail.clone().unwrap();
        let resistance = link.resistance_ohm.unwrap_or(0.02).max(1e-4);
        let mid = format!("nmid_{}", spice_id(&link.id));
        let sense = format!("vsense_{}", spice_id(&link.id));
        lines.push(format!(
            "rwire_{} {} {mid} {}",
            spice_id(&link.id),
            node_name(&link.from.module, &from_rail),
            trim(resistance)
        ));
        lines.push(format!(
            "{sense} {mid} {} DC 0",
            node_name(&link.to.module, &to_rail)
        ));
        probes.push(Probe {
            id: link.id.clone(),
            spice: format!("i({sense})"),
            node: None,
            module: None,
            rail: None,
            wire: Some(link.id.clone()),
        });
    }

    for winding in windings {
        let id = spice_id(&winding.joint);
        let a = format!("n{id}_a");
        let b = format!("n{id}_b");
        let c = format!("n{id}_c");
        let vcmd = format!("vcmd_{id}");
        let vbemf = format!("vbemf_{id}");
        lines.push(format!("{vcmd} {a} {b} DC 0 external"));
        lines.push(format!(
            "rwind_{id} {b} {c} {}",
            trim(winding.resistance_ohm)
        ));
        lines.push(format!(
            "lwind_{id} {c} n{id}_d {}",
            trim(winding.inductance_h.max(1e-9))
        ));
        lines.push(format!("{vbemf} n{id}_d 0 DC 0 external"));
        externals.push(vcmd);
        externals.push(vbemf.clone());
        probes.push(Probe {
            id: format!("i_{}", winding.joint),
            spice: format!("i({vbemf})"),
            node: None,
            module: None,
            rail: None,
            wire: None,
        });
    }

    lines.push(".end".into());
    let deck = lines.join("\n");
    let scene = build_scene(boards, links);
    Ok(Elaborated {
        lines,
        deck,
        probes,
        scene,
        externals,
    })
}

fn validate(boards: &[Board], feeds: &[Feed], links: &[Link], windings: &[Winding]) -> Result<()> {
    let mut ids = Vec::new();
    for board in boards {
        board.validate()?;
        if ids.contains(&board.id) {
            return Err(Error::Config(format!("duplicate board `{}`", board.id)));
        }
        ids.push(board.id.clone());
    }
    for feed in feeds {
        let board = find_board(boards, &feed.module)?;
        let port = board.port(&feed.port).ok_or_else(|| {
            Error::Config(format!(
                "feed references unknown port `{}.{}`",
                feed.module, feed.port
            ))
        })?;
        if port.rail.is_none() {
            return Err(Error::Config(format!(
                "feed `{}.{}` is not a power port",
                feed.module, feed.port
            )));
        }
        if feed.source.trim().is_empty() || !feed.voltage_v.is_finite() || feed.voltage_v < 0.0 {
            return Err(Error::Config(format!(
                "feed `{}.{}` needs a source and a finite voltage",
                feed.module, feed.port
            )));
        }
    }
    for link in links {
        let from = endpoint(boards, &link.from.module, &link.from.port)?;
        let to = endpoint(boards, &link.to.module, &link.to.port)?;
        match link.kind {
            LinkKind::Power => {
                if from.kind != PortKind::PowerOut || to.kind != PortKind::PowerIn {
                    return Err(Error::Config(format!(
                        "power link `{}` must connect power_out to power_in",
                        link.id
                    )));
                }
                if let (Some(left), Some(right)) = (from.voltage_v, to.voltage_v) {
                    let limit = 0.5_f64.max(0.05 * left.abs().max(right.abs()));
                    if (left - right).abs() > limit {
                        return Err(Error::Config(format!(
                            "power link `{}` voltage {:.3} V does not match {:.3} V",
                            link.id, left, right
                        )));
                    }
                }
                if let Some(resistance) = link.resistance_ohm {
                    if !resistance.is_finite() || resistance < 0.0 {
                        return Err(Error::Config(format!(
                            "power link `{}` resistance must be >= 0",
                            link.id
                        )));
                    }
                }
            }
            LinkKind::Data => {
                if from.kind != PortKind::Usb || to.kind != PortKind::Usb {
                    return Err(Error::Config(format!(
                        "data link `{}` must connect usb to usb",
                        link.id
                    )));
                }
            }
        }
    }
    for board in boards {
        for port in board
            .ports
            .iter()
            .filter(|port| port.kind == PortKind::PowerIn)
        {
            let fed = feeds
                .iter()
                .any(|feed| feed.module == board.id && feed.port == port.id);
            let linked = links
                .iter()
                .filter(|link| link.kind == LinkKind::Power)
                .filter(|link| link.to.module == board.id && link.to.port == port.id)
                .count();
            if fed && linked > 0 {
                return Err(Error::Config(format!(
                    "`{}.{}` is both ideal-fed and driven by a link",
                    board.id, port.id
                )));
            }
            if linked > 1 {
                return Err(Error::Config(format!(
                    "`{}.{}` is driven by more than one link",
                    board.id, port.id
                )));
            }
            if !fed && linked == 0 && !port.optional {
                return Err(Error::Config(format!(
                    "power input `{}.{}` is neither fed nor linked",
                    board.id, port.id
                )));
            }
        }
    }
    for winding in windings {
        if crate::joints::joint_index(&winding.joint).is_none() {
            return Err(Error::Config(format!(
                "winding joint `{}` is not a ROBOTO ORIGIN joint",
                winding.joint
            )));
        }
    }
    Ok(())
}

fn endpoint<'a>(boards: &'a [Board], module: &str, port: &str) -> Result<&'a crate::model::Port> {
    let board = find_board(boards, module)?;
    board
        .port(port)
        .ok_or_else(|| Error::Config(format!("link references unknown port `{module}.{port}`")))
}

fn find_board<'a>(boards: &'a [Board], id: &str) -> Result<&'a Board> {
    boards
        .iter()
        .find(|board| board.id == id)
        .ok_or_else(|| Error::Config(format!("unknown module `{id}`")))
}

fn downstream_power(board: &Board, rail: &str, boards: &[Board], links: &[Link]) -> f64 {
    let mut power = 0.0;
    for port in board
        .ports
        .iter()
        .filter(|port| port.kind == PortKind::PowerOut && port.rail.as_deref() == Some(rail))
    {
        for link in links.iter().filter(|link| {
            link.kind == LinkKind::Power
                && link.from.module == board.id
                && link.from.port == port.id
        }) {
            if let Some(downstream) = boards.iter().find(|item| item.id == link.to.module) {
                power += downstream.limits.power_idle_w.max(0.0);
            }
        }
    }
    power
}

fn local_load_on(board: &Board, rail: &str) -> f64 {
    if load_rail(board).as_deref() == Some(rail) {
        load_power(board).unwrap_or(0.0)
    } else {
        0.0
    }
}

fn load_power(board: &Board) -> Option<f64> {
    let power = board.limits.power_idle_w;
    (power > 0.0).then_some(power)
}

fn load_rail(board: &Board) -> Option<String> {
    match board.kind {
        BoardKind::PowerHub => board
            .rails
            .iter()
            .find(|rail| rail.parent.is_some())
            .map(|rail| rail.id.clone()),
        BoardKind::Battery => None,
        BoardKind::Compute => board
            .ports
            .iter()
            .find(|port| port.kind == PortKind::PowerIn)
            .and_then(|port| port.rail.clone()),
    }
}

fn build_scene(boards: &[Board], links: &[Link]) -> Scene {
    let mut cursor = 0.0_f32;
    let mut modules = Vec::new();
    let mut centers: Vec<(String, String, [f32; 2], [f32; 3])> = Vec::new();
    for (index, board) in boards.iter().enumerate() {
        let (outline_w, outline_h, thickness) = outline(board);
        let origin_mm = [cursor + outline_w / 2.0, outline_h / 2.0];
        let origin_m = [index as f32 * 0.28, 0.0, 0.0];
        let mut slots = Vec::new();
        if let Some(visual) = &board.visual {
            for slot in &visual.slots {
                let rel = [slot.x_mm as f32, slot.y_mm as f32];
                let point = [origin_mm[0] + rel[0], origin_mm[1] + rel[1]];
                let z_mm = if slot.side == BoardSide::Bottom {
                    0.0
                } else {
                    thickness
                };
                slots.push(SlotView {
                    port_id: slot.port_id.clone(),
                    label: slot.label.clone(),
                    x_mm: point[0],
                    y_mm: point[1],
                    z_mm,
                    size_mm: [slot.size_mm[0] as f32, slot.size_mm[1] as f32],
                    side: match slot.side {
                        BoardSide::Top => "top".into(),
                        BoardSide::Bottom => "bottom".into(),
                    },
                    in_step: slot.in_step,
                });
                centers.push((
                    board.id.clone(),
                    slot.port_id.clone(),
                    point,
                    slot_m(origin_m, rel, z_mm),
                ));
            }
        }
        modules.push(ModuleView {
            id: board.id.clone(),
            name: board.name.clone(),
            kind: board.kind.as_str().into(),
            origin_mm,
            origin_m,
            size_mm: [outline_w, outline_h, thickness],
            slots,
            model_url: None,
        });
        cursor += outline_w + 40.0;
    }

    let guest = boards
        .iter()
        .find(|board| board.guest.is_some())
        .map(|board| board.id.clone())
        .unwrap_or_else(|| "rdk_x5".into());
    let can_path = links
        .iter()
        .find(|link| link.kind == LinkKind::Data)
        .map(|link| link.from.module.clone())
        .unwrap_or(guest);

    let wires = links
        .iter()
        .map(|link| {
            let mut from = port_point(&centers, &link.from.module, &link.from.port);
            let mut to = port_point(&centers, &link.to.module, &link.to.port);
            // An on-board tap, such as the rear-switch hot side, has no slot of
            // its own. Keep the wire on the connector that does.
            if from.1 == [0.0, 0.0, 0.0] {
                from = to;
            }
            if to.1 == [0.0, 0.0, 0.0] {
                to = from;
            }
            SceneWire {
                id: link.id.clone(),
                kind: match link.kind {
                    LinkKind::Power => "power".into(),
                    LinkKind::Data => "data".into(),
                },
                label: link.id.clone(),
                from_mm: from.0,
                to_mm: to.0,
                from_m: from.1,
                to_m: to.1,
            }
        })
        .collect();

    Scene {
        schema: SCHEMA_VERSION,
        robot: "ROBOTO ORIGIN".into(),
        plant: "unopened".into(),
        can_path,
        mesh_status: "approximate".into(),
        board_models: "approximate".into(),
        modules,
        wires,
        joints: JOINT_NAMES.iter().map(|name| (*name).to_string()).collect(),
        meshes: Vec::new(),
    }
}

fn port_point(
    centers: &[(String, String, [f32; 2], [f32; 3])],
    module: &str,
    port: &str,
) -> ([f32; 2], [f32; 3]) {
    centers
        .iter()
        .find(|item| item.0 == module && item.1 == port)
        .map(|item| (item.2, item.3))
        .unwrap_or(([0.0, 0.0], [0.0, 0.0, 0.0]))
}

fn slot_m(origin: [f32; 3], rel_mm: [f32; 2], z_mm: f32) -> [f32; 3] {
    [
        origin[0] + rel_mm[0] / 1000.0,
        origin[1] + rel_mm[1] / 1000.0,
        origin[2] + z_mm / 1000.0,
    ]
}

/// A rail is off when it, or a parent rail, has an optional power input that
/// nothing has closed. The tri-in-one rear switch is that input.
fn rail_powered(board: &Board, rail_id: &str, feeds: &[Feed], links: &[Link]) -> bool {
    let mut id = rail_id.to_string();
    for _ in 0..8 {
        if !gate_closed(board, &id, feeds, links) {
            return false;
        }
        match board.rail(&id).and_then(|rail| rail.parent.clone()) {
            Some(parent) => id = parent,
            None => return true,
        }
    }
    true
}

fn gate_closed(board: &Board, rail_id: &str, feeds: &[Feed], links: &[Link]) -> bool {
    let gates: Vec<_> = board
        .ports
        .iter()
        .filter(|port| {
            port.optional && port.kind == PortKind::PowerIn && port.rail.as_deref() == Some(rail_id)
        })
        .collect();
    if gates.is_empty() {
        return true;
    }
    gates.iter().any(|port| {
        feeds
            .iter()
            .any(|feed| feed.module == board.id && feed.port == port.id)
            || links.iter().any(|link| {
                link.kind == LinkKind::Power
                    && link.to.module == board.id
                    && link.to.port == port.id
            })
    })
}

fn outline(board: &Board) -> (f32, f32, f32) {
    if let Some(visual) = &board.visual {
        (
            visual.outline_mm[0] as f32,
            visual.outline_mm[1] as f32,
            visual.thickness_mm as f32,
        )
    } else {
        (
            board.dimensions_mm[0] as f32,
            board.dimensions_mm[1] as f32,
            board.dimensions_mm[2] as f32,
        )
    }
}

pub fn node_name(module: &str, rail: &str) -> String {
    format!("{}_{}", spice_id(module), spice_id(rail))
}

fn spice_id(text: &str) -> String {
    text.chars()
        .map(|ch| {
            if ch.is_ascii_alphanumeric() {
                ch.to_ascii_lowercase()
            } else {
                '_'
            }
        })
        .collect()
}

fn trim(value: f64) -> String {
    format!("{value:.6}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{
        Board, BoardKind, Converter, Feed, Limits, Link, LinkEnd, LinkKind, Port, PortDirection,
        PortKind, Rail, Winding,
    };

    fn board(id: &str, kind: BoardKind, port_kind: PortKind) -> Board {
        Board {
            id: id.into(),
            name: id.into(),
            kind,
            dimensions_mm: [10.0, 8.0, 2.0],
            rails: vec![Rail {
                id: "rail".into(),
                voltage_v: 5.0,
                max_current_a: 2.0,
                parent: None,
                converter: None,
                source: "test".into(),
            }],
            ports: vec![Port {
                id: "port".into(),
                kind: port_kind,
                direction: PortDirection::Bidirectional,
                rail: Some("rail".into()),
                voltage_v: Some(5.0),
                max_current_a: 2.0,
                count: 1,
                optional: false,
                connector: "test".into(),
                source: "test".into(),
            }],
            limits: Limits {
                power_idle_w: 1.0,
                power_peak_w: 2.0,
                throttle_temp_c: None,
                shutdown_temp_c: None,
            },
            visual: None,
            guest: None,
            sources: vec!["test".into()],
            notes: Vec::new(),
        }
    }

    fn feed(module: &str, voltage: f64) -> Feed {
        Feed {
            module: module.into(),
            port: "port".into(),
            voltage_v: voltage,
            source: "test".into(),
        }
    }

    fn power_link(id: &str, from: &str, to: &str) -> Link {
        Link {
            id: id.into(),
            kind: LinkKind::Power,
            from: LinkEnd {
                module: from.into(),
                port: "port".into(),
            },
            to: LinkEnd {
                module: to.into(),
                port: "port".into(),
            },
            resistance_ohm: None,
        }
    }

    fn winding() -> Winding {
        Winding {
            joint: "left_knee_joint".into(),
            resistance_ohm: 0.5,
            inductance_h: 0.0,
            ke_v_s_per_rad: 0.1,
            kt_nm_per_a: 0.1,
            gear_ratio: 6.0,
            max_current_a: 10.0,
            kp_v: 1.0,
            source: "test".into(),
        }
    }

    #[test]
    fn validation_and_deck_cover_feeds_links_and_windings() {
        let input = board("in", BoardKind::Compute, PortKind::PowerIn);
        let output = board("out", BoardKind::Battery, PortKind::PowerOut);
        assert!(elaborate(&[input.clone(), input.clone()], &[], &[], &[]).is_err());
        assert!(elaborate(&[], &[feed("missing", 5.0)], &[], &[]).is_err());
        let mut unknown_port = feed("in", 5.0);
        unknown_port.port = "missing".into();
        assert!(elaborate(std::slice::from_ref(&input), &[unknown_port], &[], &[]).is_err());
        let mut usb = input.clone();
        usb.ports[0].kind = PortKind::Usb;
        usb.ports[0].rail = None;
        assert!(elaborate(&[usb.clone()], &[feed("in", 5.0)], &[], &[]).is_err());
        usb.ports[0].rail = Some("rail".into());
        let mut bad = feed("in", f64::NAN);
        assert!(elaborate(&[usb.clone()], &[bad.clone()], &[], &[]).is_err());
        bad.voltage_v = -1.0;
        assert!(elaborate(&[usb.clone()], &[bad.clone()], &[], &[]).is_err());
        bad.voltage_v = 5.0;
        bad.source.clear();
        assert!(elaborate(&[usb.clone()], &[bad], &[], &[]).is_err());

        let mut link = power_link("wire", "out", "in");
        let backwards = power_link("back", "in", "out");
        assert!(elaborate(&[input.clone(), output.clone()], &[], &[backwards], &[]).is_err());
        assert!(elaborate(
            &[input.clone(), usb.clone()],
            &[feed("in", 5.0)],
            &[link.clone()],
            &[]
        )
        .is_err());
        link.kind = LinkKind::Data;
        link.from.module = "in".into();
        link.to.module = "out".into();
        assert!(elaborate(&[input.clone(), output.clone()], &[], &[link.clone()], &[]).is_err());
        link.from.port = "missing".into();
        assert!(elaborate(&[input.clone(), output.clone()], &[], &[link], &[]).is_err());

        let mut blank = output.clone();
        blank.ports[0].voltage_v = None;
        let mut matched = power_link("wire", "out", "in");
        let _ = elaborate(&[blank, input.clone()], &[], &[matched.clone()], &[]);
        let _ = downstream_power(
            &output,
            "rail",
            &[],
            &[power_link("gone", "out", "missing")],
        );
        let mut high = output.clone();
        high.ports[0].voltage_v = Some(12.0);
        assert!(elaborate(&[high, input.clone()], &[], &[matched.clone()], &[]).is_err());
        matched.resistance_ohm = Some(-1.0);
        assert!(elaborate(
            &[output.clone(), input.clone()],
            &[],
            &[matched.clone()],
            &[]
        )
        .is_err());
        matched.resistance_ohm = None;
        let mut second = matched.clone();
        second.id = "other".into();
        assert!(elaborate(
            &[output.clone(), input.clone()],
            &[],
            &[matched.clone(), second],
            &[]
        )
        .is_err());

        let mut unknown = winding();
        unknown.joint = "nope".into();
        assert!(elaborate(
            std::slice::from_ref(&input),
            &[feed("in", 5.0)],
            &[],
            &[unknown]
        )
        .is_err());

        let close = board("near", BoardKind::Compute, PortKind::PowerIn);
        let mut source = output.clone();
        source.ports[0].voltage_v = Some(5.2);
        let mut near = close.clone();
        near.id = "near".into();
        near.ports[0].voltage_v = Some(5.0);
        let elaborated = elaborate(
            &[source, near],
            &[],
            &[power_link("close", "out", "near")],
            &[winding()],
        )
        .unwrap();
        assert!(elaborated.deck.contains("rwire_close"));
        assert!(elaborated.deck.contains("0.020000"));
        assert!(elaborated.deck.contains("vcmd_left_knee_joint"));
        assert!(elaborated.deck.contains("lwind_left_knee_joint"));
        assert_eq!(spice_id("A-B"), "a_b");
        assert_eq!(port_point(&[], "out", "port").0, [0.0, 0.0]);

        let mut hub = board("hub", BoardKind::PowerHub, PortKind::PowerOut);
        hub.rails[0].voltage_v = 0.0;
        hub.rails.push(Rail {
            id: "five".into(),
            voltage_v: 0.0,
            max_current_a: 1.0,
            parent: Some("rail".into()),
            converter: Some(Converter {
                efficiency: 0.9,
                max_current_a: 1.0,
            }),
            source: "test".into(),
        });
        hub.ports.push(Port {
            id: "five".into(),
            kind: PortKind::PowerOut,
            direction: PortDirection::Out,
            rail: Some("five".into()),
            voltage_v: Some(0.0),
            max_current_a: 1.0,
            count: 1,
            optional: false,
            connector: "test".into(),
            source: "test".into(),
        });
        let mut load = input.clone();
        load.limits.power_idle_w = 2.0;
        load.ports[0].voltage_v = Some(0.0);
        let mut link = power_link("buck", "hub", "in");
        link.from.port = "five".into();
        let quiet = elaborate(&[hub.clone(), load], &[], &[link], &[]).unwrap();
        assert!(!quiet.deck.contains("ibuck_"));

        hub.rails[1].voltage_v = 5.0;
        hub.ports[1].voltage_v = Some(5.0);
        hub.limits.power_idle_w = 0.0;
        let mut idle = input.clone();
        idle.limits.power_idle_w = 0.01;
        let deck = elaborate(&[hub, idle], &[feed("in", 5.0)], &[], &[]).unwrap();
        assert!(!deck.deck.contains("ibuck_"));

        let mut pack = output.clone();
        pack.limits.power_idle_w = 3.0;
        pack.ports[0].kind = PortKind::PowerIn;
        let packed = elaborate(&[pack], &[feed("out", 48.0)], &[], &[]).unwrap();
        assert!(!packed.deck.contains("rload_"));
    }
}
