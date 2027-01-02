//! Flatten board modules and interconnects into one ngspice deck and one scene.

use crate::error::{Error, Result};
use crate::joints::JOINT_NAMES;
use crate::model::{
    can_path, Board, BoardKind, BoardSide, Feed, Link, LinkKind, PortKind, Winding,
};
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
        let fed = feeds
            .iter()
            .filter(|other| other.module == feed.module && other.port == feed.port)
            .count();
        if fed > 1 {
            return Err(Error::Config(format!(
                "port `{}.{}` is fed more than once",
                feed.module, feed.port
            )));
        }
        if port.kind == PortKind::PowerOut {
            let rail_id = port.rail.as_deref().unwrap_or("");
            let driven = board.rails.iter().any(|rail| {
                rail.id == rail_id && (rail.converter.is_some() || rail.parent.is_some())
            });
            if driven {
                return Err(Error::Config(format!(
                    "feed `{}.{}` cannot drive converter rail `{rail_id}`",
                    feed.module, feed.port
                )));
            }
            let rail_has_input = board.ports.iter().any(|other| {
                other.kind == PortKind::PowerIn && other.rail.as_deref() == Some(rail_id)
            });
            if rail_has_input {
                return Err(Error::Config(format!(
                    "feed `{}.{}` cannot drive a rail that already has a power input",
                    feed.module, feed.port
                )));
            }
        }
    }
    let mut link_ids = Vec::new();
    for link in links {
        if link.id.trim().is_empty() {
            return Err(Error::Config("link id must be non-empty".into()));
        }
        if link_ids.contains(&link.id) {
            return Err(Error::Config(format!("duplicate link `{}`", link.id)));
        }
        link_ids.push(link.id.clone());
        if link.source.trim().is_empty() {
            return Err(Error::Config(format!(
                "link `{}` is missing source",
                link.id
            )));
        }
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
                .filter(|feed| feed.module == board.id && feed.port == port.id)
                .count();
            let linked = links
                .iter()
                .filter(|link| link.kind == LinkKind::Power)
                .filter(|link| link.to.module == board.id && link.to.port == port.id)
                .count();
            if fed > 0 && linked > 0 {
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
            if fed == 0 && linked == 0 && !port.optional {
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
                    rail: board.port(&slot.port_id).and_then(|port| port.rail.clone()),
                    label_x_mm: point[0],
                    label_y_mm: point[1],
                    label_anchor: "middle".into(),
                    label_lines: vec![slot.label.clone()],
                    label_step_mm: -2.6,
                    layout_suffix: String::new(),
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
    for module in &mut modules {
        place_slot_labels(module);
    }

    let can_path = can_path(boards, links);

    let mut wires: Vec<SceneWire> = links
        .iter()
        .enumerate()
        .map(|(lane, link)| {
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
            let path_mm = route_wire(
                from.0,
                to.0,
                module_rect_mm(&modules, &link.from.module),
                module_rect_mm(&modules, &link.to.module),
                &modules.iter().map(module_box_mm).collect::<Vec<_>>(),
                Lane {
                    clearance: 10.0,
                    index: lane,
                    step: 5.0,
                },
            );
            let path_xy_m = route_wire(
                [from.1[0], from.1[1]],
                [to.1[0], to.1[1]],
                module_rect_m(&modules, &link.from.module),
                module_rect_m(&modules, &link.to.module),
                &modules.iter().map(module_box_m).collect::<Vec<_>>(),
                Lane {
                    clearance: 0.010,
                    index: lane,
                    step: 0.005,
                },
            );
            let lift = from.1[2].max(to.1[2]);
            let path_m = path_xy_m
                .iter()
                .enumerate()
                .map(|(index, point)| {
                    let z = if index == 0 {
                        from.1[2]
                    } else if index + 1 == path_xy_m.len() {
                        to.1[2]
                    } else {
                        lift
                    };
                    [point[0], point[1], z]
                })
                .collect();
            let (label_at, label_anchor) = wire_label_pose(&path_mm, &modules);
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
                path_mm,
                path_m,
                label_x_mm: label_at[0],
                label_y_mm: label_at[1],
                label_anchor,
            }
        })
        .collect();
    reserve_imu_usb_labels(boards, &mut modules);
    reserve_camera_usb_labels(boards, &mut modules);
    clear_outer_wires_of_usb_labels(&modules, &mut wires);
    layout_scene_labels(&mut modules, &mut wires);
    align_can_row_labels(&mut modules);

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
        motors: Vec::new(),
        meshes: Vec::new(),
    }
}

#[derive(Clone, Copy)]
struct BoardRect {
    left: f32,
    right: f32,
    bottom: f32,
    top: f32,
}

fn module_box_mm(module: &ModuleView) -> BoardRect {
    BoardRect {
        left: module.origin_mm[0] - module.size_mm[0] / 2.0,
        right: module.origin_mm[0] + module.size_mm[0] / 2.0,
        bottom: module.origin_mm[1] - module.size_mm[1] / 2.0,
        top: module.origin_mm[1] + module.size_mm[1] / 2.0,
    }
}

fn module_box_m(module: &ModuleView) -> BoardRect {
    BoardRect {
        left: module.origin_m[0] - module.size_mm[0] / 2000.0,
        right: module.origin_m[0] + module.size_mm[0] / 2000.0,
        bottom: module.origin_m[1] - module.size_mm[1] / 2000.0,
        top: module.origin_m[1] + module.size_mm[1] / 2000.0,
    }
}

fn module_rect_mm(modules: &[ModuleView], id: &str) -> Option<BoardRect> {
    modules
        .iter()
        .find(|module| module.id == id)
        .map(module_box_mm)
}

fn module_rect_m(modules: &[ModuleView], id: &str) -> Option<BoardRect> {
    modules
        .iter()
        .find(|module| module.id == id)
        .map(module_box_m)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Edge {
    Left,
    Right,
    Bottom,
    Top,
}

fn nearest_edge(point: [f32; 2], rect: BoardRect) -> Edge {
    let dist = [
        (Edge::Left, (point[0] - rect.left).abs()),
        (Edge::Right, (rect.right - point[0]).abs()),
        (Edge::Bottom, (point[1] - rect.bottom).abs()),
        (Edge::Top, (rect.top - point[1]).abs()),
    ];
    dist.into_iter()
        .min_by(|left, right| left.1.total_cmp(&right.1))
        .map(|item| item.0)
        .unwrap_or(Edge::Top)
}

fn exit_point(point: [f32; 2], rect: BoardRect, clearance: f32) -> ([f32; 2], Edge) {
    let edge = nearest_edge(point, rect);
    let exited = match edge {
        Edge::Left => [rect.left - clearance, point[1]],
        Edge::Right => [rect.right + clearance, point[1]],
        Edge::Bottom => [point[0], rect.bottom - clearance],
        Edge::Top => [point[0], rect.top + clearance],
    };
    (exited, edge)
}

fn nearly(left: f32, right: f32) -> bool {
    (left - right).abs() <= 1e-4
}

fn push_point(path: &mut Vec<[f32; 2]>, point: [f32; 2]) {
    if path
        .last()
        .is_some_and(|prev| nearly(prev[0], point[0]) && nearly(prev[1], point[1]))
    {
        return;
    }
    path.push(point);
}

struct Lane {
    clearance: f32,
    index: usize,
    step: f32,
}

fn route_wire(
    from: [f32; 2],
    to: [f32; 2],
    from_board: Option<BoardRect>,
    to_board: Option<BoardRect>,
    boards: &[BoardRect],
    lane: Lane,
) -> Vec<[f32; 2]> {
    let clearance = lane.clearance;
    let lane_step = lane.step;
    let lane = lane.index;
    if nearly(from[0], to[0]) && nearly(from[1], to[1]) {
        return vec![from, to];
    }
    if boards.is_empty() {
        return vec![from, to];
    }
    let lane_off = lane as f32 * lane_step;
    let (start, start_edge) = match from_board {
        Some(rect) => exit_point(from, rect, clearance),
        None => (from, Edge::Top),
    };
    let (end, end_edge) = match to_board {
        Some(rect) => exit_point(to, rect, clearance),
        None => (to, Edge::Top),
    };
    let left = boards
        .iter()
        .map(|board| board.left)
        .fold(f32::INFINITY, f32::min)
        - clearance
        - lane_off;
    let right = boards
        .iter()
        .map(|board| board.right)
        .fold(f32::NEG_INFINITY, f32::max)
        + clearance
        + lane_off;
    let bottom = boards
        .iter()
        .map(|board| board.bottom)
        .fold(f32::INFINITY, f32::min)
        - clearance
        - lane_off;
    let top = boards
        .iter()
        .map(|board| board.top)
        .fold(f32::NEG_INFINITY, f32::max)
        + clearance
        + lane_off;
    let mut ordered = boards.to_vec();
    ordered.sort_by(|a, b| a.left.total_cmp(&b.left));
    let mut verticals = vec![left, right];
    for pair in ordered.windows(2) {
        let gap = pair[1].left - pair[0].right;
        let mid = (pair[0].right + pair[1].left) / 2.0;
        let shift = (lane as f32 - 1.0) * (lane_step * 0.45);
        let limit = (gap / 2.0 - clearance * 0.25).max(0.0);
        verticals.push(mid + shift.clamp(-limit, limit));
    }

    let start_ring = escape(start, start_edge, top, bottom, &verticals);
    let end_ring = escape(end, end_edge, top, bottom, &verticals);

    let mut path = Vec::new();
    push_point(&mut path, from);
    push_point(&mut path, start);
    for point in start_ring {
        push_point(&mut path, point);
    }
    for point in connect_ring(
        *path.last().unwrap_or(&start),
        *end_ring.last().unwrap_or(&end),
        top,
        bottom,
        left,
        right,
        &verticals,
    ) {
        push_point(&mut path, point);
    }
    for point in end_ring.into_iter().rev() {
        push_point(&mut path, point);
    }
    push_point(&mut path, end);
    push_point(&mut path, to);
    path
}

fn escape(point: [f32; 2], edge: Edge, top: f32, bottom: f32, verticals: &[f32]) -> Vec<[f32; 2]> {
    match edge {
        Edge::Top => vec![[point[0], top]],
        Edge::Bottom => vec![[point[0], bottom]],
        Edge::Left | Edge::Right => {
            let channel = verticals
                .iter()
                .copied()
                .min_by(|a, b| (a - point[0]).abs().total_cmp(&(b - point[0]).abs()))
                .unwrap_or(point[0]);
            vec![[channel, point[1]]]
        }
    }
}

fn connect_ring(
    from: [f32; 2],
    to: [f32; 2],
    top: f32,
    bottom: f32,
    left: f32,
    right: f32,
    verticals: &[f32],
) -> Vec<[f32; 2]> {
    if nearly(from[0], to[0]) && nearly(from[1], to[1]) {
        return vec![from];
    }
    if nearly(from[0], to[0]) || nearly(from[1], to[1]) {
        return vec![from, to];
    }
    let from_top = nearly(from[1], top);
    let from_bottom = nearly(from[1], bottom);
    let to_top = nearly(to[1], top);
    let to_bottom = nearly(to[1], bottom);
    if (from_top && to_bottom) || (from_bottom && to_top) {
        let channel = nearest_channel((from[0] + to[0]) / 2.0, verticals, left, right);
        return vec![from, [channel, from[1]], [channel, to[1]], to];
    }
    if from_top || from_bottom {
        let side = if (to[0] - left).abs() < (to[0] - right).abs() {
            left
        } else {
            right
        };
        return vec![from, [side, from[1]], [side, to[1]], to];
    }
    if to_top || to_bottom {
        let side = if (from[0] - left).abs() < (from[0] - right).abs() {
            left
        } else {
            right
        };
        return vec![from, [from[0], from[1]], [side, from[1]], [side, to[1]], to];
    }
    let rail = if (from[1] + to[1]) / 2.0 >= (top + bottom) / 2.0 {
        top
    } else {
        bottom
    };
    vec![from, [from[0], rail], [to[0], rail], to]
}

fn nearest_channel(target: f32, verticals: &[f32], left: f32, right: f32) -> f32 {
    verticals
        .iter()
        .copied()
        .chain([left, right])
        .min_by(|a, b| (a - target).abs().total_cmp(&(b - target).abs()))
        .unwrap_or(target)
}

fn slot_edge(slot: &SlotView, rect: BoardRect) -> Edge {
    nearest_edge([slot.x_mm, slot.y_mm], rect)
}

fn wrap_label_two_lines(label: &str) -> Vec<String> {
    let words: Vec<&str> = label.split_whitespace().collect();
    if words.len() < 2 {
        return vec![label.to_string()];
    }
    let mut best = 1;
    let mut best_delta = usize::MAX;
    for split in 1..words.len() {
        let left = words[..split].join(" ").len();
        let right = words[split..].join(" ").len();
        let delta = left.abs_diff(right);
        if delta < best_delta {
            best = split;
            best_delta = delta;
        }
    }
    vec![
        format!("{} ", words[..best].join(" ")),
        words[best..].join(" "),
    ]
}

const LABEL_GAP_MM: f32 = 2.2;
const LABEL_ROW_MM: f32 = 3.6;
const TEXT_ASCENT_MM: f32 = 2.8;
const TEXT_DESCENT_MM: f32 = 0.8;

fn connector_box(slot: &SlotView) -> (f32, f32, f32, f32) {
    (
        slot.x_mm - slot.size_mm[0] / 2.0,
        slot.x_mm + slot.size_mm[0] / 2.0,
        slot.y_mm - slot.size_mm[1] / 2.0,
        slot.y_mm + slot.size_mm[1] / 2.0,
    )
}

fn slot_label_edge(slot: &SlotView, rect: BoardRect) -> Edge {
    if slot.side == "bottom" {
        Edge::Bottom
    } else {
        slot_edge(slot, rect)
    }
}

fn opposite_edge(edge: Edge) -> Edge {
    match edge {
        Edge::Left => Edge::Right,
        Edge::Right => Edge::Left,
        Edge::Bottom => Edge::Top,
        Edge::Top => Edge::Bottom,
    }
}

fn label_side_order(slot: &SlotView, module: &ModuleView, primary: Edge) -> [Edge; 4] {
    let inward_x = if slot.x_mm <= module.origin_mm[0] {
        Edge::Right
    } else {
        Edge::Left
    };
    let inward_y = if slot.y_mm <= module.origin_mm[1] {
        Edge::Top
    } else {
        Edge::Bottom
    };
    match primary {
        Edge::Top | Edge::Bottom => [
            primary,
            inward_x,
            opposite_edge(inward_x),
            opposite_edge(primary),
        ],
        Edge::Left | Edge::Right => [
            primary,
            inward_y,
            opposite_edge(inward_y),
            opposite_edge(primary),
        ],
    }
}

fn place_label_on_side(slot: &mut SlotView, edge: Edge, gap: f32) {
    let (left, right, bottom, top) = connector_box(slot);
    match edge {
        Edge::Top => {
            slot.label_x_mm = slot.x_mm;
            slot.label_y_mm = top + gap + TEXT_DESCENT_MM;
            slot.label_anchor = "middle".into();
            slot.label_step_mm = 2.6;
        }
        Edge::Bottom => {
            slot.label_x_mm = slot.x_mm;
            slot.label_y_mm = bottom - gap - TEXT_ASCENT_MM;
            slot.label_anchor = "middle".into();
            slot.label_step_mm = -2.6;
        }
        Edge::Left => {
            slot.label_x_mm = left - gap;
            slot.label_y_mm = slot.y_mm - 1.0;
            slot.label_anchor = "end".into();
            slot.label_step_mm = -2.6;
        }
        Edge::Right => {
            slot.label_x_mm = right + gap;
            slot.label_y_mm = slot.y_mm - 1.0;
            slot.label_anchor = "start".into();
            slot.label_step_mm = -2.6;
        }
    }
}

fn place_label_corner(slot: &mut SlotView, horizontal: Edge, vertical: Edge, gap: f32) {
    let (left, right, bottom, top) = connector_box(slot);
    match horizontal {
        Edge::Left => {
            slot.label_x_mm = left - gap;
            slot.label_anchor = "end".into();
        }
        Edge::Right => {
            slot.label_x_mm = right + gap;
            slot.label_anchor = "start".into();
        }
        Edge::Top | Edge::Bottom => {}
    }
    match vertical {
        Edge::Top => {
            slot.label_y_mm = top + gap + TEXT_DESCENT_MM;
            slot.label_step_mm = 2.6;
        }
        Edge::Bottom => {
            slot.label_y_mm = bottom - gap - TEXT_ASCENT_MM;
            slot.label_step_mm = -2.6;
        }
        Edge::Left | Edge::Right => {}
    }
}

fn place_slot_labels(module: &mut ModuleView) {
    let rect = module_box_mm(module);
    let edges: Vec<Edge> = module
        .slots
        .iter()
        .map(|slot| slot_label_edge(slot, rect))
        .collect();
    for (index, slot) in module.slots.iter_mut().enumerate() {
        place_label_on_side(slot, edges[index], LABEL_GAP_MM);
        if slot.label.len() > 14 && slot.label.contains(' ') {
            slot.label_lines = wrap_label_two_lines(&slot.label);
        } else {
            slot.label_lines = vec![slot.label.clone()];
        }
    }
}

fn label_row_step(slot: &SlotView) -> f32 {
    if slot.label_lines.len() > 1 {
        6.8
    } else {
        LABEL_ROW_MM
    }
}

fn clear_outer_wires_of_usb_labels(modules: &[ModuleView], wires: &mut [SceneWire]) {
    let mut need = f32::NEG_INFINITY;
    let mut board_right = f32::NEG_INFINITY;
    for module in modules {
        for slot in &module.slots {
            if !slot.layout_suffix.contains("D435i") {
                continue;
            }
            let width = slot_display_lines(slot)
                .iter()
                .map(|line| line_width(line))
                .fold(0.0_f32, f32::max);
            need = need.max(slot.x_mm + slot.size_mm[0] / 2.0 + LABEL_GAP_MM + width);
            board_right = module.origin_mm[0] + module.size_mm[0] / 2.0;
        }
    }
    if !need.is_finite() {
        return;
    }
    let clear = need + LABEL_GAP_MM;
    let outer = board_right + 10.0;
    for wire in wires.iter_mut() {
        let mut changed = false;
        for (mm, metres) in wire.path_mm.iter_mut().zip(wire.path_m.iter_mut()) {
            if mm[0] > outer + 0.5 && mm[0] < clear {
                mm[0] = clear;
                metres[0] = clear / 1000.0;
                changed = true;
            }
        }
        if changed {
            let (label_at, label_anchor) = wire_label_pose(&wire.path_mm, modules);
            wire.label_x_mm = label_at[0];
            wire.label_y_mm = label_at[1];
            wire.label_anchor = label_anchor;
        }
    }
}

fn slot_display_lines(slot: &SlotView) -> Vec<String> {
    let mut lines = if slot.label_lines.is_empty() {
        vec![slot.label.clone()]
    } else {
        slot.label_lines.clone()
    };
    if slot.rail.is_some() {
        let _ = lines.last_mut().map(|last| last.push_str(" 00.00 V"));
    }
    if !slot.layout_suffix.is_empty() {
        let _ = lines
            .last_mut()
            .map(|last| last.push_str(&slot.layout_suffix));
    }
    lines
}

/// Widen a USB connector label after the first layout pass.
pub fn mark_usb_suffix(scene: &mut crate::protocol::Scene, usb: &str, suffix: &str) {
    let mut found = false;
    for module in &mut scene.modules {
        if let Some(slot) = module.slots.iter_mut().find(|slot| slot.port_id == usb) {
            slot.layout_suffix = suffix.into();
            found = true;
        }
    }
    if found {
        clear_outer_wires_of_usb_labels(&scene.modules, &mut scene.wires);
        layout_scene_labels(&mut scene.modules, &mut scene.wires);
        align_can_row_labels(&mut scene.modules);
    }
}

fn reserve_camera_usb_labels(boards: &[Board], modules: &mut [ModuleView]) {
    for board in boards {
        if board.guest.is_none() {
            continue;
        }
        let Some(module) = modules.iter_mut().find(|module| module.id == board.id) else {
            continue;
        };
        if let Some(slot) = module
            .slots
            .iter_mut()
            .find(|slot| slot.port_id == "usb3_3")
        {
            slot.layout_suffix = " D435i no model".into();
        }
    }
}

fn reserve_imu_usb_labels(boards: &[Board], modules: &mut [ModuleView]) {
    for board in boards {
        let Some(guest) = &board.guest else {
            continue;
        };
        let Some(module) = modules.iter_mut().find(|module| module.id == board.id) else {
            continue;
        };
        if let Some(slot) = module
            .slots
            .iter_mut()
            .find(|slot| slot.port_id == guest.imu.usb)
        {
            slot.layout_suffix = " IMU unpowered".into();
        }
    }
}

fn line_width(text: &str) -> f32 {
    text.trim_end().len() as f32 * 1.25
}

fn slot_label_box(slot: &SlotView) -> (f32, f32, f32, f32) {
    let lines = slot_display_lines(slot);
    let width = lines
        .iter()
        .map(|line| line_width(line))
        .fold(0.0_f32, f32::max);
    let (left, right) = match slot.label_anchor.as_str() {
        "end" => (slot.label_x_mm - width, slot.label_x_mm),
        "middle" => (slot.label_x_mm - width / 2.0, slot.label_x_mm + width / 2.0),
        _ => (slot.label_x_mm, slot.label_x_mm + width),
    };
    let extra = (lines.len().saturating_sub(1) as f32) * slot.label_step_mm.abs();
    if slot.label_step_mm >= 0.0 {
        (
            left,
            right,
            slot.label_y_mm - 0.8,
            slot.label_y_mm + 2.8 + extra,
        )
    } else {
        (
            left,
            right,
            slot.label_y_mm - 0.8 - extra,
            slot.label_y_mm + 2.8,
        )
    }
}

fn label_hits_wires(box_: (f32, f32, f32, f32), wires: &[SceneWire]) -> bool {
    let (left, right, bottom, top) = box_;
    wires.iter().any(|wire| {
        if wire.from_mm == wire.to_mm {
            return false;
        }
        wire.path_mm
            .windows(2)
            .any(|pair| ortho_hits_label(pair[0], pair[1], left, right, bottom, top))
    })
}

fn ortho_hits_label(
    from: [f32; 2],
    to: [f32; 2],
    left: f32,
    right: f32,
    bottom: f32,
    top: f32,
) -> bool {
    if (from[1] - to[1]).abs() <= 1e-3 {
        let y = from[1];
        let x0 = from[0].min(to[0]);
        let x1 = from[0].max(to[0]);
        y > bottom && y < top && x1 > left && x0 < right
    } else if (from[0] - to[0]).abs() <= 1e-3 {
        let x = from[0];
        let y0 = from[1].min(to[1]);
        let y1 = from[1].max(to[1]);
        x > left && x < right && y1 > bottom && y0 < top
    } else {
        true
    }
}

fn board_name_box(module: &ModuleView) -> (f32, f32, f32, f32) {
    let width = module.name.len() as f32 * 1.15;
    (
        module.origin_mm[0] - width / 2.0,
        module.origin_mm[0] + width / 2.0,
        module.origin_mm[1] - 2.2,
        module.origin_mm[1] + 2.2,
    )
}

fn slot_hits_others(
    modules: &[ModuleView],
    module_index: usize,
    slot_index: usize,
    wires: &[SceneWire],
) -> bool {
    let slot = &modules[module_index].slots[slot_index];
    let box_ = slot_label_box(slot);
    if label_hits_wires(box_, wires) {
        return true;
    }
    for (other_module, module) in modules.iter().enumerate() {
        if boxes_overlap(box_, board_name_box(module)) {
            return true;
        }
        for (other_slot, other) in module.slots.iter().enumerate() {
            if other_module == module_index && other_slot == slot_index {
                continue;
            }
            if boxes_overlap(box_, slot_label_box(other)) {
                return true;
            }
        }
        for other in &module.slots {
            if boxes_overlap(box_, connector_box(other)) {
                return true;
            }
        }
    }
    false
}

fn label_tracks_connector(slot: &SlotView) -> bool {
    let label = slot_label_box(slot);
    let connector = connector_box(slot);
    let overlap_x = label.1.min(connector.1) - label.0.max(connector.0);
    let overlap_y = label.3.min(connector.3) - label.2.max(connector.2);
    overlap_x > 0.4 || overlap_y > 0.4
}

fn try_track_connector(
    modules: &mut [ModuleView],
    module_index: usize,
    slot_index: usize,
    wires: &[SceneWire],
) -> bool {
    let rect = module_box_mm(&modules[module_index]);
    let primary = slot_label_edge(&modules[module_index].slots[slot_index], rect);
    let mut sides = vec![primary];
    let extras = match primary {
        Edge::Top | Edge::Bottom => [Edge::Left, Edge::Right],
        Edge::Left | Edge::Right => [Edge::Top, Edge::Bottom],
    };
    for edge in extras {
        sides.push(edge);
    }
    let origin = {
        let slot = &modules[module_index].slots[slot_index];
        (
            slot.label_x_mm,
            slot.label_y_mm,
            slot.label_anchor.clone(),
            slot.label_step_mm,
        )
    };
    let step = label_row_step(&modules[module_index].slots[slot_index]);
    for edge in &sides {
        for row in 0..5 {
            let gap = LABEL_GAP_MM + row as f32 * step;
            place_label_on_side(&mut modules[module_index].slots[slot_index], *edge, gap);
            if label_tracks_connector(&modules[module_index].slots[slot_index])
                && !slot_hits_others(modules, module_index, slot_index, wires)
            {
                return true;
            }
            if matches!(edge, Edge::Left | Edge::Right) {
                for dy in [-2.6, 2.6, -3.4, 3.4, -5.2, 5.2] {
                    place_label_on_side(&mut modules[module_index].slots[slot_index], *edge, gap);
                    modules[module_index].slots[slot_index].label_y_mm += dy;
                    if label_tracks_connector(&modules[module_index].slots[slot_index])
                        && !slot_hits_others(modules, module_index, slot_index, wires)
                    {
                        return true;
                    }
                }
            }
        }
    }
    let slot = &mut modules[module_index].slots[slot_index];
    slot.label_x_mm = origin.0;
    slot.label_y_mm = origin.1;
    slot.label_anchor = origin.2;
    slot.label_step_mm = origin.3;
    false
}

fn try_nearby_label_pose(
    modules: &mut [ModuleView],
    module_index: usize,
    slot_index: usize,
    wires: &[SceneWire],
) -> bool {
    let rect = module_box_mm(&modules[module_index]);
    let primary = slot_label_edge(&modules[module_index].slots[slot_index], rect);
    let sides = label_side_order(
        &modules[module_index].slots[slot_index],
        &modules[module_index],
        primary,
    );
    let origin = {
        let slot = &modules[module_index].slots[slot_index];
        (
            slot.label_x_mm,
            slot.label_y_mm,
            slot.label_anchor.clone(),
            slot.label_step_mm,
        )
    };
    let step = label_row_step(&modules[module_index].slots[slot_index]);
    let inward = opposite_edge(sides[0]);
    let wire_block = label_hits_wires(
        slot_label_box(&modules[module_index].slots[slot_index]),
        wires,
    );
    for edge in sides
        .iter()
        .skip(1)
        .filter(|edge| wire_block || **edge != inward)
    {
        place_label_on_side(
            &mut modules[module_index].slots[slot_index],
            *edge,
            LABEL_GAP_MM,
        );
        if !slot_hits_others(modules, module_index, slot_index, wires) {
            return true;
        }
    }
    for horizontal in [Edge::Left, Edge::Right] {
        for vertical in [Edge::Top, Edge::Bottom] {
            if !wire_block && (vertical == inward || horizontal == inward) {
                continue;
            }
            place_label_corner(
                &mut modules[module_index].slots[slot_index],
                horizontal,
                vertical,
                LABEL_GAP_MM,
            );
            if !slot_hits_others(modules, module_index, slot_index, wires) {
                return true;
            }
        }
    }
    for row in 1..5 {
        let gap = LABEL_GAP_MM + row as f32 * step;
        place_label_on_side(&mut modules[module_index].slots[slot_index], sides[0], gap);
        if !slot_hits_others(modules, module_index, slot_index, wires) {
            return true;
        }
    }
    if matches!(sides[0], Edge::Top | Edge::Bottom) {
        let shift = modules[module_index].slots[slot_index].size_mm[0] / 2.0 + LABEL_GAP_MM;
        for dx in [-shift, shift, -shift * 1.6, shift * 1.6] {
            place_label_on_side(
                &mut modules[module_index].slots[slot_index],
                sides[0],
                LABEL_GAP_MM,
            );
            modules[module_index].slots[slot_index].label_x_mm += dx;
            if !slot_hits_others(modules, module_index, slot_index, wires) {
                return true;
            }
        }
    }
    place_label_on_side(
        &mut modules[module_index].slots[slot_index],
        inward,
        LABEL_GAP_MM,
    );
    if !slot_hits_others(modules, module_index, slot_index, wires) {
        return true;
    }
    for row in 1..5 {
        let gap = LABEL_GAP_MM + row as f32 * step;
        for edge in sides.iter().skip(1) {
            place_label_on_side(&mut modules[module_index].slots[slot_index], *edge, gap);
            if !slot_hits_others(modules, module_index, slot_index, wires) {
                return true;
            }
        }
        for horizontal in [Edge::Left, Edge::Right] {
            for vertical in [Edge::Top, Edge::Bottom] {
                place_label_corner(
                    &mut modules[module_index].slots[slot_index],
                    horizontal,
                    vertical,
                    gap,
                );
                if !slot_hits_others(modules, module_index, slot_index, wires) {
                    return true;
                }
            }
        }
    }
    let slot = &mut modules[module_index].slots[slot_index];
    slot.label_x_mm = origin.0;
    slot.label_y_mm = origin.1;
    slot.label_anchor = origin.2;
    slot.label_step_mm = origin.3;
    false
}

fn wrap_overlapping_labels(modules: &mut [ModuleView]) {
    for module_index in 0..modules.len() {
        for slot_index in 0..modules[module_index].slots.len() {
            let overlaps = modules.iter().enumerate().any(|(other_module, module)| {
                module.slots.iter().enumerate().any(|(other_slot, other)| {
                    if other_module == module_index && other_slot == slot_index {
                        return false;
                    }
                    boxes_overlap(
                        slot_label_box(&modules[module_index].slots[slot_index]),
                        slot_label_box(other),
                    )
                })
            });
            let label = modules[module_index].slots[slot_index].label.clone();
            if overlaps && label.len() > 14 && label.contains(' ') {
                modules[module_index].slots[slot_index].label_lines = wrap_label_two_lines(&label);
            }
        }
    }
}

fn layout_scene_labels(modules: &mut [ModuleView], wires: &mut [SceneWire]) {
    wrap_overlapping_labels(modules);
    for _ in 0..8 {
        let mut moved = false;
        for module_index in 0..modules.len() {
            for slot_index in 0..modules[module_index].slots.len() {
                if !slot_hits_others(modules, module_index, slot_index, wires) {
                    continue;
                }
                moved |= try_nearby_label_pose(modules, module_index, slot_index, wires);
            }
        }
        if !moved {
            break;
        }
    }
    for _ in 0..4 {
        let mut moved = false;
        for module_index in 0..modules.len() {
            for slot_index in 0..modules[module_index].slots.len() {
                let tracks = label_tracks_connector(&modules[module_index].slots[slot_index]);
                let hits = slot_hits_others(modules, module_index, slot_index, wires);
                if tracks && !hits {
                    continue;
                }
                moved |= try_track_connector(modules, module_index, slot_index, wires);
            }
        }
        if !moved {
            break;
        }
    }
}

fn align_can_row_labels(modules: &mut [ModuleView]) {
    let Some(module) = modules.iter_mut().find(|module| module.id == "tri_one") else {
        return;
    };
    let rows = [
        ("xt30_can3", 0.0),
        ("xt30_can1", 0.0),
        ("xt30_can2", 8.4),
        ("xt30_can0", 8.4),
    ];
    for (port_id, drop) in rows {
        let Some(slot) = module.slots.iter_mut().find(|slot| slot.port_id == port_id) else {
            continue;
        };
        slot.label_lines = if slot.label.len() > 14 && slot.label.contains(' ') {
            wrap_label_two_lines(&slot.label)
        } else {
            slot.label_lines.clone()
        };
        place_label_on_side(slot, Edge::Bottom, LABEL_GAP_MM);
        slot.label_y_mm -= drop;
    }
}

fn boxes_overlap(a: (f32, f32, f32, f32), b: (f32, f32, f32, f32)) -> bool {
    a.0 < b.1 && a.1 > b.0 && a.2 < b.3 && a.3 > b.2
}

fn wire_label_pose(path: &[[f32; 2]], modules: &[ModuleView]) -> ([f32; 2], String) {
    if path.len() < 2 {
        return (path.first().copied().unwrap_or([0.0, 0.0]), "start".into());
    }
    if path.len() == 2 && nearly(path[0][0], path[1][0]) && nearly(path[0][1], path[1][1]) {
        return ([path[0][0] + 4.2, path[0][1] + 3.8], "start".into());
    }
    let mut best = (0.0_f32, path[0], path[1]);
    for pair in path.windows(2) {
        let len = (pair[1][0] - pair[0][0]).hypot(pair[1][1] - pair[0][1]);
        if len > best.0 {
            best = (len, pair[0], pair[1]);
        }
    }
    let mid = [(best.1[0] + best.2[0]) / 2.0, (best.1[1] + best.2[1]) / 2.0];
    let horizontal = (best.1[1] - best.2[1]).abs() <= 1e-3;
    let boards: Vec<_> = modules.iter().map(module_box_mm).collect();
    if horizontal {
        let above = boards.iter().all(|board| mid[1] >= board.top - 0.2);
        (
            [mid[0], mid[1] + if above { 3.6 } else { -2.2 }],
            "middle".into(),
        )
    } else {
        let right = boards.iter().all(|board| mid[0] >= board.right - 0.2);
        if right {
            ([mid[0] + 2.4, mid[1] + 1.0], "start".into())
        } else {
            ([mid[0] - 2.4, mid[1] + 1.0], "end".into())
        }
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
                source: "test".into(),
            },
            visual: None,
            guest: None,
            can: Vec::new(),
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
            source: "test".into(),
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
        let twice = [feed("in", 5.0), feed("in", 5.0)];
        let error = elaborate(std::slice::from_ref(&input), &twice, &[], &[])
            .unwrap_err()
            .to_string();
        assert!(error.contains("fed more than once"), "{error}");
        let mut blank_link = power_link("wire", "out", "in");
        blank_link.source.clear();
        assert!(elaborate(&[input.clone(), output.clone()], &[], &[blank_link], &[]).is_err());
        let same = [
            power_link("wire", "out", "in"),
            power_link("wire", "out", "in"),
        ];
        let error = elaborate(&[input.clone(), output.clone()], &[], &same, &[])
            .unwrap_err()
            .to_string();
        assert!(error.contains("duplicate link"), "{error}");
        let empty_id = power_link("", "out", "in");
        assert!(elaborate(&[input.clone(), output.clone()], &[], &[empty_id], &[]).is_err());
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
                source: "test".into(),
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

    #[test]
    fn ideal_feed_on_a_converter_power_out_is_rejected() {
        let output = board("out", BoardKind::Battery, PortKind::PowerOut);
        let source = elaborate(
            std::slice::from_ref(&output),
            &[feed("out", 48.0)],
            &[],
            &[],
        )
        .unwrap();
        assert!(source.deck.contains("vfeed_out_port"));

        let twice = [feed("out", 48.0), feed("out", 48.0)];
        let error = elaborate(std::slice::from_ref(&output), &twice, &[], &[])
            .unwrap_err()
            .to_string();
        assert!(error.contains("fed more than once"), "{error}");

        let mut hub = board("hub", BoardKind::PowerHub, PortKind::PowerOut);
        hub.rails[0].voltage_v = 48.0;
        hub.ports[0].voltage_v = Some(48.0);
        hub.rails.push(crate::model::Rail {
            id: "five".into(),
            voltage_v: 5.0,
            max_current_a: 1.0,
            parent: Some("rail".into()),
            converter: Some(crate::model::Converter {
                efficiency: 0.9,
                max_current_a: 1.0,
                source: "test".into(),
            }),
            source: "test".into(),
        });
        hub.ports.push(crate::model::Port {
            id: "five".into(),
            kind: PortKind::PowerOut,
            direction: crate::model::PortDirection::Out,
            rail: Some("five".into()),
            voltage_v: Some(5.0),
            max_current_a: 1.0,
            count: 1,
            optional: false,
            connector: "test".into(),
            source: "test".into(),
        });
        let mut converter_feed = feed("hub", 5.0);
        converter_feed.port = "five".into();
        let error = elaborate(&[hub.clone()], &[converter_feed], &[], &[])
            .unwrap_err()
            .to_string();
        assert!(error.contains("converter rail"), "{error}");

        hub.ports.push(crate::model::Port {
            id: "in".into(),
            kind: PortKind::PowerIn,
            direction: crate::model::PortDirection::In,
            rail: Some("rail".into()),
            voltage_v: Some(48.0),
            max_current_a: 1.0,
            count: 1,
            optional: false,
            connector: "test".into(),
            source: "test".into(),
        });
        let error = elaborate(&[hub], &[feed("hub", 48.0)], &[], &[])
            .unwrap_err()
            .to_string();
        assert!(error.contains("already has a power input"), "{error}");
    }

    fn slot(id: &str, label: &str, x: f32, y: f32) -> SlotView {
        SlotView {
            port_id: id.into(),
            label: label.into(),
            x_mm: x,
            y_mm: y,
            z_mm: 0.0,
            size_mm: [4.0, 3.0],
            side: "top".into(),
            in_step: false,
            rail: None,
            label_x_mm: x,
            label_y_mm: y + 8.0,
            label_anchor: "middle".into(),
            label_lines: vec![label.into()],
            label_step_mm: 2.6,
            layout_suffix: String::new(),
        }
    }

    fn module(id: &str, origin: [f32; 2], slots: Vec<SlotView>) -> ModuleView {
        ModuleView {
            id: id.into(),
            name: id.into(),
            kind: "compute".into(),
            origin_mm: origin,
            origin_m: [origin[0] / 1000.0, origin[1] / 1000.0, 0.0],
            size_mm: [40.0, 30.0, 2.0],
            slots,
            model_url: None,
        }
    }

    fn blocked_wires() -> Vec<SceneWire> {
        wires_except((1000.0, 1001.0, 1000.0, 1001.0))
    }

    fn wires_except(hole: (f32, f32, f32, f32)) -> Vec<SceneWire> {
        let mut wires = Vec::new();
        for step in -80..=80 {
            let offset = step as f32 * 1.5;
            let horizontal = wire(vec![[-160.0, offset], [160.0, offset]]);
            let vertical = wire(vec![[offset, -160.0], [offset, 160.0]]);
            if !label_hits_wires(hole, std::slice::from_ref(&horizontal)) {
                wires.push(horizontal);
            }
            if !label_hits_wires(hole, std::slice::from_ref(&vertical)) {
                wires.push(vertical);
            }
        }
        wires
    }

    fn wire(path: Vec<[f32; 2]>) -> SceneWire {
        SceneWire {
            id: "w".into(),
            kind: "power".into(),
            label: "w".into(),
            from_mm: path[0],
            to_mm: *path.last().unwrap(),
            from_m: [0.0; 3],
            to_m: [0.0; 3],
            path_mm: path,
            path_m: Vec::new(),
            label_x_mm: 0.0,
            label_y_mm: 0.0,
            label_anchor: "start".into(),
        }
    }

    #[test]
    fn routing_and_labels_cover_the_fallback_poses() {
        assert_eq!(
            route_wire(
                [0.0, 0.0],
                [0.0, 0.0],
                None,
                None,
                &[],
                Lane {
                    clearance: 2.0,
                    index: 0,
                    step: 1.0
                }
            ),
            vec![[0.0, 0.0], [0.0, 0.0]]
        );
        let rect = BoardRect {
            left: 0.0,
            right: 20.0,
            bottom: 0.0,
            top: 10.0,
        };
        let routed = route_wire(
            [4.0, 12.0],
            [30.0, 4.0],
            None,
            None,
            &[rect],
            Lane {
                clearance: 2.0,
                index: 1,
                step: 1.5,
            },
        );
        assert!(routed.len() >= 2);
        assert_eq!(
            route_wire(
                [0.0, 0.0],
                [8.0, 4.0],
                None,
                None,
                &[],
                Lane {
                    clearance: 2.0,
                    index: 0,
                    step: 1.0
                }
            ),
            vec![[0.0, 0.0], [8.0, 4.0]]
        );

        assert_eq!(
            connect_ring(
                [1.0, 1.0],
                [1.0, 1.0],
                10.0,
                0.0,
                -10.0,
                30.0,
                &[-10.0, 30.0]
            ),
            vec![[1.0, 1.0]]
        );
        let leftish = connect_ring(
            [0.0, 10.0],
            [-12.0, 4.0],
            10.0,
            0.0,
            -10.0,
            30.0,
            &[-10.0, 30.0],
        );
        assert_eq!(leftish[1][0], -10.0);
        let rightish = connect_ring(
            [20.0, 10.0],
            [32.0, 4.0],
            10.0,
            0.0,
            -10.0,
            30.0,
            &[-10.0, 30.0],
        );
        assert_eq!(rightish[1][0], 30.0);
        let down = connect_ring(
            [-12.0, 4.0],
            [0.0, 10.0],
            10.0,
            0.0,
            -10.0,
            30.0,
            &[-10.0, 30.0],
        );
        assert!(down.len() >= 4);
        let down_right = connect_ring(
            [28.0, 4.0],
            [0.0, 10.0],
            10.0,
            0.0,
            -10.0,
            30.0,
            &[-10.0, 30.0],
        );
        assert_eq!(down_right[2][0], 30.0);
        let up = connect_ring(
            [-12.0, 4.0],
            [0.0, 0.0],
            10.0,
            0.0,
            -10.0,
            30.0,
            &[-10.0, 30.0],
        );
        assert!(up.len() >= 4);
        let high = connect_ring(
            [-12.0, 8.0],
            [32.0, 7.0],
            10.0,
            0.0,
            -10.0,
            30.0,
            &[-10.0, 30.0],
        );
        assert_eq!(high[1][1], 10.0);
        let low = connect_ring(
            [-12.0, 1.0],
            [32.0, 2.0],
            10.0,
            0.0,
            -10.0,
            30.0,
            &[-10.0, 30.0],
        );
        assert_eq!(low[1][1], 0.0);

        assert_eq!(wrap_label_two_lines("HDMI"), vec!["HDMI".to_string()]);
        let mut corner = slot("hdmi", "HDMI", 0.0, 0.0);
        place_label_corner(&mut corner, Edge::Top, Edge::Left, 2.0);
        place_label_corner(&mut corner, Edge::Bottom, Edge::Right, 2.0);

        let mut bare = slot("p", "Power Type-C", 0.0, 0.0);
        bare.label_lines.clear();
        bare.rail = Some("vin5v".into());
        bare.label_step_mm = -2.6;
        let lines = slot_display_lines(&bare);
        assert!(lines[0].contains("00.00 V"));
        bare.layout_suffix = " IMU unpowered".into();
        let lines = slot_display_lines(&bare);
        assert!(lines[0].contains("IMU unpowered"));
        let _ = slot_label_box(&bare);
        assert!(ortho_hits_label(
            [0.0, 0.0],
            [4.0, 3.0],
            -1.0,
            1.0,
            -1.0,
            1.0
        ));

        let mut crowded = module(
            "rdk_x5",
            [0.0, 0.0],
            vec![
                slot("a", "USB3 1 extra", -8.0, 12.0),
                slot("b", "USB3 2 extra", 8.0, 12.0),
            ],
        );
        crowded.slots[0].label_x_mm = 0.0;
        crowded.slots[1].label_x_mm = 0.0;
        let mut wires = vec![wire(vec![[-30.0, 20.0], [30.0, 20.0], [30.0, -20.0]])];
        layout_scene_labels(std::slice::from_mut(&mut crowded), &mut wires);
        let boxed = [wire(vec![
            [-40.0, -40.0],
            [40.0, -40.0],
            [40.0, 40.0],
            [-40.0, 40.0],
            [-40.0, -40.0],
        ])];
        crowded.slots[0].label = "X".repeat(80);
        crowded.slots[0].label_lines = vec![crowded.slots[0].label.clone()];
        crowded.size_mm = [8.0, 8.0, 2.0];
        let origin = (
            crowded.slots[0].label_x_mm,
            crowded.slots[0].label_y_mm,
            crowded.slots[0].label_anchor.clone(),
        );
        let blocked = blocked_wires();
        assert!(!try_track_connector(
            std::slice::from_mut(&mut crowded),
            0,
            0,
            &blocked
        ));
        assert_eq!(crowded.slots[0].label_x_mm, origin.0);
        assert_eq!(crowded.slots[0].label_y_mm, origin.1);
        assert_eq!(crowded.slots[0].label_anchor, origin.2);
        assert!(!try_nearby_label_pose(
            std::slice::from_mut(&mut crowded),
            0,
            0,
            &blocked
        ));
        assert_eq!(crowded.slots[0].label_x_mm, origin.0);
        assert_eq!(crowded.slots[0].label_y_mm, origin.1);
        let mut top = module(
            "rdk_x5",
            [0.0, 0.0],
            vec![slot("hdmi", "HDMI Type-A port", 0.0, 14.0)],
        );
        top.slots[0].label = "X".repeat(80);
        top.slots[0].label_lines = vec![top.slots[0].label.clone()];
        assert!(!try_nearby_label_pose(
            std::slice::from_mut(&mut top),
            0,
            0,
            &blocked
        ));
        let mut shift_free = module("rdk_x5", [0.0, 0.0], vec![slot("hdmi", "HDMI", 0.0, 14.0)]);
        shift_free.slots[0].label_x_mm = 0.0;
        shift_free.slots[0].label_y_mm = 40.0;
        assert!(try_nearby_label_pose(
            std::slice::from_mut(&mut shift_free),
            0,
            0,
            &wires_except((-6.7, -1.7, 17.7, 21.3))
        ));
        let mut inward_free = module("rdk_x5", [0.0, 0.0], vec![slot("hdmi", "HDMI", 0.0, 14.0)]);
        inward_free.slots[0].label_x_mm = 0.0;
        inward_free.slots[0].label_y_mm = 40.0;
        let mut inward_wires = wires_except((-2.5, 2.5, 6.7, 10.3));
        inward_wires
            .retain(|wire| !label_hits_wires((-2.5, 2.5, 39.2, 42.8), std::slice::from_ref(wire)));
        assert!(try_nearby_label_pose(
            std::slice::from_mut(&mut inward_free),
            0,
            0,
            &inward_wires
        ));
        let mut later_side = module("rdk_x5", [0.0, 0.0], vec![slot("hdmi", "HDMI", 0.0, 14.0)]);
        later_side.slots[0].label_x_mm = 0.0;
        later_side.slots[0].label_y_mm = 40.0;
        assert!(try_nearby_label_pose(
            std::slice::from_mut(&mut later_side),
            0,
            0,
            &wires_except((18.6, 23.6, 12.2, 15.8))
        ));
        let mut later_corner = module("rdk_x5", [0.0, 0.0], vec![slot("hdmi", "HDMI", 0.0, 14.0)]);
        later_corner.slots[0].label_x_mm = 0.0;
        later_corner.slots[0].label_y_mm = 40.0;
        assert!(try_nearby_label_pose(
            std::slice::from_mut(&mut later_corner),
            0,
            0,
            &wires_except((-23.6, -18.6, 32.1, 35.7))
        ));
        let _ = boxed;
        let mut movable = module(
            "rdk_x5",
            [0.0, 0.0],
            vec![slot("a", "HDMI", -6.0, 10.0), slot("b", "Audio", 6.0, 10.0)],
        );
        movable.slots[0].label_x_mm = 0.0;
        movable.slots[0].label_y_mm = 16.0;
        movable.slots[1].label_x_mm = 0.0;
        movable.slots[1].label_y_mm = 16.0;
        let mut open_wires = Vec::new();
        layout_scene_labels(std::slice::from_mut(&mut movable), &mut open_wires);
        let moved = [
            movable.slots[0].label_x_mm,
            movable.slots[1].label_x_mm,
            movable.slots[0].label_y_mm,
            movable.slots[1].label_y_mm,
        ];
        assert_ne!(moved, [0.0, 0.0, 16.0, 16.0]);

        let mut tri = module(
            "tri_one",
            [80.0, 0.0],
            vec![slot("xt30_can0", "XT30 CAN0 left leg", 0.0, -12.0)],
        );
        align_can_row_labels(std::slice::from_mut(&mut tri));
        assert_eq!(tri.slots[0].label_lines.len(), 2);
        let mut short_tri = module(
            "tri_one",
            [80.0, 0.0],
            vec![slot("xt30_can1", "CAN1", 0.0, -12.0)],
        );
        align_can_row_labels(std::slice::from_mut(&mut short_tri));
        assert_eq!(short_tri.slots[0].label_lines, vec!["CAN1".to_string()]);
        let mut empty_tri = module("tri_one", [80.0, 0.0], Vec::new());
        align_can_row_labels(std::slice::from_mut(&mut empty_tri));

        assert_eq!(wire_label_pose(&[], &[]).1, "start");
        let boards = [module("rdk_x5", [0.0, 0.0], Vec::new())];
        let right = wire_label_pose(&[[40.0, -10.0], [40.0, 10.0]], &boards);
        assert_eq!(right.1, "start");

        let mut pack = board("pack", BoardKind::Battery, PortKind::PowerOut);
        pack.rails.clear();
        for index in 0..9 {
            pack.rails.push(crate::model::Rail {
                id: format!("r{index}"),
                voltage_v: 5.0,
                max_current_a: 1.0,
                parent: if index == 0 {
                    None
                } else {
                    Some(format!("r{}", index - 1))
                },
                converter: None,
                source: "test".into(),
            });
        }
        assert!(rail_powered(&pack, "r8", &[], &[]));
    }

    #[test]
    fn imu_usb_label_reserves_status_width_when_the_slot_exists() {
        let system =
            crate::model::load_system(&crate::model::configs_dir().join("default.yaml")).unwrap();
        let elaborated = elaborate(
            &system.boards,
            &system.circuit.feeds,
            &system.circuit.links,
            &system.circuit.windings,
        )
        .unwrap();
        let usb = elaborated
            .scene
            .modules
            .iter()
            .find(|module| module.id == "rdk_x5")
            .unwrap()
            .slots
            .iter()
            .find(|slot| slot.port_id == "usb3_2")
            .unwrap();
        assert!(usb.layout_suffix.contains("IMU"));

        let mut boards = system.boards.clone();
        let rdk = boards
            .iter_mut()
            .find(|board| board.id == "rdk_x5")
            .unwrap();
        rdk.visual
            .as_mut()
            .unwrap()
            .slots
            .retain(|slot| slot.port_id != "usb3_2");
        let missing = elaborate(
            &boards,
            &system.circuit.feeds,
            &system.circuit.links,
            &system.circuit.windings,
        )
        .unwrap();
        assert!(missing
            .scene
            .modules
            .iter()
            .find(|module| module.id == "rdk_x5")
            .unwrap()
            .slots
            .iter()
            .all(|slot| slot.port_id == "usb3_3" || slot.layout_suffix.is_empty()));

        let mut modules = elaborated.scene.modules.clone();
        let mut orphan = system.boards[0].clone();
        orphan.id = "ghost".into();
        orphan.guest = system
            .boards
            .iter()
            .find(|board| board.id == "rdk_x5")
            .unwrap()
            .guest
            .clone();
        reserve_imu_usb_labels(std::slice::from_ref(&orphan), &mut modules);
        reserve_camera_usb_labels(std::slice::from_ref(&orphan), &mut modules);
        let mut no_usb3_modules = elaborated.scene.modules.clone();
        for module in &mut no_usb3_modules {
            module.slots.retain(|slot| slot.port_id != "usb3_3");
        }
        reserve_camera_usb_labels(&system.boards, &mut no_usb3_modules);

        let mut unmarked = elaborated.scene.clone();
        for module in &mut unmarked.modules {
            for slot in &mut module.slots {
                slot.layout_suffix.clear();
            }
        }
        let before = unmarked.wires.clone();
        clear_outer_wires_of_usb_labels(&unmarked.modules, &mut unmarked.wires);
        assert_eq!(unmarked.wires[0].path_mm, before[0].path_mm);
        mark_usb_suffix(&mut unmarked, "missing", " D435i no model");
        assert!(unmarked.modules.iter().all(|module| module
            .slots
            .iter()
            .all(|slot| slot.layout_suffix.is_empty())));
        mark_usb_suffix(&mut unmarked, "usb3_4", " D435i no model");
        assert!(unmarked.modules.iter().any(|module| module
            .slots
            .iter()
            .any(|slot| slot.port_id == "usb3_4" && slot.layout_suffix.contains("D435i"))));
        let usb_can = unmarked
            .wires
            .iter()
            .find(|wire| wire.id == "usb_can")
            .unwrap();
        assert!(usb_can.path_mm.iter().any(|point| point[0] > 330.0));
    }
}
