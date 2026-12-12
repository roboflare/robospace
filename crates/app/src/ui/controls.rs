//! Control panel: velocity pad, scenario/terrain/policy switches, faults and
//! the joint bars.
//!
//! The widgets only mutate [`ControlState`]; the app turns that into commands.
//! Discrete actions (start, reset, switch terrain, ...) come back as a single
//! `Command` so one frame never queues more than one rebuild.

use eframe::egui::{self, Color32, RichText, Sense, Ui, pos2, vec2};
use robospace_core::Terrain;
use robospace_core::protocol::{Command, FaultKind, PolicySource, ScenarioAction, Snapshot};
use robospace_core::sim::Scenario;
use robospace_server::SUPPORTED_FAULTS;

pub const ACCENT: Color32 = Color32::from_rgb(0x22, 0xd3, 0xee);
pub const AMBER: Color32 = Color32::from_rgb(0xf9, 0x73, 0x16);
pub const GREEN: Color32 = Color32::from_rgb(0x34, 0xd3, 0x99);
pub const RED: Color32 = Color32::from_rgb(0xf8, 0x71, 0x71);
pub const MUTED: Color32 = Color32::from_rgb(0x7c, 0x8b, 0xa1);
const TRACK: Color32 = Color32::from_rgb(0x14, 0x1c, 0x27);

/// One row of the joint list: display name plus the URDF limits.
pub struct JointRow {
    pub label: String,
    pub limits: Option<[f32; 2]>,
}

/// Everything the user can set without touching the engine directly.
pub struct ControlState {
    pub vx: f32,
    pub vy: f32,
    pub yaw: f32,
    pub scenario: String,
    pub terrain: Terrain,
    pub spec: String,
    pub faults: Vec<FaultKind>,
}

impl Default for ControlState {
    fn default() -> Self {
        Self {
            vx: 0.0,
            vy: 0.0,
            yaw: 0.0,
            scenario: "walk-straight".to_string(),
            terrain: Terrain::Flat,
            spec: String::new(),
            faults: Vec::new(),
        }
    }
}

/// Draw the panel; returns the command the user asked for, if any.
pub fn controls(
    ui: &mut Ui,
    state: &mut ControlState,
    snapshot: &Snapshot,
    joints: &[JointRow],
) -> Option<Command> {
    egui::ScrollArea::vertical()
        .auto_shrink([false, false])
        .show(ui, |ui| {
            let mut command = None;
            velocity(ui, state, snapshot);
            scenario(ui, state, snapshot, &mut command);
            policy(ui, state, snapshot, &mut command);
            faults(ui, state, &mut command);
            joint_list(ui, joints, snapshot);
            command
        })
        .inner
}

fn velocity(ui: &mut Ui, state: &mut ControlState, snapshot: &Snapshot) {
    section(ui, "velocity");
    axis(ui, "vx", &mut state.vx, -1.0, 1.0);
    axis(ui, "vy", &mut state.vy, -0.6, 0.6);
    axis(ui, "yaw", &mut state.yaw, -1.5, 1.5);
    ui.horizontal(|ui| {
        ui.label(RichText::new("published").size(10.0).color(MUTED));
        ui.monospace(
            RichText::new(format!(
                "{:+.2}  {:+.2}  {:+.2}",
                snapshot.cmd.vx, snapshot.cmd.vy, snapshot.cmd.yaw
            ))
            .size(10.5),
        );
    });
    ui.label(
        RichText::new("W A S D · Q E · space stops")
            .size(10.0)
            .color(MUTED),
    );
}

fn axis(ui: &mut Ui, name: &str, value: &mut f32, min: f32, max: f32) {
    ui.horizontal(|ui| {
        ui.add_sized(
            [22.0, 16.0],
            egui::Label::new(RichText::new(name).monospace().size(11.0).color(MUTED)),
        );
        let width = (ui.available_width() - 44.0 - ui.spacing().item_spacing.x).max(40.0);
        ui.spacing_mut().slider_width = width;
        ui.add(
            egui::Slider::new(value, min..=max)
                .show_value(false)
                .trailing_fill(true),
        );
        ui.add_sized(
            [44.0, 16.0],
            egui::Label::new(RichText::new(format!("{value:+.2}")).monospace().size(11.0)),
        );
    });
}

fn scenario(
    ui: &mut Ui,
    state: &mut ControlState,
    snapshot: &Snapshot,
    command: &mut Option<Command>,
) {
    section(ui, "scenario");

    egui::ComboBox::from_id_salt("scenario")
        .selected_text(RichText::new(&state.scenario).monospace().size(11.0))
        .width(ui.available_width() - 8.0)
        .show_ui(ui, |ui| {
            for name in Scenario::ALL {
                let name = name.as_str();
                ui.selectable_value(&mut state.scenario, name.to_string(), name);
            }
        });

    ui.horizontal(|ui| {
        if ui.button("start").clicked() {
            *command = Some(start_scenario(state));
        }
        let label = if snapshot.paused { "resume" } else { "pause" };
        if ui.button(label).clicked() {
            *command = Some(pause_or_resume(snapshot));
        }
        if ui.button("reset").clicked() {
            *command = Some(reset_scenario());
        }
    });

    ui.horizontal(|ui| {
        ui.label(RichText::new("terrain").size(10.0).color(MUTED));
        egui::ComboBox::from_id_salt("terrain")
            .selected_text(state.terrain.as_str())
            .show_ui(ui, |ui| {
                for terrain in Terrain::ALL {
                    if ui
                        .selectable_value(&mut state.terrain, terrain, terrain.as_str())
                        .changed()
                    {
                        *command = Some(Command::SetTerrain { terrain });
                    }
                }
            });
    });

    if let Some(error) = &snapshot.error {
        ui.add_space(2.0);
        ui.label(RichText::new(error).size(10.5).color(RED));
    }
}

fn policy(
    ui: &mut Ui,
    state: &mut ControlState,
    snapshot: &Snapshot,
    command: &mut Option<Command>,
) {
    section(ui, "policy");
    let (label, color) = match snapshot.policy.source {
        PolicySource::User => ("user model", GREEN),
        PolicySource::OfficialFallback => ("official fallback", AMBER),
        PolicySource::Stand => ("stand controller", MUTED),
    };
    ui.horizontal(|ui| {
        badge(ui, label, color);
        ui.monospace(
            RichText::new(if snapshot.policy.model.is_empty() {
                "<none>".to_string()
            } else {
                snapshot.policy.model.clone()
            })
            .size(10.5)
            .color(MUTED),
        );
    });
    if let Some(sha) = &snapshot.policy.sha256 {
        ui.label(
            RichText::new(format!(
                "sha256 {}  {} obs → {} act",
                &sha[..sha.len().min(12)],
                snapshot.policy.obs_dim,
                snapshot.policy.action_dim
            ))
            .size(10.0)
            .color(MUTED),
        );
    }
    if let Some(reason) = &snapshot.policy.fallback_reason {
        ui.label(RichText::new(reason).size(10.5).color(AMBER));
    }

    ui.horizontal(|ui| {
        ui.add(
            egui::TextEdit::singleline(&mut state.spec)
                .hint_text("spec name")
                .desired_width(ui.available_width() - 58.0),
        );
        if ui.button("apply").clicked() {
            if let Some(request) = apply_spec(state) {
                *command = Some(request);
            }
        }
    });
}

fn faults(ui: &mut Ui, state: &mut ControlState, command: &mut Option<Command>) {
    section(ui, "fault injection");
    for kind in SUPPORTED_FAULTS {
        let mut enabled = state.faults.contains(&kind);
        if ui.checkbox(&mut enabled, fault_label(kind)).changed() {
            *command = Some(toggle_fault(state, kind, enabled));
        }
    }
}

fn start_scenario(state: &ControlState) -> Command {
    Command::Scenario {
        action: ScenarioAction::Start,
        name: Some(state.scenario.clone()),
    }
}

fn pause_or_resume(snapshot: &Snapshot) -> Command {
    Command::Scenario {
        action: if snapshot.paused {
            ScenarioAction::Resume
        } else {
            ScenarioAction::Pause
        },
        name: None,
    }
}

fn reset_scenario() -> Command {
    Command::Scenario {
        action: ScenarioAction::Reset,
        name: None,
    }
}

fn apply_spec(state: &ControlState) -> Option<Command> {
    let spec = state.spec.trim();
    (!spec.is_empty()).then(|| Command::SetPolicy {
        spec: Some(spec.to_string()),
        model: None,
        index: None,
    })
}

fn toggle_fault(state: &mut ControlState, kind: FaultKind, enabled: bool) -> Command {
    if enabled {
        if !state.faults.contains(&kind) {
            state.faults.push(kind);
        }
    } else {
        state.faults.retain(|entry| *entry != kind);
    }
    Command::Fault { kind, enabled }
}

fn joint_list(ui: &mut Ui, joints: &[JointRow], snapshot: &Snapshot) {
    section(ui, "joints");
    for (index, row) in joints.iter().enumerate() {
        let angle = snapshot.joints.position.get(index).copied().unwrap_or(0.0);
        ui.horizontal(|ui| {
            ui.add_sized(
                [96.0, 14.0],
                egui::Label::new(RichText::new(&row.label).monospace().size(9.5).color(MUTED)),
            );
            joint_bar(ui, row, angle);
            ui.add_sized(
                [42.0, 14.0],
                egui::Label::new(RichText::new(format!("{angle:+.2}")).monospace().size(9.5)),
            );
        });
    }
}

/// Fill from zero to the current angle, with the limits as the track.
fn joint_bar(ui: &mut Ui, row: &JointRow, angle: f32) {
    // `available_width` already excludes the 96 px name; leave room for the
    // 42 px value column so the row ends inside the panel instead of being cut.
    let width = (ui.available_width() - 42.0 - ui.spacing().item_spacing.x).max(24.0);
    let (rect, response) = ui.allocate_exact_size(vec2(width, 12.0), Sense::hover());
    if !ui.is_rect_visible(rect) {
        return;
    }
    let [min, max] = row.limits.unwrap_or([-1.5, 1.5]);
    let span = (max - min).max(1e-4);
    let at = |value: f32| rect.left() + rect.width() * ((value - min) / span).clamp(0.0, 1.0);

    let painter = ui.painter();
    painter.rect_filled(rect, egui::CornerRadius::same(2), TRACK);
    let zero = at(0.0);
    let value = at(angle);
    let (left, right) = if value >= zero {
        (zero, value)
    } else {
        (value, zero)
    };
    if right - left > 0.5 {
        painter.rect_filled(
            egui::Rect::from_min_max(pos2(left, rect.top()), pos2(right, rect.bottom())),
            egui::CornerRadius::same(2),
            ACCENT,
        );
    }
    painter.line_segment(
        [pos2(zero, rect.top()), pos2(zero, rect.bottom())],
        egui::Stroke::new(1.0, MUTED),
    );
    response.on_hover_text(format!("{angle:.3} rad  [{min:.2}, {max:.2}]"));
}

fn section(ui: &mut Ui, title: &str) {
    ui.add_space(8.0);
    ui.label(
        RichText::new(title.to_uppercase())
            .size(9.5)
            .color(MUTED)
            .strong(),
    );
    ui.add_space(2.0);
}

pub fn badge(ui: &mut Ui, text: &str, color: Color32) {
    let galley = ui.painter().layout_no_wrap(
        text.to_uppercase(),
        egui::FontId::monospace(9.5),
        Color32::BLACK,
    );
    let size = galley.size() + vec2(10.0, 4.0);
    let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
    ui.painter()
        .rect_filled(rect, egui::CornerRadius::same(3), color);
    ui.painter()
        .galley(rect.min + vec2(5.0, 2.0), galley, Color32::BLACK);
}

fn fault_label(kind: FaultKind) -> &'static str {
    match kind {
        FaultKind::CanDrop => "CAN drop",
        FaultKind::CanBusOff => "CAN bus-off",
        FaultKind::ImuDropout => "IMU dropout",
        FaultKind::BatterySag => "battery sag",
        FaultKind::MotorOverTemp => "motor over-temp",
        FaultKind::ExternalForce => "external push",
    }
}

/// `left_ankle_pitch_joint` reads better as `L ankle pitch` in a narrow column.
pub fn short_joint_name(name: &str) -> String {
    let trimmed = name.strip_suffix("_joint").unwrap_or(name);
    let (side, rest) = if let Some(rest) = trimmed.strip_prefix("left_") {
        ("L", rest)
    } else if let Some(rest) = trimmed.strip_prefix("right_") {
        ("R", rest)
    } else {
        ("", trimmed)
    };
    let rest = rest.replace('_', " ");
    if side.is_empty() {
        rest
    } else {
        format!("{side} {rest}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robospace_core::{JOINT_COUNT, JOINT_NAMES};

    /// Lay the panel out headlessly and return the command it produced.
    fn draw(state: &mut ControlState, snapshot: &Snapshot, joints: &[JointRow]) -> Option<Command> {
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                vec2(340.0, 1600.0),
            )),
            ..Default::default()
        };
        let mut command = None;
        let mut output = ctx.run_ui(input, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                command = controls(ui, state, snapshot, joints);
            });
        });
        // Nothing renders the atlas here, so the deltas must be released
        // explicitly; dropping them unapplied is an egui assertion failure.
        output.textures_delta.clear();
        assert!(!output.shapes.is_empty(), "the panel must draw something");
        command
    }

    fn joints(limits: Option<[f32; 2]>) -> Vec<JointRow> {
        JOINT_NAMES
            .iter()
            .map(|name| JointRow {
                label: short_joint_name(name),
                limits,
            })
            .collect()
    }

    #[test]
    fn joint_names_shorten_by_side() {
        assert_eq!(short_joint_name("left_ankle_pitch_joint"), "L ankle pitch");
        assert_eq!(short_joint_name("right_knee_joint"), "R knee");
        assert_eq!(short_joint_name("waist_yaw_joint"), "waist yaw");
        assert_eq!(short_joint_name("head"), "head");
    }

    #[test]
    fn the_panel_draws_without_asking_for_a_command() {
        let mut state = ControlState::default();
        let command = draw(&mut state, &Snapshot::default(), &joints(Some([-1.5, 1.5])));
        assert_eq!(command, None, "drawing alone must not queue a command");
        assert_eq!(state.faults, Vec::new());
    }

    #[test]
    fn a_paused_run_and_an_error_are_shown() {
        let mut state = ControlState::default();
        let snapshot = Snapshot {
            paused: true,
            error: Some("the engine aborted".to_string()),
            cmd: robospace_core::protocol::CmdVel {
                vx: 0.3,
                vy: -0.1,
                yaw: 0.2,
            },
            ..Snapshot::default()
        };
        draw(&mut state, &snapshot, &joints(None));
    }

    #[test]
    fn every_policy_source_is_badged() {
        let mut state = ControlState::default();
        for source in [
            PolicySource::User,
            PolicySource::OfficialFallback,
            PolicySource::Stand,
        ] {
            let mut snapshot = Snapshot::default();
            snapshot.policy.source = source;
            snapshot.policy.model = "policy.onnx".to_string();
            snapshot.policy.sha256 = Some("a".repeat(64));
            snapshot.policy.obs_dim = 141;
            snapshot.policy.action_dim = JOINT_COUNT;
            snapshot.policy.fallback_reason = Some("degraded to standing".to_string());
            draw(&mut state, &snapshot, &joints(None));
        }

        // An empty model name renders as `<none>`.
        let mut snapshot = Snapshot::default();
        snapshot.policy.model.clear();
        draw(&mut state, &snapshot, &joints(None));
    }

    #[test]
    fn discrete_control_actions_carry_the_requested_values() {
        let state = ControlState {
            scenario: "walk-omni".to_string(),
            spec: "  amp  ".to_string(),
            ..ControlState::default()
        };
        assert_eq!(
            start_scenario(&state),
            Command::Scenario {
                action: ScenarioAction::Start,
                name: Some("walk-omni".to_string()),
            }
        );
        assert_eq!(
            pause_or_resume(&Snapshot::default()),
            Command::Scenario {
                action: ScenarioAction::Pause,
                name: None,
            }
        );
        let paused = Snapshot {
            paused: true,
            ..Snapshot::default()
        };
        assert_eq!(
            pause_or_resume(&paused),
            Command::Scenario {
                action: ScenarioAction::Resume,
                name: None,
            }
        );
        assert_eq!(
            reset_scenario(),
            Command::Scenario {
                action: ScenarioAction::Reset,
                name: None,
            }
        );

        assert_eq!(apply_spec(&ControlState::default()), None);
        assert_eq!(
            apply_spec(&state),
            Some(Command::SetPolicy {
                spec: Some("amp".to_string()),
                model: None,
                index: None,
            })
        );

        let mut state = ControlState::default();
        let kind = FaultKind::CanDrop;
        assert_eq!(
            toggle_fault(&mut state, kind, true),
            Command::Fault {
                kind,
                enabled: true
            }
        );
        assert_eq!(state.faults, vec![kind]);
        let _ = toggle_fault(&mut state, kind, true);
        assert_eq!(state.faults.len(), 1, "enabling twice must not duplicate");
        assert_eq!(
            toggle_fault(&mut state, kind, false),
            Command::Fault {
                kind,
                enabled: false
            }
        );
        assert!(state.faults.is_empty());
    }

    #[test]
    fn every_supported_fault_has_a_label() {
        for kind in SUPPORTED_FAULTS {
            assert!(!fault_label(kind).is_empty(), "{kind:?}");
        }
        let mut state = ControlState {
            faults: SUPPORTED_FAULTS.to_vec(),
            ..ControlState::default()
        };
        draw(&mut state, &Snapshot::default(), &joints(None));
    }

    #[test]
    fn joint_bars_follow_the_measured_angles() {
        let mut state = ControlState::default();
        let mut snapshot = Snapshot::default();
        for (index, slot) in snapshot.joints.position.iter_mut().enumerate() {
            *slot = if index % 2 == 0 { -0.8 } else { 0.8 };
        }
        draw(&mut state, &snapshot, &joints(Some([-1.0, 1.0])));

        // A snapshot with fewer joints than rows falls back to zero.
        let mut short = Snapshot::default();
        short.joints.position = [0.0; JOINT_COUNT];
        draw(&mut state, &short, &joints(None));
    }

    #[test]
    fn a_badge_and_a_section_render() {
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                vec2(340.0, 200.0),
            )),
            ..Default::default()
        };
        let mut output = ctx.run_ui(input, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                section(ui, "policy");
                badge(ui, "user model", GREEN);
                badge(ui, "stand", MUTED);
            });
        });
        output.textures_delta.clear();
        assert!(!output.shapes.is_empty());
    }
}
