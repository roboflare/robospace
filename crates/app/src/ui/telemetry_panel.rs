//! Slim telemetry column: the numbers that matter while driving.
//!
//! The full curves live in the web UI; here the goal is one glance at the power
//! tree, the CAN bus and whether the robot is still upright.

use eframe::egui::{self, Color32, RichText, Sense, Ui, pos2, vec2};
use robospace_core::protocol::Snapshot;

use super::controls::{ACCENT, AMBER, GREEN, MUTED, RED};

pub fn telemetry(ui: &mut Ui, snapshot: &Snapshot) {
    egui::ScrollArea::vertical()
        .auto_shrink([false, false])
        .show(ui, |ui| {
            alert(ui, snapshot);
            power(ui, snapshot);
            can(ui, snapshot);
            gait(ui, snapshot);
            active_faults(ui, snapshot);
        });
}

fn alert(ui: &mut Ui, snapshot: &Snapshot) {
    if let Some(error) = &snapshot.error {
        ui.label(RichText::new("STOPPED").size(9.5).strong().color(RED));
        ui.label(RichText::new(error).size(10.5).color(RED));
        ui.add_space(4.0);
        return;
    }
    if let Some(time) = snapshot.gait.fall_time {
        ui.label(
            RichText::new(format!("FELL at {time:.2} s"))
                .size(11.0)
                .strong()
                .color(RED),
        );
        ui.add_space(4.0);
    }
}

fn power(ui: &mut Ui, snapshot: &Snapshot) {
    let power = &snapshot.power;
    section(ui, "power");
    row(
        ui,
        "total",
        &format!("{:.1} W", power.total_power_w),
        ACCENT,
    );
    row(
        ui,
        "5V rail",
        &format!(
            "{:.2} V  {:.2} A",
            power.rail5v_voltage, power.rail5v_current
        ),
        Color32::from_rgb(0xcb, 0xd5, 0xe1),
    );
    row(
        ui,
        "battery",
        &format!(
            "{:.1} V  {:.1} A",
            power.battery_voltage, power.battery_current
        ),
        Color32::from_rgb(0xcb, 0xd5, 0xe1),
    );
    meter(ui, "soc", power.battery_soc, GREEN, 0.0);
    row(
        ui,
        "rdk x5",
        &format!(
            "{:.0} °C{}",
            power.rdk_temp_c,
            if power.rdk_throttled {
                " throttled"
            } else {
                ""
            }
        ),
        if power.rdk_throttled { AMBER } else { MUTED },
    );
    row(
        ui,
        "branches",
        &power
            .branch_current
            .iter()
            .map(|current| format!("{current:.2}"))
            .collect::<Vec<_>>()
            .join(" "),
        MUTED,
    );
}

fn can(ui: &mut Ui, snapshot: &Snapshot) {
    section(ui, "can");
    for (index, channel) in snapshot.can.channels.iter().enumerate() {
        ui.horizontal(|ui| {
            ui.add_sized(
                [38.0, 14.0],
                egui::Label::new(
                    RichText::new(format!("CAN{index}"))
                        .monospace()
                        .size(9.5)
                        .color(MUTED),
                ),
            );
            meter(
                ui,
                "",
                channel.load,
                ACCENT,
                8.0 + ui.spacing().item_spacing.x,
            );
            let led = if channel.bus_off {
                RED
            } else if channel.errors > 0 {
                AMBER
            } else {
                GREEN
            };
            let (rect, _) = ui.allocate_exact_size(vec2(8.0, 8.0), Sense::hover());
            ui.painter().circle_filled(rect.center(), 3.5, led);
        });
        ui.label(
            RichText::new(format!(
                "      {} f/s · {} err{}",
                channel.frames_per_s,
                channel.errors,
                if channel.bus_off { " · bus-off" } else { "" }
            ))
            .monospace()
            .size(9.0)
            .color(MUTED),
        );
    }
}

fn gait(ui: &mut Ui, snapshot: &Snapshot) {
    let gait = &snapshot.gait;
    section(ui, "gait");
    row(
        ui,
        "steps",
        &format!("{}", gait.steps),
        Color32::from_rgb(0xcb, 0xd5, 0xe1),
    );
    row(ui, "cadence", &format!("{:.2} Hz", gait.cadence_hz), MUTED);
    row(ui, "distance", &format!("{:.2} m", gait.distance_m), MUTED);
    row(
        ui,
        "height",
        &format!("{:.3} m", snapshot.base.pose.position[2]),
        MUTED,
    );
    row(ui, "tilt", &format!("{:.3} rad", tilt(snapshot)), MUTED);
    row(ui, "sim", &format!("{:.1} s", snapshot.sim_time), MUTED);
    row(
        ui,
        "rtf",
        &format!("{:.2}", snapshot.realtime_factor),
        MUTED,
    );
    row(
        ui,
        "terrain",
        &format!(
            "{}  {}",
            snapshot.terrain,
            snapshot.scenario.as_deref().unwrap_or("-")
        ),
        MUTED,
    );
}

fn active_faults(ui: &mut Ui, snapshot: &Snapshot) {
    if snapshot.faults.is_empty() {
        return;
    }
    section(ui, "active faults");
    for fault in &snapshot.faults {
        ui.label(
            RichText::new(fault.as_str())
                .monospace()
                .size(10.0)
                .color(AMBER),
        );
    }
}

/// Angle between the body +z axis and world up, same formula as the web store.
fn tilt(snapshot: &Snapshot) -> f32 {
    let [x, y, _, _] = snapshot.imu.orientation;
    let cosine = 1.0 - 2.0 * (x * x + y * y);
    cosine.clamp(-1.0, 1.0).acos()
}

fn row(ui: &mut Ui, label: &str, value: &str, color: Color32) {
    ui.horizontal(|ui| {
        ui.add_sized(
            [62.0, 14.0],
            egui::Label::new(RichText::new(label).size(10.0).color(MUTED)),
        );
        ui.label(RichText::new(value).monospace().size(10.5).color(color));
    });
}

/// `reserve` is the width taken by whatever follows the percentage label, so a
/// row with a trailing LED still ends inside the panel.
fn meter(ui: &mut Ui, label: &str, fraction: f32, color: Color32, reserve: f32) {
    ui.horizontal(|ui| {
        if !label.is_empty() {
            ui.add_sized(
                [62.0, 14.0],
                egui::Label::new(RichText::new(label).size(10.0).color(MUTED)),
            );
        }
        let spacing = ui.spacing().item_spacing.x;
        let width = (ui.available_width() - 30.0 - spacing - reserve).max(30.0);
        let (rect, _) = ui.allocate_exact_size(vec2(width, 8.0), Sense::hover());
        let painter = ui.painter();
        painter.rect_filled(
            rect,
            egui::CornerRadius::same(2),
            Color32::from_rgb(0x14, 0x1c, 0x27),
        );
        let fraction = fraction.clamp(0.0, 1.0);
        if fraction > 0.0 {
            painter.rect_filled(
                egui::Rect::from_min_max(
                    pos2(rect.left(), rect.top()),
                    pos2(rect.left() + rect.width() * fraction, rect.bottom()),
                ),
                egui::CornerRadius::same(2),
                color,
            );
        }
        ui.add_sized(
            [30.0, 14.0],
            egui::Label::new(
                RichText::new(format!("{:.0}%", fraction * 100.0))
                    .monospace()
                    .size(9.0)
                    .color(MUTED),
            ),
        );
    });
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

#[cfg(test)]
mod tests {
    use super::*;
    use robospace_core::protocol::FaultKind;

    /// Lay the panel out headlessly: egui needs no window for this.
    fn draw(snapshot: &Snapshot) {
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                vec2(340.0, 900.0),
            )),
            ..Default::default()
        };
        let output = ctx.run_ui(input, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| telemetry(ui, snapshot));
        });
        // Nothing renders the atlas here, so the deltas must be released
        // explicitly; dropping them unapplied is an egui assertion failure.
        let mut output = output;
        output.textures_delta.clear();
        assert!(!output.shapes.is_empty(), "the panel must draw something");
    }

    #[test]
    fn a_nominal_snapshot_draws_every_section() {
        draw(&Snapshot::default());
    }

    #[test]
    fn a_stopped_run_and_a_fall_are_shown() {
        let stopped = Snapshot {
            error: Some("motor 3 timed out".to_string()),
            ..Snapshot::default()
        };
        draw(&stopped);

        let mut fell = Snapshot::default();
        fell.gait.fall_time = Some(3.5);
        draw(&fell);
    }

    #[test]
    fn a_hot_board_and_busy_buses_are_flagged() {
        let mut snapshot = Snapshot::default();
        snapshot.power.rdk_throttled = true;
        snapshot.power.rdk_temp_c = 91.0;
        snapshot.can.channels[0].load = 0.9;
        snapshot.can.channels[1].errors = 3;
        snapshot.can.channels[2].bus_off = true;
        snapshot.can.channels[3].frames_per_s = 200;
        draw(&snapshot);
    }

    #[test]
    fn active_faults_are_listed() {
        let snapshot = Snapshot {
            faults: vec![FaultKind::CanDrop, FaultKind::ImuDropout],
            ..Snapshot::default()
        };
        draw(&snapshot);
    }

    #[test]
    fn the_tilt_is_zero_upright_and_grows_when_tipped() {
        let mut snapshot = Snapshot::default();
        assert_eq!(tilt(&snapshot), 0.0);

        // A 45 degree roll about x: `x = sin(22.5 deg)`.
        let half = std::f32::consts::FRAC_PI_8;
        snapshot.imu.orientation = [half.sin(), 0.0, 0.0, half.cos()];
        let angle = tilt(&snapshot);
        assert!(
            (angle - std::f32::consts::FRAC_PI_4).abs() < 1e-3,
            "{angle}"
        );
    }
}
