//! Circuit and motion core for robospace.
//!
//! The host process owns the ngspice deck and the MuJoCo (or kinematic) plant.
//! Motion programs run in the simulated RDK X5 Ubuntu guest and talk CAN.

#![forbid(unsafe_code)]

pub mod assets;
pub mod can;
pub mod depth;
pub mod dm;
pub mod elaborate;
pub mod engine;
pub mod error;
pub mod fk;
pub mod guest;
pub mod http;
pub mod imu;
pub mod joints;
pub mod joy;
pub mod model;
pub mod plant;
pub mod protocol;
pub mod visual;

pub fn spice_available() -> bool {
    robospace_spice::available()
}

pub use engine::Engine;
pub use error::{Error, Result};
pub use model::{load_system, LoadedSystem};
pub use protocol::{GuestPhase, Health, Scene, Snapshot};

#[cfg(test)]
mod system_tests {
    use super::*;
    use crate::dm::{encode_mit, DmLimits, MitCommand, CMD_CLEAR_ERROR, CMD_DISABLE, CMD_ENABLE};
    use crate::elaborate::elaborate;
    use crate::joints::{motor_id, JOINT_NAMES};
    use crate::model::{
        Board, BoardKind, Feed, Limits, Link, LinkEnd, LinkKind, Port, PortDirection, PortKind,
        Rail,
    };

    fn load(name: &str) -> Engine {
        let path = model::configs_dir().join(name);
        let system = load_system(&path).expect("config");
        Engine::open(system, false).expect("engine")
    }

    #[test]
    fn default_deck_shows_the_rdk_and_the_tri_one_board() {
        let engine = load("default.yaml");
        let deck = engine.deck();
        let scene = engine.scene();
        let ids: Vec<_> = scene
            .modules
            .iter()
            .map(|module| module.id.as_str())
            .collect();
        assert_eq!(ids, ["battery", "tri_one", "rdk_x5"]);
        assert!(deck.contains("vsense_typec_5v"));
        assert!(deck.contains("tri_one_rail5v"));
        assert!(!deck.contains("vfeed_rdk_x5"));
        assert_eq!(engine.scene().can_path, "tri_one");
        assert!(engine
            .scene()
            .wires
            .iter()
            .any(|wire| wire.id == "usb_can" && wire.kind == "data"));
        assert!(engine
            .snapshot()
            .joints
            .iter()
            .all(|joint| joint.err == 0 && joint.owner == "hold"));
        assert!(engine
            .snapshot()
            .bodies
            .iter()
            .any(|body| body.joint.as_deref() == Some("left_knee_joint")));
        assert!(engine
            .snapshot()
            .bodies
            .iter()
            .any(|body| body.joint.is_none()));
        let imu = engine.snapshot().imu;
        assert_eq!(imu.usb, "usb3_2");
        assert_eq!(imu.status, "connected");
        assert!(engine
            .scene()
            .modules
            .iter()
            .any(|module| module.id == "rdk_x5"
                && module.slots.iter().any(|slot| {
                    slot.port_id == "usb3_2" && slot.layout_suffix.contains("IMU")
                })));
        assert!(!engine.scene().wires.iter().any(|wire| wire.id == "usb_imu"));
    }

    #[test]
    fn lone_rdk_keeps_the_ideal_five_volt_feed() {
        let engine = load("examples/rdk_x5_only.yaml");
        let deck = engine.deck();
        assert!(deck.contains("vfeed_rdk_x5_usbc_power"));
        assert!(!deck.contains("tri_one"));
        assert_eq!(engine.scene().can_path, "rdk_x5");
        assert_eq!(engine.scene().modules.len(), 1);
    }

    #[test]
    fn tri_one_link_replaces_the_ideal_five_volt_feed() {
        let engine = load("examples/rdk_x5_tri_one.yaml");
        let deck = engine.deck();
        assert!(deck.contains("vsense_typec_5v"));
        assert!(deck.contains("rwire_typec_5v"));
        assert!(deck.contains("tri_one_rail5v"));
        assert!(!deck.contains("vfeed_rdk_x5"));
        assert_eq!(engine.scene().can_path, "tri_one");
        assert!(engine
            .scene()
            .wires
            .iter()
            .any(|wire| wire.id == "usb_can" && wire.kind == "data"));
        assert!(!deck.contains("usbc_can"));
    }

    #[test]
    fn every_connector_is_placed_and_the_open_switch_kills_the_outputs() {
        let engine = load("default.yaml");
        let scene = engine.scene();
        let labels: Vec<_> = scene
            .modules
            .iter()
            .flat_map(|module| module.slots.iter().map(|slot| slot.label.as_str()))
            .collect();
        for label in [
            "Power Type-C",
            "USB-C device",
            "Micro USB",
            "USB3 1",
            "USB3 2",
            "USB3 3",
            "USB3 4",
            "RJ45",
            "CAN FD",
            "40-pin",
            "CSI 0",
            "CSI 2",
            "DSI",
            "HDMI",
            "Audio",
            "RTC",
            "TF card",
            "IPEX",
            "Type-C 5V",
            "USB2CAN",
            "XT60 48V in",
            "XT30 48V",
            "XT30 CAN0 left leg",
            "XT30 CAN1 right leg waist",
            "XT30 CAN2 left arm",
            "XT30 CAN3 right arm",
            "Fan 5V a",
            "Fan 48V",
            "Rear switch",
            "E-stop",
            "Program pads",
        ] {
            assert!(labels.contains(&label), "missing connector {label}");
        }
        let rdk = scene
            .modules
            .iter()
            .find(|module| module.id == "rdk_x5")
            .expect("rdk");
        assert!(rdk.slots.iter().any(|slot| {
            slot.port_id == "usbc_power" && slot.in_step && slot.rail.as_deref() == Some("vin5v")
        }));
        assert!(rdk
            .slots
            .iter()
            .any(|slot| slot.port_id == "hdmi" && !slot.in_step && slot.rail.is_none()));
        assert!(rdk
            .slots
            .iter()
            .any(|slot| slot.port_id == "usb3_1" && !slot.in_step));
        assert!(engine.scene().wires.iter().any(|wire| wire.id == "usb_can"));
        assert!(engine
            .scene()
            .wires
            .iter()
            .any(|wire| wire.id == "rear_switch"));
        let routed = engine.scene();
        for id in ["typec_5v", "usb_can", "battery_xt60"] {
            let wire = wire_by_id(&routed, id);
            assert!(
                wire.path_mm.len() >= 4,
                "{id} should bend around the boards, got {:?}",
                wire.path_mm
            );
            assert_wire_clear_of_boards(&routed, wire);
        }
        assert_wires_do_not_overlap(&routed);
        assert_wires_clear_of_labels(&routed);
        assert_slot_labels_are_separated(&routed);
        assert_named_labels_track_connectors(&routed);
        let deck = engine.deck();
        assert!(deck.contains("vreg_tri_one_rail5v tri_one_rail5v 0 DC 5.000000"));
        assert!(deck.contains("rwire_rear_switch"));
        assert!(!deck.contains("voff_"));

        let open = load("examples/tri_one_switch_open.yaml");
        let open_deck = open.deck();
        assert!(open_deck.contains("vreg_tri_one_rail5v tri_one_rail5v 0 DC 0.000000"));
        assert!(open_deck.contains("voff_tri_one_switched48 tri_one_switched48 0 DC 0"));
        assert!(!open_deck.contains("rwire_rear_switch"));
        assert!(open
            .scene()
            .wires
            .iter()
            .any(|wire| wire.id == "usb_can" && wire.kind == "data"));
    }

    #[test]
    fn ngspice_missing_skips_the_electrical_solve() {
        let _guard = robospace_spice::test_guard();
        robospace_spice::set_library_override(Some(std::path::PathBuf::new()));
        assert!(!spice_available());
        robospace_spice::set_library_override(None);
    }

    #[test]
    fn tri_one_five_volt_current_comes_from_the_buck_when_ngspice_is_present() {
        let _guard = robospace_spice::test_guard();
        let mock = robospace_spice::compile_mock_library().expect("mock");
        robospace_spice::set_library_override(Some(mock));
        std::fs::write(robospace_spice::mock_mode_path(), "ok\n").unwrap();
        assert!(spice_available());
        let mut engine = load("examples/rdk_x5_tri_one.yaml");
        engine.tick();
        let current = engine
            .snapshot()
            .wires
            .iter()
            .find(|wire| wire.id == "typec_5v")
            .and_then(|wire| wire.current_a)
            .expect("type-c sense current");
        assert!(
            current.abs() > 0.1,
            "expected buck current on typec_5v, got {current}"
        );
        assert!(!engine.deck().contains("vfeed_rdk_x5"));
        robospace_spice::set_library_override(None);
    }

    #[test]
    fn rejects_double_feed_voltage_mismatch_and_dangling_input() {
        let boards = vec![
            tiny("rdk", PortKind::PowerIn),
            tiny("hub", PortKind::PowerOut),
        ];
        let feed = Feed {
            module: "rdk".into(),
            port: "port".into(),
            voltage_v: 5.0,
            source: "test".into(),
        };
        let link = Link {
            id: "wire".into(),
            kind: LinkKind::Power,
            from: LinkEnd {
                module: "hub".into(),
                port: "port".into(),
            },
            to: LinkEnd {
                module: "rdk".into(),
                port: "port".into(),
            },
            resistance_ohm: Some(0.02),
            source: "test".into(),
        };
        let error = elaborate(&boards, std::slice::from_ref(&feed), &[link], &[]).unwrap_err();
        assert!(error.to_string().contains("both ideal-fed and driven"));

        let mut mismatched = boards.clone();
        mismatched[0].ports[0].voltage_v = Some(5.0);
        mismatched[1].ports[0].voltage_v = Some(48.0);
        mismatched[1].ports[0].kind = PortKind::PowerOut;
        mismatched[1].rails[0].voltage_v = 48.0;
        let link = Link {
            id: "wire".into(),
            kind: LinkKind::Power,
            from: LinkEnd {
                module: "hub".into(),
                port: "port".into(),
            },
            to: LinkEnd {
                module: "rdk".into(),
                port: "port".into(),
            },
            resistance_ohm: Some(0.02),
            source: "test".into(),
        };
        // The hub port is power_out in tiny() only for the second board. Rebuild cleanly.
        let _ = mismatched;
        let rdk = tiny("rdk", PortKind::PowerIn);
        let mut hub = tiny("hub", PortKind::PowerOut);
        hub.ports[0].voltage_v = Some(48.0);
        hub.rails[0].voltage_v = 48.0;
        let error = elaborate(&[rdk.clone(), hub], &[], &[link], &[]).unwrap_err();
        assert!(error.to_string().contains("does not match"));

        let error = elaborate(&[rdk], &[], &[], &[]).unwrap_err();
        assert!(error.to_string().contains("neither fed nor linked"));
    }

    #[test]
    fn unknown_joint_is_rejected() {
        let mut motion =
            crate::model::load_motion(&model::configs_dir().join("robots/roboto_origin.yaml"))
                .unwrap();
        motion.hold.pose.insert("not_a_joint".into(), 0.0);
        assert!(motion.validate().is_err());
    }

    #[test]
    fn board_command_takes_the_knee_away_from_hold() {
        let mut engine = load("default.yaml");
        let knee = crate::engine::knee_index();
        for _ in 0..20 {
            engine.tick();
        }
        let held = engine.snapshot().joints[knee].position;
        #[cfg(not(feature = "mujoco"))]
        assert!(
            held.abs() < 0.05,
            "hold pose should stay near zero, got {held}"
        );
        #[cfg(feature = "mujoco")]
        assert!(
            held > -0.15,
            "startup knee should stay off the -0.2 rad stop, got {held}"
        );
        let limits = DmLimits::for_joint(knee);
        let frame = encode_mit(
            &MitCommand {
                position: 0.6,
                velocity: 0.0,
                kp: 80.0,
                kd: 1.0,
                torque: 0.0,
            },
            limits,
        );
        // Reach into the bridge through a command injection by ticking after
        // publishing on the same engine API.
        engine.inject_for_test(0, motor_id(knee), frame);
        for _ in 0..20 {
            engine.tick();
        }
        assert_eq!(engine.snapshot().joints[knee].owner, "hold");
        assert_eq!(engine.snapshot().joints[knee].err, 0);
        #[cfg(not(feature = "mujoco"))]
        assert!(
            engine.snapshot().joints[knee].position.abs() < 0.05,
            "disabled knee should stay held, got {}",
            engine.snapshot().joints[knee].position
        );
        engine.inject_for_test(0, motor_id(knee), CMD_ENABLE);
        engine.inject_for_test(0, motor_id(knee), frame);
        for _ in 0..80 {
            engine.tick();
        }
        let joint = &engine.snapshot().joints[knee];
        assert_eq!(joint.owner, "board");
        assert_eq!(joint.err, 1);
        #[cfg(not(feature = "mujoco"))]
        assert!(
            joint.position > 0.15,
            "knee should leave the hold angle, got {}",
            joint.position
        );
        #[cfg(feature = "mujoco")]
        assert!(joint.position.is_finite());
        let other = &engine.snapshot().joints[0];
        assert_eq!(other.owner, "hold");
        let _ = JOINT_NAMES;
    }

    #[test]
    fn default_scene_lists_can_ids_and_right_knee_answers_on_can1() {
        let engine = load("default.yaml");
        let motors = &engine.scene().motors;
        assert_eq!(motors.len(), JOINT_NAMES.len());
        assert_eq!(motors[0].can, "can0");
        assert_eq!(motors[0].can_id, 1);
        assert_eq!(motors[0].master_id, 17);
        assert_eq!(motors[9].name, "right_knee_joint");
        assert_eq!(motors[9].can, "can1");
        assert_eq!(motors[9].can_id, 10);
        assert_eq!(motors[9].master_id, 26);

        let lone = load("examples/rdk_x5_only.yaml");
        assert_eq!(lone.scene().can_path, "rdk_x5");
        assert_eq!(lone.scene().motors[9].can, "can1");

        let mut engine = load("default.yaml");
        let knee = 9;
        let limits = DmLimits::for_joint(knee);
        let frame = encode_mit(
            &MitCommand {
                position: 0.6,
                velocity: 0.0,
                kp: 80.0,
                kd: 1.0,
                torque: 0.0,
            },
            limits,
        );
        engine.inject_for_test(0, 10, frame);
        for _ in 0..20 {
            engine.tick();
        }
        assert_eq!(engine.snapshot().joints[knee].owner, "hold");
        engine.inject_for_test(1, 10, CMD_ENABLE);
        engine.inject_for_test(1, 10, frame);
        for _ in 0..80 {
            engine.tick();
        }
        let snap = engine.snapshot();
        let joint = &snap.joints[knee];
        assert_eq!(joint.owner, "board");
        #[cfg(not(feature = "mujoco"))]
        assert!(
            joint.position > 0.15,
            "right knee should leave the hold angle, got {}",
            joint.position
        );
        #[cfg(feature = "mujoco")]
        assert!(joint.position.is_finite());
        engine.inject_for_test(1, 10, CMD_DISABLE);
        engine.tick();
        assert_eq!(engine.snapshot().joints[knee].owner, "hold");
        assert_eq!(engine.snapshot().joints[knee].err, 0);
        engine.inject_for_test(1, 10, CMD_ENABLE);
        engine.stage_for_test(
            knee,
            MitCommand {
                position: 0.0,
                velocity: 0.0,
                kp: 0.0,
                kd: 0.0,
                torque: 0.0,
            },
            false,
        );
        engine.tick();
        assert_eq!(engine.snapshot().joints[knee].owner, "hold");
        assert_eq!(engine.snapshot().joints[knee].err, 1);
    }

    #[test]
    fn motor_undervoltage_follows_the_switched_48v_rail() {
        let lone = load("examples/rdk_x5_only.yaml");
        assert!(lone.snapshot().joints.iter().all(|joint| joint.err == 0));

        let _guard = robospace_spice::test_guard();
        robospace_spice::set_library_override(Some(std::path::PathBuf::new()));
        let missing = load("examples/tri_one_switch_open.yaml");
        assert_eq!(missing.snapshot().circuit_backend, "ngspice-missing");
        assert!(missing.snapshot().joints.iter().all(|joint| joint.err == 0));
        robospace_spice::set_library_override(None);

        let mut open = load("examples/tri_one_switch_open.yaml");
        open.tick();
        let rail = open
            .snapshot()
            .nodes
            .iter()
            .find(|node| node.module == "tri_one" && node.rail == "switched48")
            .and_then(|node| node.voltage_v)
            .expect("switched48 voltage");
        assert!(
            rail < 1.0,
            "open switch rail should be near 0 V, got {rail}"
        );
        assert!(open.snapshot().joints.iter().all(|joint| joint.err == 9));
        open.inject_for_test(1, 10, CMD_ENABLE);
        open.inject_for_test(1, 10, CMD_CLEAR_ERROR);
        assert_eq!(open.snapshot().joints[9].err, 9);

        let mock = robospace_spice::compile_mock_library().expect("mock");
        robospace_spice::set_library_override(Some(mock));
        std::fs::write(robospace_spice::mock_mode_path(), "vecnull\n").unwrap();
        let blank = load("default.yaml");
        assert_eq!(blank.snapshot().circuit_backend, "ngspice-error");
        assert!(!blank.health().ok);
        assert!(!blank.health().message.is_empty());
        assert!(blank.health().circuit_backend.len() < 32);
        assert!(blank.snapshot().joints.iter().all(|joint| joint.err == 0));
        let _ = std::fs::remove_file(robospace_spice::mock_mode_path());
        robospace_spice::set_library_override(None);
    }

    fn tiny(id: &str, kind: PortKind) -> Board {
        Board {
            id: id.into(),
            name: id.into(),
            kind: BoardKind::Compute,
            dimensions_mm: [10.0, 10.0, 2.0],
            rails: vec![Rail {
                id: "rail".into(),
                voltage_v: 5.0,
                max_current_a: 1.0,
                parent: None,
                converter: None,
                source: "test".into(),
            }],
            ports: vec![Port {
                id: "port".into(),
                kind,
                direction: if kind == PortKind::PowerIn {
                    PortDirection::In
                } else {
                    PortDirection::Out
                },
                rail: Some("rail".into()),
                voltage_v: Some(5.0),
                max_current_a: 1.0,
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

    fn assert_wire_clear_of_boards(
        scene: &crate::protocol::Scene,
        wire: &crate::protocol::SceneWire,
    ) {
        let boards: Vec<_> = scene
            .modules
            .iter()
            .map(|module| {
                (
                    module.origin_mm[0] - module.size_mm[0] / 2.0,
                    module.origin_mm[0] + module.size_mm[0] / 2.0,
                    module.origin_mm[1] - module.size_mm[1] / 2.0,
                    module.origin_mm[1] + module.size_mm[1] / 2.0,
                )
            })
            .collect();
        for (index, pair) in wire.path_mm.windows(2).enumerate() {
            if index == 0 || index + 2 == wire.path_mm.len() {
                continue;
            }
            for &(left, right, bottom, top) in &boards {
                assert!(
                    !ortho_hits_board(pair[0], pair[1], left, right, bottom, top),
                    "{} segment {:?} crosses a board",
                    wire.id,
                    pair
                );
            }
        }
    }

    fn ortho_hits_board(
        from: [f32; 2],
        to: [f32; 2],
        left: f32,
        right: f32,
        bottom: f32,
        top: f32,
    ) -> bool {
        let inset = 0.6;
        let left = left + inset;
        let right = right - inset;
        let bottom = bottom + inset;
        let top = top - inset;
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

    fn assert_wires_do_not_overlap(scene: &crate::protocol::Scene) {
        let wires: Vec<_> = scene
            .wires
            .iter()
            .filter(|wire| wire.path_mm.len() >= 2 && wire.from_mm != wire.to_mm)
            .collect();
        for (index, left) in wires.iter().enumerate() {
            for right in wires.iter().skip(index + 1) {
                for a in left.path_mm.windows(2) {
                    for b in right.path_mm.windows(2) {
                        assert!(
                            !segments_overlap(a[0], a[1], b[0], b[1]),
                            "{} overlaps {}: {:?} vs {:?}",
                            left.id,
                            right.id,
                            a,
                            b
                        );
                    }
                }
            }
        }
    }

    fn segments_overlap(a0: [f32; 2], a1: [f32; 2], b0: [f32; 2], b1: [f32; 2]) -> bool {
        let gap = 0.8;
        let a_horiz = (a0[1] - a1[1]).abs() <= 1e-3;
        let b_horiz = (b0[1] - b1[1]).abs() <= 1e-3;
        let a_vert = (a0[0] - a1[0]).abs() <= 1e-3;
        let b_vert = (b0[0] - b1[0]).abs() <= 1e-3;
        if a_horiz && b_horiz && (a0[1] - b0[1]).abs() < gap {
            let a_min = a0[0].min(a1[0]);
            let a_max = a0[0].max(a1[0]);
            let b_min = b0[0].min(b1[0]);
            let b_max = b0[0].max(b1[0]);
            return a_max.min(b_max) - a_min.max(b_min) > gap;
        }
        if a_vert && b_vert && (a0[0] - b0[0]).abs() < gap {
            let a_min = a0[1].min(a1[1]);
            let a_max = a0[1].max(a1[1]);
            let b_min = b0[1].min(b1[1]);
            let b_max = b0[1].max(b1[1]);
            return a_max.min(b_max) - a_min.max(b_min) > gap;
        }
        false
    }

    fn slot_label_box(slot: &crate::protocol::SlotView) -> (f32, f32, f32, f32) {
        let mut lines = if slot.label_lines.is_empty() {
            vec![slot.label.clone()]
        } else {
            slot.label_lines.clone()
        };
        if slot.rail.is_some() {
            let _ = lines.last_mut().map(|last| last.push_str(" 00.00 V"));
        }
        let width = lines
            .iter()
            .map(|line| line.trim_end().len() as f32 * 1.25)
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

    fn boxes_overlap(a: (f32, f32, f32, f32), b: (f32, f32, f32, f32)) -> bool {
        a.0 < b.1 && a.1 > b.0 && a.2 < b.3 && a.3 > b.2
    }

    fn assert_slot_labels_are_separated(scene: &crate::protocol::Scene) {
        let mut labels = Vec::new();
        for module in &scene.modules {
            for slot in &module.slots {
                labels.push((
                    format!("{}:{}", module.id, slot.port_id),
                    slot_label_box(slot),
                    slot,
                    module,
                ));
            }
        }
        for (index, left) in labels.iter().enumerate() {
            for right in labels.iter().skip(index + 1) {
                assert!(
                    !boxes_overlap(left.1, right.1),
                    "{} overlaps {}",
                    left.0,
                    right.0
                );
            }
        }
        for (name, label_box, slot, _) in &labels {
            let connector = (
                slot.x_mm - slot.size_mm[0] / 2.0,
                slot.x_mm + slot.size_mm[0] / 2.0,
                slot.y_mm - slot.size_mm[1] / 2.0,
                slot.y_mm + slot.size_mm[1] / 2.0,
            );
            assert!(
                !boxes_overlap(*label_box, connector),
                "{name} sits on its connector"
            );
            let gap = box_gap(*label_box, connector);
            assert!(
                (1.6..=12.0).contains(&gap),
                "{name} gap to its connector is {gap:.2} mm"
            );
        }
    }

    fn assert_named_labels_track_connectors(scene: &crate::protocol::Scene) {
        let wanted = [
            ("tri_one", "xt30_can0"),
            ("tri_one", "xt30_can1"),
            ("tri_one", "xt30_can2"),
            ("tri_one", "xt30_can3"),
            ("rdk_x5", "tf"),
            ("rdk_x5", "usb3_1"),
        ];
        for (module_id, port_id) in wanted {
            let slot = named_slot(scene, module_id, port_id);
            let label = slot_label_box(slot);
            let connector = (
                slot.x_mm - slot.size_mm[0] / 2.0,
                slot.x_mm + slot.size_mm[0] / 2.0,
                slot.y_mm - slot.size_mm[1] / 2.0,
                slot.y_mm + slot.size_mm[1] / 2.0,
            );
            let overlap_x = label.1.min(connector.1) - label.0.max(connector.0);
            let overlap_y = label.3.min(connector.3) - label.2.max(connector.2);
            assert!(
                overlap_x > 0.4 || overlap_y > 0.4,
                "{module_id}.{port_id} label {:?} is not aligned with connector {:?}",
                label,
                connector
            );
        }
    }

    fn box_gap(a: (f32, f32, f32, f32), b: (f32, f32, f32, f32)) -> f32 {
        let dx = (a.0 - b.1).max(b.0 - a.1).max(0.0);
        let dy = (a.2 - b.3).max(b.2 - a.3).max(0.0);
        if dx == 0.0 && dy == 0.0 {
            let overlap_x = a.1.min(b.1) - a.0.max(b.0);
            let overlap_y = a.3.min(b.3) - a.2.max(b.2);
            -overlap_x.min(overlap_y)
        } else if dx == 0.0 {
            dy
        } else if dy == 0.0 {
            dx
        } else {
            dx.hypot(dy)
        }
    }

    #[test]
    fn geometry_helpers_cover_overlaps_and_label_boxes() {
        assert!(segments_overlap(
            [0.0, 1.0],
            [4.0, 1.0],
            [1.0, 1.0],
            [5.0, 1.0]
        ));
        assert!(segments_overlap(
            [1.0, 0.0],
            [1.0, 4.0],
            [1.0, 1.0],
            [1.0, 5.0]
        ));
        assert!(!segments_overlap(
            [0.0, 0.0],
            [1.0, 1.0],
            [2.0, 2.0],
            [3.0, 3.0]
        ));
        assert!(ortho_hits_board(
            [0.0, 0.0],
            [2.0, 2.0],
            -1.0,
            1.0,
            -1.0,
            1.0
        ));
        assert!(box_gap((0.0, 2.0, 0.0, 2.0), (1.0, 3.0, 1.0, 3.0)) < 0.0);
        assert_eq!(box_gap((0.0, 1.0, 0.0, 1.0), (0.0, 1.0, 3.0, 4.0)), 2.0);
        assert_eq!(box_gap((0.0, 1.0, 0.0, 1.0), (3.0, 4.0, 0.0, 1.0)), 2.0);
        assert!(box_gap((0.0, 1.0, 0.0, 1.0), (3.0, 4.0, 3.0, 4.0)) > 2.0);

        let mut slot = crate::protocol::SlotView {
            port_id: "hdmi".into(),
            label: "HDMI".into(),
            x_mm: 0.0,
            y_mm: 0.0,
            z_mm: 0.0,
            size_mm: [2.0, 2.0],
            side: "top".into(),
            in_step: false,
            rail: Some("vin5v".into()),
            label_x_mm: 0.0,
            label_y_mm: 4.0,
            label_anchor: "middle".into(),
            label_lines: Vec::new(),
            label_step_mm: 2.6,
            layout_suffix: String::new(),
        };
        let boxed = slot_label_box(&slot);
        assert!(boxed.1 > boxed.0);
        slot.label_anchor = "end".into();
        slot.label_step_mm = -2.6;
        slot.label_lines = vec!["HDMI".into(), "port".into()];
        let _ = slot_label_box(&slot);
        slot.label_anchor = "start".into();
        let _ = slot_label_box(&slot);
        slot.label_lines.clear();
        slot.rail = Some("vin5v".into());
        let _ = slot_label_box(&slot);
    }

    fn wire_by_id<'a>(
        scene: &'a crate::protocol::Scene,
        id: &str,
    ) -> &'a crate::protocol::SceneWire {
        scene
            .wires
            .iter()
            .find(|wire| wire.id == id)
            .unwrap_or_else(|| panic!("{id}"))
    }

    fn named_slot<'a>(
        scene: &'a crate::protocol::Scene,
        module_id: &str,
        port_id: &str,
    ) -> &'a crate::protocol::SlotView {
        scene
            .modules
            .iter()
            .find(|module| module.id == module_id)
            .and_then(|module| module.slots.iter().find(|slot| slot.port_id == port_id))
            .unwrap_or_else(|| panic!("{module_id}.{port_id}"))
    }

    #[test]
    #[should_panic(expected = "typec_5v")]
    fn missing_wire_panics() {
        let engine = load("examples/rdk_x5_only.yaml");
        let _ = wire_by_id(&engine.scene(), "typec_5v");
    }

    #[test]
    #[should_panic(expected = "rdk_x5.nope")]
    fn missing_named_label_panics() {
        let engine = load("default.yaml");
        let _ = named_slot(&engine.scene(), "rdk_x5", "nope");
    }

    fn assert_wires_clear_of_labels(scene: &crate::protocol::Scene) {
        let mut labels = Vec::new();
        for module in &scene.modules {
            labels.push((
                module.name.clone(),
                module.origin_mm[0] - 18.0,
                module.origin_mm[0] + 18.0,
                module.origin_mm[1] - 2.2,
                module.origin_mm[1] + 2.2,
            ));
            for slot in &module.slots {
                let (left, right, bottom, top) = slot_label_box(slot);
                labels.push((slot.label.clone(), left, right, bottom, top));
            }
        }
        for wire in &scene.wires {
            if wire.from_mm == wire.to_mm {
                let point = wire.from_mm;
                for (name, left, right, bottom, top) in &labels {
                    let inside = point[0] > *left
                        && point[0] < *right
                        && point[1] > *bottom
                        && point[1] < *top;
                    assert!(!inside, "{} covers label {name} at {:?}", wire.id, point);
                }
                continue;
            }
            for pair in wire.path_mm.windows(2) {
                for (name, left, right, bottom, top) in &labels {
                    assert!(
                        !ortho_hits_board(pair[0], pair[1], *left, *right, *bottom, *top),
                        "{} covers label {name} at {:?}",
                        wire.id,
                        pair
                    );
                }
            }
        }
    }
}
