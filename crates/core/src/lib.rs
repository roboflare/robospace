//! Circuit and motion core for robospace.
//!
//! The host process owns the ngspice deck and the MuJoCo (or kinematic) plant.
//! Motion programs run in the simulated RDK X5 Ubuntu guest and talk CAN.

#![forbid(unsafe_code)]

pub mod assets;
pub mod can;
pub mod dm;
pub mod elaborate;
pub mod engine;
pub mod error;
pub mod fk;
pub mod guest;
pub mod http;
pub mod imu;
pub mod joints;
pub mod model;
pub mod plant;
pub mod protocol;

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
    use crate::dm::{encode_mit, DmLimits, MitCommand};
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
        if engine.snapshot().plant != "mujoco" {
            let held = engine.snapshot().joints[knee].position;
            assert!(
                held.abs() < 0.05,
                "hold pose should stay near zero, got {held}"
            );
        }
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
        for _ in 0..80 {
            engine.tick();
        }
        let joint = &engine.snapshot().joints[knee];
        assert_eq!(joint.owner, "board");
        if engine.snapshot().plant != "mujoco" {
            assert!(
                joint.position > 0.15,
                "knee should leave the hold angle, got {}",
                joint.position
            );
        }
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
        engine.inject_for_test(1, 10, frame);
        for _ in 0..80 {
            engine.tick();
        }
        let joint = &engine.snapshot().joints[knee];
        assert_eq!(joint.owner, "board");
        if engine.snapshot().plant != "mujoco" {
            assert!(
                joint.position > 0.15,
                "right knee should leave the hold angle, got {}",
                joint.position
            );
        }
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
            },
            visual: None,
            guest: None,
            can: Vec::new(),
            sources: vec!["test".into()],
            notes: Vec::new(),
        }
    }
}
