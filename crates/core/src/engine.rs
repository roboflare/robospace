//! One process steps the circuit, the plant and the board bridge.

use std::collections::HashMap;
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use crate::assets::{self, mjcf_path};
use crate::can::CanBridge;
use crate::dm::DmLimits;
use crate::elaborate::{self, Elaborated};
use crate::error::{Error, Result};
use crate::fk::{self, BodyNode};
use crate::guest::{self, GuestProcess};
use crate::imu;
use crate::joints::{joint_index, JOINT_COUNT, JOINT_NAMES};
use crate::joy::{JoyBridge, JoyFrame};
use crate::model::{LoadedSystem, MotionSource, Winding};
use crate::plant::{ImuSample, Plant};
use crate::protocol::{
    BodyPose, CameraState, DepthFrame, GuestPhase, Health, ImuState, JointState, NodeState,
    Snapshot, WireState, SCHEMA_VERSION,
};

#[derive(Clone, Copy)]
struct ImuShare {
    sample: ImuSample,
    emit: bool,
    system_time_ms: u32,
}

#[derive(Clone)]
struct DepthShare {
    frame: DepthFrame,
    emit: bool,
}

pub struct Engine {
    pub system: LoadedSystem,
    elaborated: Elaborated,
    plant: Plant,
    bridge: Arc<CanBridge>,
    bodies: Vec<BodyNode>,
    t: f64,
    voltages: HashMap<String, f64>,
    currents: HashMap<String, f64>,
    circuit_backend: String,
    circuit_detail: String,
    warning: String,
    guest: Option<GuestProcess>,
    guest_ubuntu: bool,
    paused: bool,
    _can_thread: Option<JoinHandle<()>>,
    imu: Arc<Mutex<ImuShare>>,
    _imu_thread: Option<JoinHandle<()>>,
    joy: Arc<JoyBridge>,
    _joy_thread: Option<JoinHandle<()>>,
    depth: Arc<Mutex<DepthShare>>,
    _depth_thread: Option<JoinHandle<()>>,
    winding_current: HashMap<String, f32>,
    pending_external: Option<HashMap<String, f64>>,
    bridge_host: String,
    last_depth_t: f64,
}

impl Engine {
    pub fn open(system: LoadedSystem, listen: bool) -> Result<Self> {
        Self::open_with(system, listen, "127.0.0.1")
    }

    pub fn open_with(system: LoadedSystem, listen: bool, bridge_host: &str) -> Result<Self> {
        let mut elaborated = elaborate::elaborate(
            &system.boards,
            &system.circuit.feeds,
            &system.circuit.links,
            &system.circuit.windings,
        )?;
        if let Some(camera) = &system.motion.camera {
            for module in &mut elaborated.scene.modules {
                for slot in &mut module.slots {
                    if slot.layout_suffix.contains("D435i") && slot.port_id != camera.usb {
                        slot.layout_suffix.clear();
                    }
                }
            }
            let reserved = elaborated.scene.modules.iter().any(|module| {
                module
                    .slots
                    .iter()
                    .any(|slot| slot.port_id == camera.usb && slot.layout_suffix.contains("D435i"))
            });
            if !reserved {
                elaborate::mark_usb_suffix(&mut elaborated.scene, &camera.usb, " D435i no model");
            }
        }
        let mjcf = mjcf_path();
        let mut warning = String::new();
        if !mjcf.is_file() {
            warning = format!(
                "ROBOTO ORIGIN MJCF is not in the cache ({}); showing the approximate skeleton. Run `robospace assets fetch roboto-origin`.",
                mjcf.display()
            );
        }
        let plant = Plant::open(
            mjcf.is_file().then_some(mjcf.as_path()),
            system.motion.fixed_base,
        )?;
        let mut pose = vec![0.0; JOINT_COUNT];
        for (index, name) in JOINT_NAMES.iter().enumerate() {
            pose[index] = system.motion.pose(name);
        }
        let mut plant = plant;
        plant.set_pose(&pose);

        let xml = if mjcf.is_file() {
            std::fs::read_to_string(&mjcf).unwrap_or_default()
        } else {
            String::new()
        };
        let bodies = bodies_from(&xml, mjcf.is_file());

        let bridge = CanBridge::from_bindings(system.motors.clone());
        let can_thread = if listen {
            let handle = bridge.listen(bridge_host, system.motion.bridge.can_port);
            if handle.is_none() {
                push_warning(
                    &mut warning,
                    format!(
                        "CAN bridge {bridge_host}:{} failed to bind",
                        system.motion.bridge.can_port
                    ),
                );
            }
            handle
        } else {
            None
        };
        let imu = Arc::new(Mutex::new(ImuShare {
            sample: ImuSample::rest(),
            emit: true,
            system_time_ms: 0,
        }));
        let imu_period = imu_period_ms(&system);
        let imu_thread = if listen {
            let handle = listen_imu(
                bridge_host,
                system.motion.bridge.imu_port,
                Arc::clone(&imu),
                Arc::clone(&bridge),
                imu_period,
            );
            if handle.is_none() {
                push_warning(
                    &mut warning,
                    format!(
                        "IMU bridge {bridge_host}:{} failed to bind",
                        system.motion.bridge.imu_port
                    ),
                );
            }
            handle
        } else {
            None
        };
        let joy = JoyBridge::new();
        let joy_thread = if listen {
            let handle = joy.listen(bridge_host, system.motion.bridge.joy_port);
            if handle.is_none() {
                push_warning(
                    &mut warning,
                    format!(
                        "joy bridge {bridge_host}:{} failed to bind",
                        system.motion.bridge.joy_port
                    ),
                );
            }
            handle
        } else {
            None
        };
        let depth = Arc::new(Mutex::new(DepthShare {
            frame: DepthFrame::unavailable("unavailable"),
            emit: true,
        }));
        let depth_thread = if listen {
            let handle = listen_depth(
                bridge_host,
                system.motion.bridge.depth_port,
                Arc::clone(&depth),
            );
            if handle.is_none() {
                push_warning(
                    &mut warning,
                    format!(
                        "depth bridge {bridge_host}:{} failed to bind",
                        system.motion.bridge.depth_port
                    ),
                );
            }
            handle
        } else {
            None
        };

        let mut engine = Self {
            system,
            elaborated,
            plant,
            bridge,
            bodies,
            t: 0.0,
            voltages: HashMap::new(),
            currents: HashMap::new(),
            circuit_backend: if robospace_spice::available() {
                "ngspice".into()
            } else {
                "ngspice-missing".into()
            },
            circuit_detail: String::new(),
            warning,
            guest: None,
            guest_ubuntu: false,
            paused: false,
            _can_thread: can_thread,
            imu,
            _imu_thread: imu_thread,
            joy,
            _joy_thread: joy_thread,
            depth,
            _depth_thread: depth_thread,
            winding_current: HashMap::new(),
            pending_external: None,
            bridge_host: bridge_host.to_string(),
            last_depth_t: -1.0,
        };
        engine.solve_circuit();
        engine.sync_motor_rail();
        engine.settle_hold();
        engine.publish_imu();
        if listen {
            engine.capture_depth();
            engine.last_depth_t = engine.t;
        } else {
            engine.refresh_depth_status();
        }
        engine.publish_depth();
        Ok(engine)
    }

    pub fn warning(&self) -> &str {
        &self.warning
    }

    pub fn deck(&self) -> &str {
        &self.elaborated.deck
    }

    pub fn scene(&self) -> crate::protocol::Scene {
        let mut scene = self.elaborated.scene.clone();
        scene.plant = self.plant.kind().into();
        scene.robot = self.system.motion.name.clone();
        if assets::mjcf_path().is_file() && assets::missing().is_empty() {
            scene.mesh_status = "loaded".into();
            scene.meshes = mesh_views(&self.bodies);
        } else if assets::mjcf_path().is_file() {
            scene.mesh_status = "partial".into();
        } else {
            scene.mesh_status = "approximate".into();
        }
        apply_board_models(&mut scene);
        scene.motors = self
            .system
            .motors
            .iter()
            .map(|motor| crate::protocol::SceneMotor {
                name: motor.joint.clone(),
                can: motor.can.clone(),
                can_id: motor.can_id,
                master_id: motor.master_id,
            })
            .collect();
        scene
    }

    pub fn tick(&mut self) {
        if !self.paused {
            let rate = self.system.motion.rate_hz.max(1);
            let physics = self.system.motion.physics_hz.max(rate);
            let substeps = (physics / rate).max(1);
            let dt = 1.0 / (physics as f32);
            for _ in 0..substeps {
                let torque = self.torques();
                self.plant.step(&torque, dt);
                self.t += f64::from(dt);
            }
            self.solve_circuit();
            self.sync_motor_rail();
            self.bridge.publish_feedback(
                self.plant.positions(),
                self.plant.velocities(),
                self.plant.torques(),
            );
        }
        self.publish_imu();
        if self._depth_thread.is_some() && !self.paused {
            let rate = self
                .system
                .motion
                .camera
                .as_ref()
                .map(|camera| camera.rate_hz)
                .unwrap_or(60)
                .max(1);
            if self.t - self.last_depth_t >= 1.0 / f64::from(rate) {
                self.capture_depth();
                self.last_depth_t = self.t;
            }
        }
        self.publish_depth();
        self.poll_guest();
    }

    fn publish_imu(&self) {
        let sample = self.plant.imu();
        *self.imu.lock().expect("imu") = ImuShare {
            sample,
            emit: self.imu_emitting(),
            system_time_ms: (self.t * 1000.0).max(0.0) as u32,
        };
    }

    fn imu_usb(&self) -> String {
        self.system
            .boards
            .iter()
            .find_map(|board| board.guest.as_ref().map(|guest| guest.imu.usb.clone()))
            .or_else(|| self.system.motion.imu.as_ref().map(|imu| imu.usb.clone()))
            .unwrap_or_else(|| "usb3_2".into())
    }

    fn rdk_vin5v(&self) -> Option<f64> {
        if self.circuit_backend != "ngspice" {
            return None;
        }
        let node = self.elaborated.probes.iter().find_map(|probe| {
            if probe.module.as_deref() == Some("rdk_x5") && probe.rail.as_deref() == Some("vin5v") {
                probe.node.clone()
            } else {
                None
            }
        })?;
        self.voltages.get(&node).copied()
    }

    fn imu_emitting(&self) -> bool {
        !matches!(self.rdk_vin5v(), Some(voltage) if voltage.abs() < 0.5)
    }

    fn camera_usb(&self) -> String {
        self.system
            .motion
            .camera
            .as_ref()
            .map(|camera| camera.usb.clone())
            .unwrap_or_else(|| "usb3_3".into())
    }

    fn camera_powered(&self) -> bool {
        self.imu_emitting()
    }

    fn depth_ready(&self) -> bool {
        self.plant.kind() == "mujoco" && assets::missing().is_empty()
    }

    fn camera_attached(&self) -> bool {
        let usb = self.camera_usb();
        self.elaborated
            .scene
            .modules
            .iter()
            .any(|module| module.slots.iter().any(|slot| slot.port_id == usb))
    }

    fn camera_status(&self) -> String {
        if self.system.motion.camera.is_none() || !self.camera_attached() {
            "disconnected".into()
        } else if !self.camera_powered() {
            "unpowered".into()
        } else if !self.depth_ready() {
            "unavailable".into()
        } else {
            "online".into()
        }
    }

    fn camera_state(&self, bodies: &[BodyPose]) -> CameraState {
        let pose = bodies
            .iter()
            .find(|body| body.name == "d435i_link")
            .or_else(|| bodies.iter().find(|body| body.name == "torso_link"))
            .or_else(|| bodies.iter().find(|body| body.name == "torso"))
            .or_else(|| bodies.first());
        let (width, height, size_mm) = self
            .system
            .motion
            .camera
            .as_ref()
            .map(|camera| {
                (
                    camera.width,
                    camera.height,
                    [
                        camera.size_mm[0] as f32,
                        camera.size_mm[1] as f32,
                        camera.size_mm[2] as f32,
                    ],
                )
            })
            .unwrap_or((
                crate::depth::WIDTH,
                crate::depth::HEIGHT,
                [90.0, 25.0, 25.0],
            ));
        CameraState {
            usb: self.camera_usb(),
            status: self.camera_status(),
            position: pose.map(|body| body.position).unwrap_or([0.0, 0.0, 0.0]),
            rotation: pose
                .map(|body| body.rotation)
                .unwrap_or([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
            width,
            height,
            size_mm,
        }
    }

    fn refresh_depth_status(&mut self) {
        let status = self.camera_status();
        if status != "online" {
            *self.depth.lock().expect("depth") = DepthShare {
                frame: DepthFrame::unavailable(&status),
                emit: false,
            };
        }
    }

    pub fn capture_depth(&mut self) {
        let status = self.camera_status();
        if status != "online" {
            *self.depth.lock().expect("depth") = DepthShare {
                frame: DepthFrame::unavailable(&status),
                emit: false,
            };
            return;
        }
        if self.paused {
            return;
        }
        let bodies = fk::body_poses(&self.bodies, self.plant.positions());
        let camera = self.camera_state(&bodies);
        let (hfov, vfov) = self
            .system
            .motion
            .camera
            .as_ref()
            .map(|item| (item.hfov_deg, item.vfov_deg))
            .unwrap_or((87.0, 58.0));
        let seq = self.depth.lock().expect("depth").frame.seq.wrapping_add(1);
        let plant = &mut self.plant;
        plant.prepare_rays();
        let frame = crate::depth::cast_frame(
            crate::depth::Cast {
                origin: camera.position,
                rotation: camera.rotation,
                width: camera.width,
                height: camera.height,
                hfov_deg: hfov,
                vfov_deg: vfov,
                seq,
            },
            |origin, direction| plant.ray(origin, direction),
        );
        *self.depth.lock().expect("depth") = DepthShare { frame, emit: true };
    }

    pub fn depth_frame(&self) -> DepthFrame {
        self.depth.lock().expect("depth").frame.clone()
    }

    fn publish_depth(&self) {
        let mut share = self.depth.lock().expect("depth");
        share.emit = self.camera_powered() && share.frame.status == "online" && !self.paused;
    }

    fn imu_state(&self, bodies: &[BodyPose]) -> ImuState {
        let sample = self.plant.imu();
        let pose = bodies
            .iter()
            .find(|body| body.name == "base_link")
            .or_else(|| bodies.iter().find(|body| body.name == "pelvis"))
            .or_else(|| bodies.first());
        ImuState {
            usb: self.imu_usb(),
            status: if self.imu_emitting() {
                "connected".into()
            } else {
                "unpowered".into()
            },
            position: pose.map(|body| body.position).unwrap_or([0.0, 0.0, 0.0]),
            rotation: pose
                .map(|body| body.rotation)
                .unwrap_or([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
            gyro: sample.gyro,
            accel: sample.accel,
            quat: sample.quat,
        }
    }

    fn settle_hold(&mut self) {
        let rate = self.system.motion.rate_hz.max(1);
        let physics = self.system.motion.physics_hz.max(rate);
        let substeps = (physics / rate).max(1);
        let dt = 1.0 / (physics as f32);
        for _ in 0..rate.min(40) {
            for _ in 0..substeps {
                let torque = self.torques();
                self.plant.step(&torque, dt);
            }
        }
    }

    fn poll_guest(&mut self) {
        if self.guest.as_mut().is_some_and(|guest| !guest.running()) {
            self.board_down();
        } else if let Some(guest) = self.guest.as_mut() {
            if self.paused {
                return;
            }
            guest.poll_console();
            let serial = guest.serial_plain();
            self.guest_ubuntu |= serial_at_login(&serial) || guest.console_ready();
        }
    }

    fn torques(&mut self) -> Vec<f32> {
        let mut external = HashMap::new();
        let mut torque = vec![0.0; JOINT_COUNT];
        let q = self.plant.positions().to_vec();
        let qd = self.plant.velocities().to_vec();
        for (index, name) in JOINT_NAMES.iter().enumerate() {
            let name = *name;
            let (tau, _owner) = self.joint_effort(index, name, q[index], qd[index]);
            if let Some(winding) = self.winding(name) {
                let gear = winding.gear_ratio as f32;
                let kt = winding.kt_nm_per_a as f32;
                let ke = winding.ke_v_s_per_rad as f32;
                let resistance = winding.resistance_ohm as f32;
                let kp_v = winding.kp_v as f32;
                let i_ref = (tau / (gear * kt)).clamp(
                    -(winding.max_current_a as f32),
                    winding.max_current_a as f32,
                );
                let omega = qd[index] * gear;
                let measured = self.winding_current.get(name).copied().unwrap_or(0.0);
                let v_bus = 48.0;
                let v_cmd = (ke * omega + resistance * i_ref + kp_v * (i_ref - measured))
                    .clamp(-v_bus, v_bus);
                external.insert(format!("vcmd_{}", spice_key(name)), f64::from(v_cmd));
                external.insert(format!("vbemf_{}", spice_key(name)), f64::from(ke * omega));
                let applied = gear * kt * measured;
                torque[index] = applied;
            } else {
                torque[index] = tau;
            }
        }
        self.capture_winding_currents(&external);
        // The electrical solve uses the external voltages gathered above.
        self.pending_external = Some(external);
        torque
    }

    fn joint_effort(&self, index: usize, name: &str, q: f32, qd: f32) -> (f32, &'static str) {
        let limits = DmLimits::for_joint(index);
        if self.system.motion.source == MotionSource::Board && self.bridge.ready(index) {
            if let Some(command) = self
                .bridge
                .command(index)
                .filter(|command| command.from_board)
            {
                let mit = command.command;
                let tau = mit.kp * (mit.position - q) + mit.kd * (mit.velocity - qd) + mit.torque;
                return (tau.clamp(-limits.torque, limits.torque), "board");
            }
        }
        let target = self.system.motion.pose(name);
        let tau = self.system.motion.hold.kp * (target - q) - self.system.motion.hold.kd * qd;
        (tau.clamp(-limits.torque, limits.torque), "hold")
    }

    fn winding(&self, name: &str) -> Option<&Winding> {
        self.system
            .circuit
            .windings
            .iter()
            .find(|winding| winding.joint == name)
    }

    fn capture_winding_currents(&mut self, _external: &HashMap<String, f64>) {
        for winding in &self.system.circuit.windings {
            let probe = format!("i_{}", winding.joint);
            if let Some(value) = self.currents.get(&probe) {
                self.winding_current
                    .insert(winding.joint.clone(), *value as f32);
            }
        }
    }

    fn solve_circuit(&mut self) {
        if !robospace_spice::available() {
            self.circuit_backend = "ngspice-missing".into();
            self.circuit_detail.clear();
            return;
        }
        let external = self.pending_external.take().unwrap_or_default();
        let probes: Vec<String> = self
            .elaborated
            .probes
            .iter()
            .map(|probe| probe.spice.clone())
            .collect();
        match robospace_spice::operating_point(&self.elaborated.lines, &external, &probes) {
            Ok(values) => {
                self.circuit_backend = "ngspice".into();
                self.circuit_detail.clear();
                for probe in &self.elaborated.probes {
                    if let Some(value) = values.get(&probe.spice) {
                        if let Some(node) = &probe.node {
                            self.voltages.insert(node.clone(), *value);
                        }
                        if probe.wire.is_some() || probe.id.starts_with("i_") {
                            self.currents.insert(probe.id.clone(), *value);
                        }
                    }
                }
            }
            Err(error) => {
                self.circuit_backend = "ngspice-error".into();
                self.circuit_detail = error.to_string();
            }
        }
    }

    fn motor_rail_voltage(&self) -> Option<f64> {
        if self.circuit_backend != "ngspice" {
            return None;
        }
        let path = self.elaborated.scene.can_path.as_str();
        let board = self.system.boards.iter().find(|board| board.id == path)?;
        let rail = board
            .rails
            .iter()
            .find(|rail| rail.id == "switched48")
            .or_else(|| {
                board
                    .rails
                    .iter()
                    .find(|rail| (rail.voltage_v - 48.0).abs() < 1.0 && rail.parent.is_some())
            })?;
        let node = self.elaborated.probes.iter().find_map(|probe| {
            if probe.module.as_deref() == Some(path)
                && probe.rail.as_deref() == Some(rail.id.as_str())
            {
                probe.node.clone()
            } else {
                None
            }
        })?;
        self.voltages.get(&node).copied()
    }

    fn sync_motor_rail(&self) {
        self.bridge.note_motor_rail(self.motor_rail_voltage());
    }

    pub fn snapshot(&self) -> Snapshot {
        let mut joints = Vec::with_capacity(JOINT_COUNT);
        for (index, name) in JOINT_NAMES.iter().enumerate() {
            let name = *name;
            let owner =
                if self.bridge.taken(index) && self.system.motion.source == MotionSource::Board {
                    "board"
                } else {
                    "hold"
                };
            joints.push(JointState {
                name: name.into(),
                position: self.plant.positions()[index],
                velocity: self.plant.velocities()[index],
                torque: self.plant.torques().get(index).copied().unwrap_or(0.0),
                owner: owner.into(),
                current_a: self.winding_current.get(name).copied(),
                err: self.bridge.err(index),
            });
        }
        let nodes = self
            .elaborated
            .probes
            .iter()
            .filter_map(|probe| {
                let node = probe.node.clone()?;
                Some(NodeState {
                    id: node.clone(),
                    module: probe.module.clone().unwrap_or_default(),
                    rail: probe.rail.clone().unwrap_or_default(),
                    voltage_v: self.voltages.get(&node).copied(),
                })
            })
            .collect();
        let wires = self
            .elaborated
            .scene
            .wires
            .iter()
            .map(|wire| WireState {
                id: wire.id.clone(),
                current_a: self.currents.get(&wire.id).copied(),
            })
            .collect();
        let (guest, serial, ssh) = self.guest_view();
        let bodies = fk::body_poses(&self.bodies, self.plant.positions());
        let imu = self.imu_state(&bodies);
        let camera = self.camera_state(&bodies);
        Snapshot {
            schema: SCHEMA_VERSION,
            t: self.t,
            plant: self.plant.kind().into(),
            circuit_backend: self.circuit_backend.clone(),
            can_path: self.elaborated.scene.can_path.clone(),
            guest,
            paused: self.paused,
            serial_seq: serial_seq(&serial),
            serial_tail: serial,
            unmatched_can: self.bridge.unmatched(),
            ssh,
            joints,
            links: fk::forward(&self.bodies, self.plant.positions()),
            bodies,
            nodes,
            wires,
            joy: self.joy.state(),
            imu,
            camera,
        }
    }

    fn guest_view(&self) -> (GuestPhase, String, String) {
        let ssh_port = self
            .system
            .boards
            .iter()
            .find_map(|board| board.guest.as_ref().map(|guest| guest.ssh_port))
            .unwrap_or(2222);
        let ssh = format!("ubuntu@127.0.0.1:{ssh_port}");
        let Some(guest) = &self.guest else {
            return (GuestPhase::Off, String::new(), ssh);
        };
        let serial = guest.serial_tail();
        let plain = guest.serial_plain();
        let ready = self.guest_ubuntu || serial_at_login(&plain) || guest.console_ready();
        let phase = if self.bridge_motion() {
            GuestPhase::Motion
        } else if ready {
            GuestPhase::Ubuntu
        } else {
            GuestPhase::Booting
        };
        (phase, serial, guest.ssh.clone())
    }

    fn bridge_motion(&self) -> bool {
        (0..JOINT_COUNT).any(|index| self.bridge.taken(index))
    }

    pub fn health(&self) -> Health {
        let snap = self.snapshot();
        let mut message = self.warning.clone();
        if snap.unmatched_can > 0 {
            push_warning(
                &mut message,
                format!("unmatched CAN frames: {}", snap.unmatched_can),
            );
        }
        if !self.circuit_detail.is_empty() {
            push_warning(&mut message, self.circuit_detail.clone());
        }
        if self.camera_status() == "unavailable" {
            push_warning(
                &mut message,
                "depth camera unavailable (need MuJoCo and robospace assets fetch roboto-origin)"
                    .into(),
            );
        }
        Health {
            ok: snap.circuit_backend != "ngspice-error",
            plant: snap.plant,
            circuit_backend: snap.circuit_backend,
            guest: snap.guest,
            ngspice: robospace_spice::available(),
            message,
        }
    }

    /// Full serial tail for one-shot `GET /api/snapshot`. The stream uses
    /// [`Self::snapshot_after`] so an unchanged tail is not rebroadcast.
    pub fn snapshot_after(&self, last_seq: Option<u64>) -> Snapshot {
        let mut snap = self.snapshot();
        if last_seq == Some(snap.serial_seq) {
            snap.serial_tail.clear();
        }
        snap
    }

    pub fn board_up(&mut self) -> Result<()> {
        if self.guest.is_some() {
            return Ok(());
        }
        let guest = self
            .system
            .boards
            .iter()
            .find_map(|board| board.guest.clone())
            .ok_or_else(|| Error::Board("no board defines a guest Ubuntu".into()))?;
        self.guest = Some(GuestProcess::spawn(
            &guest,
            self.system.motion.bridge.can_port,
            self.system.motion.bridge.imu_port,
            self.system.motion.bridge.joy_port,
            self.system.motion.bridge.depth_port,
        )?);
        self.guest_ubuntu = false;
        if self.paused {
            if let Err(error) = self.guest.as_mut().unwrap().pause() {
                self.board_down();
                return Err(error);
            }
        }
        Ok(())
    }

    pub fn board_down(&mut self) {
        if let Some(mut guest) = self.guest.take() {
            guest.stop();
        }
        self.guest_ubuntu = false;
    }

    pub fn pause(&mut self) -> Result<()> {
        if self.paused {
            return Ok(());
        }
        if let Some(guest) = self.guest.as_mut() {
            if guest.running() {
                guest.pause()?;
            }
        }
        self.paused = true;
        self.publish_depth();
        Ok(())
    }

    pub fn resume(&mut self) -> Result<()> {
        if !self.paused {
            return Ok(());
        }
        if let Some(guest) = self.guest.as_mut() {
            if guest.running() {
                guest.resume()?;
            }
        }
        self.paused = false;
        self.publish_depth();
        Ok(())
    }

    pub fn board_exec(&self, command: &str) -> Result<()> {
        let guest = self
            .system
            .boards
            .iter()
            .find_map(|board| board.guest.clone())
            .ok_or_else(|| Error::Board("no board defines a guest Ubuntu".into()))?;
        guest::ssh_exec(&guest, command)
    }

    pub fn board_serial(&mut self, data: &str) -> Result<()> {
        let guest = self
            .guest
            .as_mut()
            .ok_or_else(|| Error::Board("guest Ubuntu is off".into()))?;
        guest.write_serial(data)
    }

    pub fn resize_target(&self) -> Result<crate::model::GuestConfig> {
        if self.guest.is_none() {
            return Err(Error::Board("guest Ubuntu is off".into()));
        }
        self.exec_target()
    }

    pub fn exec_target(&self) -> Result<crate::model::GuestConfig> {
        self.system
            .boards
            .iter()
            .find_map(|board| board.guest.clone())
            .ok_or_else(|| Error::Board("no board defines a guest Ubuntu".into()))
    }

    pub fn board_resize(&self, rows: u16, cols: u16) -> Result<()> {
        let guest = self.resize_target()?;
        guest::resize_serial(&guest, rows, cols)
    }

    pub fn rate_hz(&self) -> u32 {
        self.system.motion.rate_hz
    }

    pub fn joy(&self) -> Arc<JoyBridge> {
        Arc::clone(&self.joy)
    }

    #[cfg(test)]
    pub fn set_js_dir_for_test(&self, path: std::path::PathBuf) {
        self.joy.set_js_dir_for_test(path);
    }

    #[cfg(test)]
    pub fn set_voltage_for_test(&mut self, node: &str, voltage: f64) {
        self.circuit_backend = "ngspice".into();
        self.voltages.insert(node.into(), voltage);
        self.publish_imu();
        if !self.camera_powered() {
            self.refresh_depth_status();
        }
        self.publish_depth();
    }

    #[cfg(test)]
    pub fn vin5v_node_for_test(&self) -> Option<String> {
        self.elaborated.probes.iter().find_map(|probe| {
            if probe.module.as_deref() == Some("rdk_x5") && probe.rail.as_deref() == Some("vin5v") {
                probe.node.clone()
            } else {
                None
            }
        })
    }

    pub fn inject_joy(&self, frame: JoyFrame) {
        self.joy.inject(frame);
    }

    pub fn inject_for_test(&self, channel: u8, id: u16, data: [u8; 8]) {
        self.bridge.inject(channel, id, data);
    }

    pub fn stage_for_test(&self, index: usize, command: crate::dm::MitCommand, from_board: bool) {
        self.bridge.stage_for_test(index, command, from_board);
    }

    pub fn doctor_lines(&self) -> Vec<String> {
        let mut lines = vec![
            format!("plant: {}", self.plant.kind()),
            format!("circuit: {}", self.circuit_backend),
            format!("can path: {}", self.elaborated.scene.can_path),
            format!(
                "joy bridge: TCP {}:{}",
                self.bridge_host, self.system.motion.bridge.joy_port
            ),
            format!(
                "depth bridge: TCP {}:{}",
                self.bridge_host, self.system.motion.bridge.depth_port
            ),
            format!("depth camera: {}", self.camera_status()),
            format!("unmatched CAN frames: {}", self.bridge.unmatched()),
            {
                let (mos, rotor) = self.bridge.peak_temps();
                format!(
                    "feedback temperatures: thermal model, ambient {}/{} C, peak {mos}/{rotor} C",
                    crate::dm::IDLE_MOS_TEMP_C,
                    crate::dm::IDLE_ROTOR_TEMP_C
                )
            },
            match self.joy.host_device() {
                Some(path) => format!("host gamepad: {}", path.display()),
                None => {
                    "host gamepad: none (the page can still read a pad on the operator computer)"
                        .into()
                }
            },
            format!(
                "ngspice: {}",
                if robospace_spice::available() {
                    "found"
                } else {
                    "missing (apt install libngspice0)"
                }
            ),
        ];
        if !self.warning.is_empty() {
            lines.push(self.warning.clone());
        }
        let probes = [
            (
                "CAN",
                self.system.motion.bridge.can_port,
                self._can_thread.is_none(),
            ),
            (
                "IMU",
                self.system.motion.bridge.imu_port,
                self._imu_thread.is_none(),
            ),
            (
                "joy",
                self.system.motion.bridge.joy_port,
                self._joy_thread.is_none(),
            ),
            (
                "depth",
                self.system.motion.bridge.depth_port,
                self._depth_thread.is_none(),
            ),
        ];
        for (name, port, idle) in probes {
            if idle && TcpListener::bind((self.bridge_host.as_str(), port)).is_err() {
                lines.push(format!(
                    "{name} bridge {}:{} is already bound",
                    self.bridge_host, port
                ));
            }
        }
        let missing = assets::missing();
        if missing.is_empty() {
            lines.push(format!(
                "roboto-origin assets: verified at {}",
                assets::cache_dir().display()
            ));
        } else {
            lines.push(format!(
                "roboto-origin assets: {} files missing (`robospace assets fetch roboto-origin`)",
                missing.len()
            ));
        }
        let boards = assets::missing_boards();
        if boards.is_empty() {
            lines.push(format!(
                "board models: verified at {}",
                assets::board_cache_dir().display()
            ));
        } else {
            lines.push(format!(
                "board models: {} files missing (`robospace assets fetch boards`)",
                boards.len()
            ));
        }
        let tools = guest::missing_tools();
        if tools.is_empty() {
            lines.push("rdk x5 ubuntu guest: qemu and image are present".into());
        } else {
            lines.push(format!("rdk x5 ubuntu guest missing: {}", tools.join("; ")));
        }
        if let Some(guest_cfg) = self
            .system
            .boards
            .iter()
            .find_map(|board| board.guest.as_ref())
        {
            lines.push(guest::cpu_doctor_line(&guest_cfg.cpu));
            lines.push(
                "guest CAN: cloud-init installs linux-modules-extra so kvaser_pci can bind can0-can3"
                    .into(),
            );
            if self.guest.is_some() {
                lines.push(
                    "guest CAN bridge: host is listening; can0-can3 appear after the guest loads kvaser_pci"
                        .into(),
                );
            }
            lines.push(format!("guest ssh port: {}", guest_cfg.ssh_port));
        }
        if !self.circuit_detail.is_empty() {
            lines.push(format!("circuit detail: {}", self.circuit_detail));
        }
        lines
    }
}

fn apply_board_models(scene: &mut crate::protocol::Scene) {
    let mut wanted = 0;
    let mut present = 0;
    for module in &mut scene.modules {
        let Some(name) = assets::board_model_name(&module.id) else {
            continue;
        };
        wanted += 1;
        if assets::resolve(&format!("boards/{name}")).is_some() {
            module.model_url = Some(format!("/api/assets/boards/{name}"));
            present += 1;
        }
    }
    scene.board_models = if wanted > 0 && present == wanted {
        "loaded"
    } else if present > 0 {
        "partial"
    } else {
        "approximate"
    }
    .into();
}

fn mesh_views(bodies: &[BodyNode]) -> Vec<crate::protocol::MeshView> {
    bodies
        .iter()
        .filter_map(|body| {
            let mesh = body.mesh.as_ref()?;
            let url = if let Some(asset) = &body.asset {
                format!("/api/assets/{asset}")
            } else {
                format!("/api/assets/meshes/{mesh}.STL")
            };
            Some(crate::protocol::MeshView {
                body: body.name.clone(),
                url,
                scale: body.scale,
                kind: body.kind.clone(),
            })
        })
        .collect()
}

fn bodies_from(xml: &str, present: bool) -> Vec<BodyNode> {
    let mut nodes = if !present {
        fk::builtin_skeleton()
    } else {
        let parsed = fk::parse_mjcf_bodies(xml);
        if parsed.iter().any(|node| node.joint.is_some()) {
            parsed
        } else {
            fk::builtin_skeleton()
        }
    };
    crate::visual::attach(&mut nodes);
    nodes
}

fn spice_key(name: &str) -> String {
    name.chars()
        .map(|ch| {
            if ch.is_ascii_alphanumeric() {
                ch.to_ascii_lowercase()
            } else {
                '_'
            }
        })
        .collect()
}

fn serial_seq(serial: &str) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    serial.hash(&mut hasher);
    hasher.finish()
}

fn serial_at_login(plain: &str) -> bool {
    plain
        .trim_end()
        .rsplit('\n')
        .next()
        .unwrap_or("")
        .trim_end()
        .ends_with("login:")
}

fn push_warning(warning: &mut String, line: String) {
    if warning.is_empty() {
        *warning = line;
    } else {
        warning.push_str("; ");
        warning.push_str(&line);
    }
}

fn imu_period_ms(system: &LoadedSystem) -> u64 {
    let rate = system
        .boards
        .iter()
        .find_map(|board| board.guest.as_ref().map(|guest| guest.imu.rate_hz))
        .or_else(|| system.motion.imu.as_ref().map(|imu| imu.rate_hz))
        .unwrap_or(500)
        .max(1);
    (1000 / u64::from(rate)).max(1)
}

fn listen_depth(host: &str, port: u16, sample: Arc<Mutex<DepthShare>>) -> Option<JoinHandle<()>> {
    let listener = TcpListener::bind((host, port)).ok()?;
    Some(std::thread::spawn(move || {
        while let Ok((stream, _)) = listener.accept() {
            let sample = Arc::clone(&sample);
            std::thread::spawn(move || depth_client(stream, sample));
        }
    }))
}

fn depth_client(mut stream: TcpStream, sample: Arc<Mutex<DepthShare>>) {
    use std::io::Write;
    let _ = stream.set_nodelay(true);
    loop {
        let share = sample.lock().expect("depth").clone();
        if share.emit {
            let bytes = crate::depth::encode(&share.frame);
            if stream.write_all(&bytes).is_err() {
                break;
            }
        }
        std::thread::sleep(Duration::from_millis(20));
    }
}

fn listen_imu(
    host: &str,
    port: u16,
    sample: Arc<Mutex<ImuShare>>,
    bridge: Arc<CanBridge>,
    period_ms: u64,
) -> Option<JoinHandle<()>> {
    let listener = TcpListener::bind((host, port)).ok()?;
    Some(std::thread::spawn(move || {
        while let Ok((stream, _)) = listener.accept() {
            let sample = Arc::clone(&sample);
            let _bridge = Arc::clone(&bridge);
            std::thread::spawn(move || imu_client(stream, sample, period_ms));
        }
    }))
}

fn imu_client(mut stream: TcpStream, sample: Arc<Mutex<ImuShare>>, period_ms: u64) {
    use std::io::Write;
    let _ = stream.set_nodelay(true);
    loop {
        let share = *sample.lock().expect("imu");
        if share.emit {
            let frame = imu::encode_hi91(imu::Hi91Sample {
                gyro: share.sample.gyro,
                accel: share.sample.accel,
                quat: share.sample.quat,
                system_time_ms: share.system_time_ms,
            });
            if stream.write_all(&frame).is_err() {
                break;
            }
        }
        std::thread::sleep(Duration::from_millis(period_ms));
    }
}

pub fn knee_index() -> usize {
    joint_index("left_knee_joint").unwrap_or(3)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dm::MitCommand;
    use crate::model::{load_system, MotionSource, Winding};
    use crate::protocol::GuestPhase;
    use std::net::TcpStream;
    use std::path::PathBuf;

    fn config() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../configs/default.yaml")
    }

    fn temp(name: &str) -> PathBuf {
        let path = std::env::temp_dir().join(format!(
            "robospace-engine-{name}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&path).unwrap();
        path
    }

    struct Reset;
    impl Drop for Reset {
        fn drop(&mut self) {
            assets::set_cache_root_for_test(None);
            assets::set_board_cache_root_for_test(None);
            guest::set_board_root_for_test(None);
            guest::set_path_override_for_test(None);
            guest::set_firmware_override_for_test(None);
            guest::set_kill_bin_for_test(None);
            robospace_spice::set_library_override(None);
        }
    }

    fn hinge_xml() -> String {
        let mut bodies = String::new();
        let mut motors = String::new();
        let mut meshes = String::new();
        for name in crate::joints::JOINT_NAMES {
            // Sphere geoms keep MuJoCo loadable; mesh geoms make scene() emit
            // `/api/assets/meshes/*.STL` the same way the cached rpo.xml does.
            bodies.push_str(&format!(
                "<body name=\"{name}_link\" pos=\"0 0 0.02\"><joint name=\"{name}\" type=\"hinge\" axis=\"0 1 0\"/><geom type=\"sphere\" size=\"0.01\" mass=\"0.1\"/><geom type=\"mesh\" mesh=\"{name}_link\"/></body>"
            ));
            motors.push_str(&format!("<motor name=\"{name}\" joint=\"{name}\"/>"));
            meshes.push_str(&format!(
                "<mesh name=\"{name}_link\" vertex=\"0 0 0  0.01 0 0  0 0.01 0  0 0 0.01\"/>"
            ));
        }
        format!(
            "<mujoco><option timestep=\"0.002\"/><asset>{meshes}</asset><worldbody><body name=\"root\" pos=\"0 0 0.5\">{bodies}</body></worldbody><actuator>{motors}</actuator></mujoco>"
        )
    }

    fn executable(dir: &std::path::Path, name: &str, body: &str) {
        let path = dir.join(name);
        std::fs::write(&path, body).unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mut permissions = std::fs::metadata(&path).unwrap().permissions();
            permissions.set_mode(0o755);
            std::fs::set_permissions(&path, permissions).unwrap();
        }
    }

    #[test]
    fn bodies_fall_back_when_the_mjcf_has_no_joint() {
        assert!(!bodies_from("", false).is_empty());
        assert!(bodies_from("<body name=\"a\" pos=\"0 0 1\"></body>", true)
            .iter()
            .any(|node| node.joint.is_some()));
        let parsed = bodies_from(
            "<body name=\"thigh\" pos=\"0 0 1\"><joint name=\"left_knee_joint\" type=\"hinge\" axis=\"0 1 0\"/></body>",
            true,
        );
        assert_eq!(parsed.len(), 1);
        assert_eq!(knee_index(), joint_index("left_knee_joint").unwrap());
        let views = mesh_views(&[
            {
                let mut node = BodyNode::plain("thigh");
                node.mesh = Some("left_knee_link".into());
                node
            },
            BodyNode::plain("pelvis"),
            {
                let mut node = BodyNode::plain("neck_link");
                node.mesh = Some("appearance/neck.STL".into());
                node.asset = Some("appearance/neck.STL".into());
                node.scale = 0.001;
                node
            },
        ]);
        assert_eq!(views.len(), 2);
        assert!(views[0].url.ends_with("left_knee_link.STL"));
        assert!(views[1].url.ends_with("appearance/neck.STL"));
        assert!((views[1].scale - 0.001).abs() < 1e-9);
    }

    #[test]
    fn open_reports_an_elaborate_error() {
        let mut system = load_system(&config()).unwrap();
        system.boards.clear();
        assert!(Engine::open(system, false).is_err());
    }

    #[test]
    fn motor_rail_voltage_is_absent_without_a_matching_board_or_probe() {
        let mut engine = Engine::open(load_system(&config()).unwrap(), false).unwrap();
        engine.circuit_backend = "ngspice".into();
        engine.elaborated.scene.can_path = "missing-board".into();
        assert!(engine.motor_rail_voltage().is_none());
        engine.elaborated.scene.can_path = "tri_one".into();
        engine.elaborated.probes.clear();
        assert!(engine.motor_rail_voltage().is_none());
    }

    #[test]
    fn scene_status_follows_the_cached_meshes() {
        let _reset = Reset;
        assets::set_cache_root_for_test(Some(temp("empty-meshes")));
        assets::set_board_cache_root_for_test(Some(temp("empty-boards")));
        let engine = Engine::open(load_system(&config()).unwrap(), false).unwrap();
        assert_eq!(engine.scene().mesh_status, "approximate");
        assert_eq!(engine.scene().board_models, "approximate");
        assert!(engine
            .scene()
            .modules
            .iter()
            .all(|module| module.model_url.is_none()));
        assert!(engine.scene().modules.iter().any(|module| {
            module.id == "rdk_x5" && module.slots.iter().any(|slot| slot.label == "HDMI")
        }));
        assert!(!engine.warning().is_empty());
        let snap = engine.snapshot();
        let pelvis = snap
            .bodies
            .iter()
            .find(|body| body.name == "pelvis")
            .expect("approximate skeleton pelvis");
        assert_eq!(snap.imu.position, pelvis.position);
        assert!(engine
            .doctor_lines()
            .iter()
            .any(|line| line.contains("missing")));
        assert!(engine
            .doctor_lines()
            .iter()
            .any(|line| line.contains("joy bridge")));
        assert!(engine.snapshot().joy.buttons.len() == 11);
        // GitHub runners can already have `/dev/input/js*`, so pin an empty
        // directory before asserting the no-pad doctor line.
        engine.set_js_dir_for_test(temp("js-empty"));
        assert!(engine
            .doctor_lines()
            .iter()
            .any(|line| line.contains("host gamepad: none")));
        let pads = temp("js-dir");
        std::fs::write(pads.join("js0"), []).unwrap();
        engine.set_js_dir_for_test(pads);
        assert!(engine
            .doctor_lines()
            .iter()
            .any(|line| line.contains("host gamepad:") && !line.contains("none")));
        engine.health();
        engine.inject_for_test(0, 0x7FF, [0; 8]);
        assert_eq!(engine.snapshot().unmatched_can, 1);
        assert!(engine.health().message.contains("unmatched CAN"));
        assert!(engine
            .doctor_lines()
            .iter()
            .any(|line| line.contains("unmatched CAN frames: 1")));
        assert!(engine
            .doctor_lines()
            .iter()
            .any(|line| line.contains("thermal model")));

        let held_can = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let held_imu = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let held_joy = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let held_depth = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let mut busy = load_system(&config()).unwrap();
        busy.motion.bridge.can_port = held_can.local_addr().unwrap().port();
        busy.motion.bridge.imu_port = held_imu.local_addr().unwrap().port();
        busy.motion.bridge.joy_port = held_joy.local_addr().unwrap().port();
        busy.motion.bridge.depth_port = held_depth.local_addr().unwrap().port();
        let blocked = Engine::open(busy, true).unwrap();
        assert!(blocked.warning().contains("CAN bridge"));
        assert!(blocked.warning().contains("IMU bridge"));
        assert!(blocked.warning().contains("joy bridge"));
        assert!(blocked.warning().contains("depth bridge"));
        assert!(blocked.warning().contains("; "));
        assert!(blocked.health().message.contains("; "));
        assert!(blocked
            .doctor_lines()
            .iter()
            .any(|line| line.contains("already bound")));
        drop(held_can);
        drop(held_imu);
        drop(held_joy);
        drop(held_depth);

        let mut idle = load_system(&config()).unwrap();
        let idle_ports = TcpListenerPort::reserve(4);
        idle.motion.bridge.can_port = idle_ports[0];
        idle.motion.bridge.imu_port = idle_ports[1];
        idle.motion.bridge.joy_port = idle_ports[2];
        idle.motion.bridge.depth_port = idle_ports[3];
        let probe = Engine::open(idle, false).unwrap();
        assert!(!probe
            .doctor_lines()
            .iter()
            .any(|line| line.contains("already bound")));

        let root = temp("partial");
        assets::set_cache_root_for_test(Some(root.clone()));
        let mjcf = root.join("mjcf/rpo.xml");
        std::fs::create_dir_all(mjcf.parent().unwrap()).unwrap();
        std::fs::write(&mjcf, hinge_xml()).unwrap();
        let partial = Engine::open(load_system(&config()).unwrap(), false).unwrap();
        assert_eq!(partial.scene().mesh_status, "partial");
        assert!(partial.warning().is_empty());

        for relative in assets::missing() {
            let path = root.join(relative);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, b"x").unwrap();
        }
        std::fs::write(&mjcf, hinge_xml()).unwrap();
        let loaded = Engine::open(load_system(&config()).unwrap(), false).unwrap();
        assert_eq!(loaded.scene().mesh_status, "loaded");
        assert!(loaded
            .scene()
            .meshes
            .iter()
            .any(|mesh| mesh.url.ends_with("left_knee_joint_link.STL")));
        assert!(loaded
            .snapshot()
            .bodies
            .iter()
            .any(|body| body.name.contains("left_knee")));
        let board = temp("tools");
        let bin = board.join("bin");
        std::fs::create_dir_all(&bin).unwrap();
        for name in [
            "qemu-system-aarch64",
            "qemu-img",
            "cloud-localds",
            "ssh",
            "ssh-keygen",
        ] {
            executable(&bin, name, "#!/bin/sh\nexit 0\n");
        }
        std::fs::write(board.join("jammy-server-cloudimg-arm64.img"), b"img").unwrap();
        std::fs::write(board.join("fw.fd"), b"fw").unwrap();
        guest::set_board_root_for_test(Some(board.clone()));
        guest::set_path_override_for_test(Some(bin.into()));
        guest::set_firmware_override_for_test(Some(board.join("fw.fd")));
        let lines = loaded.doctor_lines();
        assert!(lines.iter().any(|line| line.contains("verified")));
        assert!(lines.iter().any(|line| line.contains("present")));
        assert_eq!(loaded.scene().board_models, "approximate");
        let boards = temp("board-models");
        assets::set_board_cache_root_for_test(Some(boards.clone()));
        std::fs::write(boards.join("rdk_x5.stp"), b"step").unwrap();
        let partial_boards = loaded.scene();
        assert_eq!(partial_boards.board_models, "partial");
        assert!(partial_boards
            .modules
            .iter()
            .any(|module| module.id == "rdk_x5"
                && module.model_url.as_deref() == Some("/api/assets/boards/rdk_x5.stp")));
        assert!(partial_boards
            .modules
            .iter()
            .any(|module| module.id == "tri_one" && module.model_url.is_none()));
        std::fs::write(boards.join("tri_one.step"), b"step").unwrap();
        let ready = loaded.scene();
        assert_eq!(ready.board_models, "loaded");
        assert!(ready
            .modules
            .iter()
            .any(|module| module.id == "battery" && module.model_url.is_none()));
        assert!(loaded
            .doctor_lines()
            .iter()
            .any(|line| line.contains("board models: verified")));
    }

    #[test]
    fn ticks_use_ngspice_current_and_clamp_the_winding_voltage() {
        let _reset = Reset;
        let _guard = robospace_spice::test_guard();
        let mock = robospace_spice::compile_mock_library().unwrap();
        robospace_spice::set_library_override(Some(mock));
        std::fs::write(robospace_spice::mock_mode_path(), "ok\n").unwrap();
        let ports = TcpListenerPort::reserve(4);
        let can = ports[0];
        let imu = ports[1];
        let joy = ports[2];
        let mut system = load_system(&config()).unwrap();
        system.motion.bridge.can_port = can;
        system.motion.bridge.imu_port = imu;
        system.motion.bridge.joy_port = joy;
        system.motion.bridge.depth_port = ports[3];
        system.circuit.windings.push(Winding {
            joint: "left_knee_joint".into(),
            resistance_ohm: 0.4,
            inductance_h: 0.001,
            ke_v_s_per_rad: 0.05,
            kt_nm_per_a: 0.1,
            gear_ratio: 6.0,
            max_current_a: 20.0,
            kp_v: 1.0,
            source: "test".into(),
        });
        let mut engine = Engine::open(system, true).unwrap();
        let mut can_socket = TcpStream::connect(("127.0.0.1", can)).unwrap();
        can_socket
            .set_read_timeout(Some(Duration::from_millis(200)))
            .unwrap();
        let mut imu_socket = TcpStream::connect(("127.0.0.1", imu)).unwrap();
        imu_socket
            .set_read_timeout(Some(Duration::from_millis(200)))
            .unwrap();
        let mut joy_socket = TcpStream::connect(("127.0.0.1", joy)).unwrap();
        joy_socket
            .set_read_timeout(Some(Duration::from_millis(200)))
            .unwrap();
        engine.inject_joy(JoyFrame::idle());
        engine.tick();
        engine.tick();
        let joint = &engine.snapshot().joints[knee_index()];
        assert!(joint.current_a.unwrap_or(0.0).abs() > 0.1);
        assert_eq!(engine.snapshot().circuit_backend, "ngspice");
        engine.system.circuit.windings[0].max_current_a = 1e-6;
        engine.system.circuit.windings[0].kp_v = 1.0e6;
        engine.system.motion.rate_hz = 0;
        engine.system.motion.physics_hz = 0;
        engine.tick();
        engine.system.motion.physics_hz = 10;
        engine.system.motion.rate_hz = 100;
        engine.tick();
        engine.currents.clear();
        engine.tick();
        std::fs::write(robospace_spice::mock_mode_path(), "vecsome\n").unwrap();
        engine.tick();
        assert_eq!(engine.snapshot().circuit_backend, "ngspice");
        std::fs::write(robospace_spice::mock_mode_path(), "vecnull\n").unwrap();
        engine.tick();
        assert!(engine.snapshot().circuit_backend.contains("ngspice-error"));
        assert!(!engine.health().ok);
        assert!(engine
            .doctor_lines()
            .iter()
            .any(|line| line.contains("found")));
        std::fs::write(robospace_spice::mock_mode_path(), "cmd\n").unwrap();
        engine.system.circuit.windings[0].resistance_ohm = 0.5;
        engine.tick();
        assert!(engine.snapshot().circuit_backend.contains("ngspice-error"));
        robospace_spice::set_library_override(Some(PathBuf::new()));
        engine.tick();
        assert_eq!(engine.snapshot().circuit_backend, "ngspice-missing");
        let _ = std::io::Read::read(&mut can_socket, &mut [0u8; 8]);
        let _ = std::io::Read::read(&mut imu_socket, &mut [0u8; 8]);
        let _ = std::io::Read::read(&mut joy_socket, &mut [0u8; 14]);
        assert_eq!(engine.joy().state().buttons.len(), 11);
        engine.system.motion.source = MotionSource::Builtin;
        engine.inject_for_test(0, crate::joints::motor_id(0), [1, 2, 3, 4, 5, 6, 7, 8]);
        engine.tick();
        assert_eq!(engine.snapshot().joints[0].owner, "hold");
        engine.system.motion.source = MotionSource::Board;
        engine.stage_for_test(
            0,
            MitCommand {
                position: 0.4,
                velocity: 0.0,
                kp: 80.0,
                kd: 1.0,
                torque: 0.0,
            },
            true,
        );
        engine.tick();
        assert_eq!(engine.snapshot().joints[0].owner, "hold");
        engine.stage_for_test(
            0,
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
        assert_eq!(engine.snapshot().joints[0].owner, "hold");
    }

    struct TcpListenerPort;
    impl TcpListenerPort {
        fn reserve(count: usize) -> Vec<u16> {
            let held: Vec<_> = (0..count)
                .map(|_| std::net::TcpListener::bind("127.0.0.1:0").unwrap())
                .collect();
            held.iter()
                .map(|listener| listener.local_addr().unwrap().port())
                .collect()
        }
    }

    #[test]
    fn board_power_moves_from_booting_to_motion() {
        let _reset = Reset;
        let root = temp("guest");
        let bin = root.join("bin");
        std::fs::create_dir_all(&bin).unwrap();
        executable(&bin, "qemu-system-aarch64", "#!/bin/sh\nsleep 2\n");
        executable(
            &bin,
            "qemu-img",
            "#!/bin/sh\nif [ \"$1\" = \"info\" ]; then echo '{\"virtual-size\": 17179869184}'; exit 0; fi\nexit 0\n",
        );
        executable(
            &bin,
            "cloud-localds",
            "#!/bin/sh\ncp \"$2\" \"$1\"\nexit 0\n",
        );
        executable(
            &bin,
            "ssh-keygen",
            "#!/bin/sh\nwhile [ \"$1\" != \"-f\" ] && [ $# -gt 0 ]; do shift; done\nshift\ntouch \"$1\"\necho key > \"$1.pub\"\nexit 0\n",
        );
        executable(
            &bin,
            "ssh",
            "#!/bin/sh\ncode=$(cat \"$(dirname \"$0\")/ssh-code\")\nexit \"$code\"\n",
        );
        std::fs::write(bin.join("ssh-code"), b"0\n").unwrap();
        std::fs::write(root.join("jammy-server-cloudimg-arm64.img"), b"img").unwrap();
        std::fs::write(root.join("fw.fd"), b"fw").unwrap();
        guest::set_board_root_for_test(Some(root.clone()));
        guest::set_path_override_for_test(Some(bin.clone().into()));
        guest::set_firmware_override_for_test(Some(root.join("fw.fd")));

        let mut engine = Engine::open(load_system(&config()).unwrap(), false).unwrap();
        assert!(engine.rate_hz() > 0);
        engine.board_down();
        engine.board_up().unwrap();
        engine.tick();
        assert_eq!(engine.snapshot().guest, GuestPhase::Booting);
        engine.board_up().unwrap();
        engine.board_down();
        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nif [ \"$1\" = \"-cpu\" ]; then echo cortex-a72; exit 0; fi\necho 'Linux version 5.15.0 (Ubuntu 5.15.0-208.218-generic)'\necho '[    1.2] systemd[1]: Starting...'\nsleep 2\n",
        );
        engine.board_up().unwrap();
        std::thread::sleep(Duration::from_millis(80));
        engine.tick();
        assert_eq!(engine.snapshot().guest, GuestPhase::Booting);
        assert!(engine
            .doctor_lines()
            .iter()
            .any(|line| line.contains("can0-can3 appear after the guest loads kvaser_pci")));
        engine.board_down();
        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nprintf '\\033[32mUbuntu login:\\033[0m\\n' >&2\nwhile read -r line; do echo \"got:$line\"; done\n",
        );
        engine.board_up().unwrap();
        std::thread::sleep(Duration::from_millis(80));
        engine.tick();
        let mut booted = engine.snapshot();
        for _ in 0..20 {
            std::thread::sleep(Duration::from_millis(20));
            engine.tick();
            let next = engine.snapshot();
            if next.serial_seq == booted.serial_seq && next.guest == GuestPhase::Ubuntu {
                booted = next;
                break;
            }
            booted = next;
        }
        assert_eq!(booted.guest, GuestPhase::Ubuntu);
        assert!(
            booted.serial_tail.contains("\u{1b}[32mUbuntu login:"),
            "snapshot keeps raw TTY bytes: {}",
            booted.serial_tail
        );
        let held = engine.snapshot_after(Some(booted.serial_seq));
        assert!(
            held.serial_tail.is_empty(),
            "unchanged serial stays off the snapshot: {}",
            held.serial_tail
        );
        assert_eq!(engine.snapshot_after(None).serial_tail, booted.serial_tail);
        engine.board_serial("pwd\n").unwrap();
        engine.board_resize(17, 77).unwrap();
        assert!(engine.board_resize(1, 77).is_err());
        let saved_guests: Vec<_> = engine
            .system
            .boards
            .iter()
            .map(|board| board.guest.clone())
            .collect();
        for board in &mut engine.system.boards {
            board.guest = None;
        }
        assert!(engine
            .resize_target()
            .unwrap_err()
            .to_string()
            .contains("no board"));
        for (board, guest) in engine.system.boards.iter_mut().zip(saved_guests) {
            board.guest = guest;
        }
        std::thread::sleep(Duration::from_millis(80));
        engine.tick();
        assert!(
            engine.snapshot().serial_tail.contains("got:pwd"),
            "serial {}",
            engine.snapshot().serial_tail
        );
        engine.inject_for_test(
            0,
            crate::joints::motor_id(knee_index()),
            crate::dm::CMD_ENABLE,
        );
        engine.inject_for_test(
            0,
            crate::joints::motor_id(knee_index()),
            [1, 2, 3, 4, 5, 6, 7, 8],
        );
        assert_eq!(engine.snapshot().guest, GuestPhase::Motion);
        engine.board_exec("true").unwrap();
        std::fs::write(bin.join("ssh-code"), b"1\n").unwrap();
        assert!(engine.board_exec("false").is_err());
        assert!(engine.board_resize(17, 77).is_err());
        engine.board_down();
        engine.board_down();
        assert!(engine.board_serial("id\n").is_err());
        assert!(engine.board_resize(17, 77).is_err());
        assert!(engine.resize_target().is_err());

        engine.pause().unwrap();
        engine.pause().unwrap();
        assert!(engine.snapshot().paused);
        let frozen = engine.snapshot().t;
        engine.tick();
        assert_eq!(engine.snapshot().t, frozen);
        engine.board_up().unwrap();
        engine.tick();
        assert_ne!(engine.snapshot().guest, GuestPhase::Off);
        assert_eq!(engine.snapshot().t, frozen);
        engine.resume().unwrap();
        engine.resume().unwrap();
        assert!(!engine.snapshot().paused);
        engine.tick();
        assert!(engine.snapshot().t > frozen);
        engine.pause().unwrap();
        engine.tick();
        engine.resume().unwrap();
        guest::set_kill_bin_for_test(Some(bin.join("missing-kill")));
        assert!(engine.pause().is_err());
        assert!(!engine.snapshot().paused);
        engine.board_down();
        engine.pause().unwrap();
        guest::set_kill_bin_for_test(Some(bin.join("missing-kill")));
        assert!(engine.board_up().is_err());
        assert_eq!(engine.snapshot().guest, GuestPhase::Off);
        guest::set_kill_bin_for_test(None);
        engine.board_up().unwrap();
        engine.resume().unwrap();
        engine.pause().unwrap();
        guest::set_kill_bin_for_test(Some(bin.join("missing-kill")));
        assert!(engine.resume().is_err());
        assert!(engine.snapshot().paused);
        guest::set_kill_bin_for_test(None);
        engine.resume().unwrap();
        engine.board_down();

        for board in &mut engine.system.boards {
            board.guest = None;
        }
        assert!(!engine
            .doctor_lines()
            .iter()
            .any(|line| line.contains("guest cpu:")));
        assert!(engine.board_up().is_err());
        assert!(engine.board_exec("true").is_err());
        assert!(engine.resize_target().is_err());
    }

    #[test]
    fn missing_backends_and_a_dead_guest_are_reported() {
        let _reset = Reset;
        let _guard = robospace_spice::test_guard();
        robospace_spice::set_library_override(Some(PathBuf::new()));
        guest::set_path_override_for_test(Some(temp("no-qemu").into()));
        let mut engine = Engine::open(load_system(&config()).unwrap(), false).unwrap();
        assert_eq!(engine.snapshot().circuit_backend, "ngspice-missing");
        assert!(engine.health().ok);
        assert!(engine
            .doctor_lines()
            .iter()
            .any(|line| line.contains("missing (apt install libngspice0)")));
        assert!(engine
            .doctor_lines()
            .iter()
            .any(|line| line.contains("rdk x5 ubuntu guest missing")));
        robospace_spice::set_library_override(None);

        let root = temp("dead-guest");
        let bin = root.join("bin");
        std::fs::create_dir_all(&bin).unwrap();
        executable(
            &bin,
            "qemu-system-aarch64",
            "#!/bin/sh\nif [ \"$1\" = \"-cpu\" ]; then echo cortex-a72; exit 0; fi\nexit 0\n",
        );
        executable(
            &bin,
            "qemu-img",
            "#!/bin/sh\nif [ \"$1\" = \"info\" ]; then echo '{\"virtual-size\": 17179869184}'; exit 0; fi\nexit 0\n",
        );
        executable(
            &bin,
            "cloud-localds",
            "#!/bin/sh\ncp \"$2\" \"$1\"\nexit 0\n",
        );
        executable(
            &bin,
            "ssh-keygen",
            "#!/bin/sh\nwhile [ \"$1\" != \"-f\" ] && [ $# -gt 0 ]; do shift; done\nshift\ntouch \"$1\"\necho key > \"$1.pub\"\nexit 0\n",
        );
        executable(&bin, "ssh", "#!/bin/sh\nexit 0\n");
        std::fs::write(root.join("jammy-server-cloudimg-arm64.img"), b"img").unwrap();
        std::fs::write(root.join("fw.fd"), b"fw").unwrap();
        guest::set_board_root_for_test(Some(root.clone()));
        guest::set_path_override_for_test(Some(bin.into()));
        guest::set_firmware_override_for_test(Some(root.join("fw.fd")));
        engine.board_up().unwrap();
        engine.board_serial("id\n").ok();
        std::thread::sleep(Duration::from_millis(80));
        engine.pause().unwrap();
        engine.resume().unwrap();
        engine.tick();
        assert_eq!(engine.snapshot().guest, GuestPhase::Off);
        engine.pause().unwrap();
        engine.tick();
        engine.resume().unwrap();
        engine.board_up().unwrap();
        std::thread::sleep(Duration::from_millis(80));
        engine.pause().unwrap();
        engine.tick();
        assert_eq!(engine.snapshot().guest, GuestPhase::Off);
        engine.resume().unwrap();
    }

    #[test]
    fn imu_bridge_emits_hi91_and_stops_when_rdk_five_volts_is_zero() {
        let mut system = load_system(&config()).unwrap();
        let ports = TcpListenerPort::reserve(4);
        system.motion.bridge.can_port = ports[0];
        system.motion.bridge.imu_port = ports[1];
        system.motion.bridge.joy_port = ports[2];
        system.motion.bridge.depth_port = ports[3];
        let imu_port = system.motion.bridge.imu_port;
        let mut engine = Engine::open(system, true).unwrap();
        engine.tick();
        let snap = engine.snapshot();
        assert_eq!(snap.imu.usb, "usb3_2");
        assert_eq!(snap.imu.status, "connected");
        assert!(snap.imu.quat[0].abs() > 0.5);
        let body = snap
            .bodies
            .iter()
            .find(|body| body.name == "base_link" || body.name == "pelvis")
            .expect("imu body");
        assert_eq!(snap.imu.position, body.position);

        let mut imu_socket = TcpStream::connect(("127.0.0.1", imu_port)).unwrap();
        imu_socket
            .set_read_timeout(Some(Duration::from_millis(400)))
            .unwrap();
        let mut frame = [0u8; crate::imu::FRAME_SIZE];
        std::io::Read::read_exact(&mut imu_socket, &mut frame).unwrap();
        assert_eq!(&frame[0..2], &[0x5A, 0xA5]);
        assert_eq!(u16::from_le_bytes([frame[2], frame[3]]), 76);
        assert_eq!(frame[6], 0x91);

        let node = engine.vin5v_node_for_test().expect("vin5v");
        engine.set_voltage_for_test(&node, 0.0);
        assert_eq!(engine.snapshot().imu.status, "unpowered");
        imu_socket
            .set_read_timeout(Some(Duration::from_millis(20)))
            .unwrap();
        let mut leftover = [0u8; 256];
        while std::io::Read::read(&mut imu_socket, &mut leftover).is_ok() {}
        imu_socket
            .set_read_timeout(Some(Duration::from_millis(40)))
            .unwrap();
        let stalled = std::io::Read::read(&mut imu_socket, &mut leftover);
        assert!(stalled.is_err());

        engine.circuit_backend = "ngspice-missing".into();
        engine.publish_imu();
        assert_eq!(engine.snapshot().imu.status, "connected");

        engine.circuit_backend = "ngspice".into();
        engine.elaborated.probes.clear();
        assert!(engine.rdk_vin5v().is_none());
        engine.voltages.clear();
        engine.publish_imu();
        assert_eq!(engine.snapshot().imu.status, "connected");

        for board in &mut engine.system.boards {
            board.guest = None;
        }
        engine.system.motion.imu = None;
        assert_eq!(engine.imu_usb(), "usb3_2");
        assert_eq!(imu_period_ms(&engine.system), 2);
        engine.system.motion.imu = Some(crate::model::ImuPort {
            baud: 921_600,
            device: "/dev/ttyUSB0".into(),
            usb: "usb3_2".into(),
            rate_hz: 250,
            source: "test".into(),
        });
        assert_eq!(engine.imu_usb(), "usb3_2");
        assert_eq!(imu_period_ms(&engine.system), 4);

        engine.bodies.clear();
        let empty = engine.snapshot().imu;
        assert_eq!(empty.position, [0.0, 0.0, 0.0]);
        engine.bodies.push(crate::fk::BodyNode::plain("other"));
        assert_eq!(engine.snapshot().imu.position, [0.0, 0.0, 0.0]);
    }

    #[test]
    fn camera_overlay_depth_and_usb_status_follow_power_pause_and_the_plant() {
        let _reset = Reset;
        assets::set_cache_root_for_test(Some(temp("depth-empty")));
        let mut engine = Engine::open(load_system(&config()).unwrap(), false).unwrap();
        let snap = engine.snapshot();
        assert_eq!(snap.joints.len(), 23);
        assert_eq!(snap.camera.usb, "usb3_3");
        assert!(snap
            .bodies
            .iter()
            .any(|body| body.name == "head_link" || body.name == "d435i_link"));
        assert!(engine
            .scene()
            .modules
            .iter()
            .any(|module| module.id == "rdk_x5"
                && module
                    .slots
                    .iter()
                    .any(|slot| slot.port_id == "usb3_3" && slot.layout_suffix.contains("D435i"))));
        assert_eq!(engine.scene().modules.len(), 3);
        assert!(engine
            .doctor_lines()
            .iter()
            .any(|line| line.contains("depth bridge")));
        assert!(engine
            .doctor_lines()
            .iter()
            .any(|line| line.contains("depth camera:")));
        assert_eq!(snap.camera.status, "unavailable");
        assert_eq!(engine.depth_frame().status, "unavailable");
        assert!(engine.health().message.contains("depth camera unavailable"));

        engine.system.motion.camera = None;
        assert_eq!(engine.snapshot().camera.status, "disconnected");
        assert_eq!(engine.camera_usb(), "usb3_3");
        engine.capture_depth();
        assert_eq!(engine.depth_frame().status, "disconnected");
        engine.system.motion.camera = load_system(&config()).unwrap().motion.camera;
        engine.bodies.clear();
        assert_eq!(engine.snapshot().camera.position, [0.0, 0.0, 0.0]);
        engine.bodies.push(crate::fk::BodyNode::plain("other"));
        let _ = engine.snapshot().camera;

        let node = engine.vin5v_node_for_test().expect("vin5v");
        engine.set_voltage_for_test(&node, 5.0);
        engine.set_voltage_for_test(&node, 0.0);
        assert_eq!(engine.snapshot().camera.status, "unpowered");
        assert_eq!(engine.depth_frame().status, "unpowered");
        engine.circuit_backend = "ngspice-missing".into();
        engine.publish_depth();

        let mut bare = load_system(&config()).unwrap();
        bare.motion.camera = None;
        let bare = Engine::open(bare, false).unwrap();
        assert_eq!(bare.snapshot().camera.status, "disconnected");

        let root = temp("depth-loaded");
        assets::set_cache_root_for_test(Some(root.clone()));
        let mjcf = root.join("mjcf/rpo.xml");
        std::fs::create_dir_all(mjcf.parent().unwrap()).unwrap();
        std::fs::write(&mjcf, hinge_xml()).unwrap();
        for relative in assets::missing() {
            let path = root.join(relative);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, b"x").unwrap();
        }
        std::fs::write(&mjcf, hinge_xml()).unwrap();
        let mut loaded_system = load_system(&config()).unwrap();
        let camera = loaded_system.motion.camera.as_mut().unwrap();
        camera.width = 8;
        camera.height = 6;
        let mut loaded = Engine::open(loaded_system, false).unwrap();
        loaded.capture_depth();
        #[cfg(feature = "mujoco")]
        {
            assert_eq!(loaded.snapshot().camera.status, "online");
            assert_eq!(loaded.depth_frame().status, "online");
            assert_eq!(loaded.depth_frame().width, 8);
            assert_eq!(loaded.depth_frame().millimetres.len(), 8 * 6);
            let seq = loaded.depth_frame().seq;
            loaded.pause().unwrap();
            loaded.capture_depth();
            loaded.tick();
            assert_eq!(loaded.depth_frame().seq, seq);
            loaded.resume().unwrap();
            loaded.capture_depth();
            assert!(loaded.depth_frame().seq > seq);
        }
        #[cfg(not(feature = "mujoco"))]
        {
            assert_eq!(loaded.snapshot().camera.status, "unavailable");
            loaded.pause().unwrap();
            loaded.capture_depth();
            loaded.resume().unwrap();
        }

        let mut live_system = load_system(&config()).unwrap();
        let live_ports = TcpListenerPort::reserve(4);
        live_system.motion.bridge.can_port = live_ports[0];
        live_system.motion.bridge.imu_port = live_ports[1];
        live_system.motion.bridge.joy_port = live_ports[2];
        live_system.motion.bridge.depth_port = live_ports[3];
        let camera = live_system.motion.camera.as_mut().unwrap();
        camera.width = 8;
        camera.height = 6;
        let depth_port = live_system.motion.bridge.depth_port;
        let mut live = Engine::open(live_system, true).unwrap();
        live.tick();
        live.tick();
        let mut depth_socket = TcpStream::connect(("127.0.0.1", depth_port)).unwrap();
        depth_socket
            .set_read_timeout(Some(Duration::from_millis(80)))
            .unwrap();
        let mut header = [0u8; 12];
        let read = std::io::Read::read(&mut depth_socket, &mut header);
        #[cfg(feature = "mujoco")]
        assert!(read.unwrap_or(0) > 0);
        #[cfg(not(feature = "mujoco"))]
        let _ = read;
        std::thread::sleep(Duration::from_millis(40));
        drop(depth_socket);
        std::thread::sleep(Duration::from_millis(40));
        let vin = live.vin5v_node_for_test().expect("vin5v");
        live.set_voltage_for_test(&vin, 0.0);
        assert_eq!(live.snapshot().camera.status, "unpowered");
        let mut idle = TcpStream::connect(("127.0.0.1", depth_port)).unwrap();
        idle.set_read_timeout(Some(Duration::from_millis(40)))
            .unwrap();
        std::thread::sleep(Duration::from_millis(40));
        let mut quiet = [0u8; 12];
        assert!(std::io::Read::read(&mut idle, &mut quiet).is_err());
        drop(idle);

        let mut moved = load_system(&config()).unwrap();
        moved.motion.camera.as_mut().unwrap().usb = "usb3_4".into();
        let moved = Engine::open(moved, false).unwrap();
        assert_eq!(moved.snapshot().camera.usb, "usb3_4");
        assert!(moved.scene().modules.iter().any(|module| module
            .slots
            .iter()
            .any(|slot| slot.port_id == "usb3_4" && slot.layout_suffix.contains("D435i"))));
        assert!(moved.scene().modules.iter().all(|module| module
            .slots
            .iter()
            .all(|slot| slot.port_id != "usb3_3" || !slot.layout_suffix.contains("D435i"))));
    }
}
