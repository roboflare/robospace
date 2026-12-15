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
use crate::model::{LoadedSystem, MotionSource, Winding};
use crate::plant::Plant;
use crate::protocol::{
    GuestPhase, Health, JointState, NodeState, Snapshot, WireState, SCHEMA_VERSION,
};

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
    warning: String,
    guest: Option<GuestProcess>,
    _can_thread: Option<JoinHandle<()>>,
    imu: Arc<Mutex<([f32; 3], [f32; 3])>>,
    _imu_thread: Option<JoinHandle<()>>,
    winding_current: HashMap<String, f32>,
    pending_external: Option<HashMap<String, f64>>,
}

impl Engine {
    pub fn open(system: LoadedSystem, listen: bool) -> Result<Self> {
        let elaborated = elaborate::elaborate(
            &system.boards,
            &system.circuit.feeds,
            &system.circuit.links,
            &system.circuit.windings,
        )?;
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

        let bodies = if mjcf.is_file() {
            let xml = std::fs::read_to_string(&mjcf).unwrap_or_default();
            let parsed = fk::parse_mjcf_bodies(&xml);
            if parsed.iter().any(|node| node.joint.is_some()) {
                parsed
            } else {
                fk::builtin_skeleton()
            }
        } else {
            fk::builtin_skeleton()
        };

        let bridge = CanBridge::new();
        let can_thread = if listen {
            bridge.listen(system.motion.bridge.can_port)
        } else {
            None
        };
        let imu = Arc::new(Mutex::new(([0.0; 3], [0.0, 0.0, 9.81])));
        let imu_thread = if listen {
            listen_imu(
                system.motion.bridge.imu_port,
                Arc::clone(&imu),
                Arc::clone(&bridge),
            )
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
            warning,
            guest: None,
            _can_thread: can_thread,
            imu,
            _imu_thread: imu_thread,
            winding_current: HashMap::new(),
            pending_external: None,
        };
        engine.solve_circuit();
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
            scene.meshes = self
                .bodies
                .iter()
                .filter_map(|body| {
                    body.mesh.as_ref().map(|mesh| crate::protocol::MeshView {
                        body: body.name.clone(),
                        url: format!("/api/assets/meshes/{mesh}.STL"),
                    })
                })
                .collect();
        } else if assets::mjcf_path().is_file() {
            scene.mesh_status = "partial".into();
        } else {
            scene.mesh_status = "approximate".into();
        }
        scene
    }

    pub fn tick(&mut self) {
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
        self.bridge.publish_feedback(
            self.plant.positions(),
            self.plant.velocities(),
            self.plant.torques(),
        );
        let gyro = [
            0.0,
            self.plant.velocities().first().copied().unwrap_or(0.0),
            0.0,
        ];
        *self.imu.lock().expect("imu") = (gyro, [0.0, 0.0, 9.81]);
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
        if self.system.motion.source == MotionSource::Board {
            if let Some(command) = self.bridge.command(index) {
                if command.from_board {
                    let mit = command.command;
                    let tau =
                        mit.kp * (mit.position - q) + mit.kd * (mit.velocity - qd) + mit.torque;
                    return (tau.clamp(-limits.torque, limits.torque), "board");
                }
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
                self.circuit_backend = format!("ngspice-error: {error}");
            }
        }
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
        Snapshot {
            schema: SCHEMA_VERSION,
            t: self.t,
            plant: self.plant.kind().into(),
            circuit_backend: self.circuit_backend.clone(),
            can_path: self.elaborated.scene.can_path.clone(),
            guest,
            serial_tail: serial,
            ssh,
            joints,
            links: fk::forward(&self.bodies, self.plant.positions()),
            nodes,
            wires,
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
        let phase = if self.bridge_motion() {
            GuestPhase::Motion
        } else if serial.contains("login:")
            || serial.contains("Ubuntu")
            || serial.contains("systemd")
        {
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
        Health {
            ok: true,
            plant: snap.plant,
            circuit_backend: snap.circuit_backend,
            guest: snap.guest,
            ngspice: robospace_spice::available(),
            message: self.warning.clone(),
        }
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
        )?);
        Ok(())
    }

    pub fn board_down(&mut self) {
        if let Some(mut guest) = self.guest.take() {
            guest.stop();
        }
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

    pub fn rate_hz(&self) -> u32 {
        self.system.motion.rate_hz
    }

    pub fn inject_for_test(&self, channel: u8, id: u16, data: [u8; 8]) {
        self.bridge.inject(channel, id, data);
    }

    pub fn doctor_lines(&self) -> Vec<String> {
        let mut lines = vec![
            format!("plant: {}", self.plant.kind()),
            format!("circuit: {}", self.circuit_backend),
            format!("can path: {}", self.elaborated.scene.can_path),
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
        let tools = guest::missing_tools();
        if tools.is_empty() {
            lines.push("rdk x5 ubuntu guest: qemu and image are present".into());
        } else {
            lines.push(format!("rdk x5 ubuntu guest missing: {}", tools.join("; ")));
        }
        lines
    }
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

fn listen_imu(
    port: u16,
    sample: Arc<Mutex<([f32; 3], [f32; 3])>>,
    bridge: Arc<CanBridge>,
) -> Option<JoinHandle<()>> {
    let listener = TcpListener::bind(("0.0.0.0", port)).ok()?;
    Some(std::thread::spawn(move || {
        while let Ok((stream, _)) = listener.accept() {
            let sample = Arc::clone(&sample);
            let _bridge = Arc::clone(&bridge);
            std::thread::spawn(move || imu_client(stream, sample));
        }
    }))
}

fn imu_client(mut stream: TcpStream, sample: Arc<Mutex<([f32; 3], [f32; 3])>>) {
    use std::io::Write;
    let _ = stream.set_nodelay(true);
    loop {
        let (gyro, accel) = *sample.lock().expect("imu");
        let frame = imu::encode_hi81(gyro, accel);
        if stream.write_all(&frame).is_err() {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
}

pub fn knee_index() -> usize {
    joint_index("left_knee_joint").unwrap_or(3)
}
