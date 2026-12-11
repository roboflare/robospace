//! MuJoCo physics backend.
//!
//! The pinned `rpo.xml` already carries everything the hardware chain reports:
//! 23 hinge joints driven by `motor` actuators, a free base joint, and a
//! sensor block on the `imu` site (`framequat`, `gyro`, `accelerometer`,
//! `velocimeter`). The backend therefore only has to bind joint names to
//! `qpos`/`qvel`/`ctrl` addresses, write torques, step, and read the state
//! back out in the same layout the real robot reports.
//!
//! `--fixed-base` is implemented by removing `floating_base_joint` from the
//! MJCF before compilation, which is exactly what the training environment
//! does. The edited document is written to a temporary file next to the
//! original so `meshdir` keeps resolving, and removed once MuJoCo has compiled
//! the model.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use mujoco_rs::prelude::*;
use mujoco_rs::wrappers::mj_model::MjtObjBase;

use crate::policy::ActuatorMode;
use crate::protocol::{FootState, ImuSample, Pose};
use crate::{Error, JOINT_COUNT, JOINT_NAMES, Result};

use super::ContactPoint;

/// Name of the free joint that anchors the floating base.
pub const BASE_JOINT: &str = "floating_base_joint";

/// Foot bodies, left then right; their geoms are the soles.
pub const FOOT_BODIES: [&str; 2] = ["left_ankle_roll_link", "right_ankle_roll_link"];

/// Sensor names in the pinned MJCF.
const SENSOR_ORIENTATION: &str = "orientation";
const SENSOR_GYRO: &str = "angular-velocity";
const SENSOR_ACCEL: &str = "linear-acceleration";

/// Servo gains used when `--actuator-mode position` replaces the `motor`
/// actuators with MuJoCo `position` actuators.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ActuatorGains {
    pub kp: [f32; JOINT_COUNT],
    pub kd: [f32; JOINT_COUNT],
    pub limits: [[f32; 2]; JOINT_COUNT],
}

impl Default for ActuatorGains {
    fn default() -> Self {
        Self {
            kp: [100.0; JOINT_COUNT],
            kd: [1.0; JOINT_COUNT],
            limits: [[-std::f32::consts::PI, std::f32::consts::PI]; JOINT_COUNT],
        }
    }
}

/// Runtime options for one physics instance.
#[derive(Debug, Clone, PartialEq)]
pub struct MujocoOptions {
    /// Physics timestep, seconds.
    pub timestep: f64,
    /// Physics steps per engine tick.
    pub substeps: u32,
    /// Remove the free base joint instead of simulating a floating base.
    pub fixed_base: bool,
    /// Coulomb friction override for the ground plane.
    pub friction: Option<f32>,
    /// Ground slope in degrees, positive nose-up.
    pub slope_deg: Option<f32>,
    /// Torque or position actuators.
    pub actuator: ActuatorMode,
    /// Servo gains for position actuators.
    pub gains: ActuatorGains,
}

impl Default for MujocoOptions {
    fn default() -> Self {
        Self {
            timestep: 0.001,
            substeps: 1,
            fixed_base: false,
            friction: None,
            slope_deg: None,
            actuator: ActuatorMode::PdTorque,
            gains: ActuatorGains::default(),
        }
    }
}

/// Where one actuated joint lives in the MuJoCo arrays.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct JointAddress {
    qpos: usize,
    dof: usize,
    actuator: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct SensorAddress {
    adr: usize,
    dim: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct SensorSet {
    orientation: SensorAddress,
    gyro: SensorAddress,
    accel: SensorAddress,
}

/// A compiled MuJoCo model plus its mutable state.
pub struct MujocoSim {
    data: MjData<Box<MjModel>>,
    joints: Vec<JointAddress>,
    base: Option<JointAddress>,
    sensors: SensorSet,
    /// Body id of each foot, left then right.
    foot_bodies: [Option<usize>; 2],
    /// First geom of each foot, used for its world position.
    foot_geoms: [Option<usize>; 2],
    substeps: u32,
    /// True when `--fixed-base` had to fall back to zero gravity.
    gravity_fallback: bool,
}

impl std::fmt::Debug for MujocoSim {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MujocoSim")
            .field("joints", &self.joints.len())
            .field("base", &self.base)
            .field("substeps", &self.substeps)
            .field("gravity_fallback", &self.gravity_fallback)
            .finish()
    }
}

impl MujocoSim {
    /// Compile `mjcf` and bind the canonical joint order to it.
    pub fn load(mjcf: &Path, options: &MujocoOptions) -> Result<Self> {
        let source = std::fs::read_to_string(mjcf).map_err(|error| Error::io(mjcf, error))?;
        let rewritten = rewrite(&source, options);
        let gravity_fallback = rewritten.fallback;

        let model = match rewritten.text {
            Some(text) => compile_next_to(mjcf, &text)?,
            None => MjModel::from_xml(mjcf)
                .map_err(|error| Error::Physics(format!("{}: {error}", mjcf.display())))?,
        };

        Self::from_model(model, &JOINT_NAMES, options, gravity_fallback)
    }

    /// Build from an already compiled model (also used by the unit tests).
    fn from_model(
        mut model: MjModel,
        joint_names: &[&str],
        options: &MujocoOptions,
        gravity_fallback: bool,
    ) -> Result<Self> {
        model.opt_mut().timestep = options.timestep;
        let data = MjData::try_new(Box::new(model))
            .map_err(|error| Error::Physics(format!("allocating MuJoCo data: {error}")))?;
        let mut sim = Self {
            data,
            joints: Vec::new(),
            base: None,
            sensors: SensorSet {
                orientation: SensorAddress { adr: 0, dim: 4 },
                gyro: SensorAddress { adr: 0, dim: 3 },
                accel: SensorAddress { adr: 0, dim: 3 },
            },
            foot_bodies: [None; 2],
            foot_geoms: [None; 2],
            substeps: options.substeps.max(1),
            gravity_fallback,
        };
        sim.bind(joint_names)?;
        Ok(sim)
    }

    fn bind(&mut self, joint_names: &[&str]) -> Result<()> {
        let model = self.data.model();
        let mut joints = Vec::with_capacity(joint_names.len());
        for name in joint_names {
            let id = model
                .name_to_id(MjtObjBase::mjOBJ_JOINT, name)
                .ok_or_else(|| Error::Physics(format!("MuJoCo model has no joint `{name}`")))?;
            let actuator = model
                .name_to_id(MjtObjBase::mjOBJ_ACTUATOR, name)
                .ok_or_else(|| Error::Physics(format!("MuJoCo model has no actuator `{name}`")))?;
            joints.push(JointAddress {
                qpos: model.jnt_qposadr()[id] as usize,
                dof: model.jnt_dofadr()[id] as usize,
                actuator,
            });
        }

        if model.nu() as usize != joints.len() {
            return Err(Error::Physics(format!(
                "MuJoCo model has {} actuators, expected {}",
                model.nu(),
                joints.len()
            )));
        }

        self.base = model
            .name_to_id(MjtObjBase::mjOBJ_JOINT, BASE_JOINT)
            .map(|id| JointAddress {
                qpos: model.jnt_qposadr()[id] as usize,
                dof: model.jnt_dofadr()[id] as usize,
                actuator: 0,
            });
        self.joints = joints;
        self.sensors = SensorSet {
            orientation: sensor(model, SENSOR_ORIENTATION)?,
            gyro: sensor(model, SENSOR_GYRO)?,
            accel: sensor(model, SENSOR_ACCEL)?,
        };

        // Feet are optional: a test model without them simply reports no gait.
        let body_ids = model.geom_bodyid();
        for (slot, name) in FOOT_BODIES.iter().enumerate() {
            let Some(body) = model.name_to_id(MjtObjBase::mjOBJ_BODY, name) else {
                continue;
            };
            self.foot_bodies[slot] = Some(body);
            self.foot_geoms[slot] = (0..body_ids.len()).find(|geom| body_ids[*geom] == body as i32);
        }
        Ok(())
    }

    /// True when the base could not be pinned and gravity was disabled instead.
    pub fn gravity_fallback(&self) -> bool {
        self.gravity_fallback
    }

    /// Restore the model's initial state and set the joint angles.
    ///
    /// The free base returns to its configured height, and is then moved so the
    /// lowest robot geom rests on the terrain under the robot. Without that, a
    /// bent-knee pose would start in the air and free-fall before the
    /// controller can act.
    pub fn reset_pose(&mut self, position: &[f32]) {
        self.data.reset();
        let joints = self.joints.clone();
        for (address, value) in joints.iter().zip(position) {
            self.data.qpos_mut()[address.qpos] = f64::from(*value);
        }
        self.data.forward();
        self.drop_to_ground();
    }

    /// Reset the joints and, when `base` is given, the free base too.
    ///
    /// A get-up clip starts lying down, and its first frame records exactly
    /// where the base was; that pose is what this reproduces. Either way the
    /// robot is then settled onto the terrain under it.
    pub fn reset_pose_at(&mut self, position: &[f32], base: Option<Pose>) {
        self.data.reset();
        let joints = self.joints.clone();
        for (address, value) in joints.iter().zip(position) {
            self.data.qpos_mut()[address.qpos] = f64::from(*value);
        }

        if let (Some(address), Some(pose)) = (self.base, base) {
            // The protocol uses ROS `x, y, z, w`; MuJoCo stores `w, x, y, z`.
            let qpos = self.data.qpos_mut();
            qpos[address.qpos] = f64::from(pose.position[0]);
            qpos[address.qpos + 1] = f64::from(pose.position[1]);
            qpos[address.qpos + 2] = f64::from(pose.position[2]);
            qpos[address.qpos + 3] = f64::from(pose.orientation[3]);
            qpos[address.qpos + 4] = f64::from(pose.orientation[0]);
            qpos[address.qpos + 5] = f64::from(pose.orientation[1]);
            qpos[address.qpos + 6] = f64::from(pose.orientation[2]);
        }

        self.data.forward();
        self.drop_to_ground();
    }

    /// Put the lowest robot geom on the ground.
    ///
    /// Mesh geoms are measured vertex by vertex: their bounding sphere extends
    /// well below the sole, and dropping by the sphere would leave the robot in
    /// the air and let it land with an impact that tips it over.
    ///
    /// The ground is *not* assumed to be `z = 0`: the rough and stairs terrains
    /// are a height field and a staircase, so the height under the robot is
    /// probed with a ray cast. Assuming a plane there buries the robot two
    /// metres inside the terrain, and the contact solver tears the legs apart
    /// on the first step.
    fn drop_to_ground(&mut self) {
        let Some(base) = self.base else {
            return;
        };
        let Some(lowest) = self.lowest_point() else {
            return;
        };
        let ground = self.ground_height(base);
        let qpos = self.data.qpos_mut();
        qpos[base.qpos + 2] += ground - lowest;
        self.data.forward();
    }

    /// Height of the terrain directly under the base.
    ///
    /// The robot is lifted far out of the way first, so the downward ray can
    /// only hit the terrain no matter how the legs are arranged.
    fn ground_height(&mut self, base: JointAddress) -> f64 {
        const LIFT: f64 = 200.0;
        const TOP: f64 = 100.0;

        let (x, y) = {
            let qpos = self.data.qpos();
            (qpos[base.qpos], qpos[base.qpos + 1])
        };
        self.data.qpos_mut()[base.qpos + 2] += LIFT;
        self.data.forward();

        let (hit, distance) =
            self.data
                .ray(&[x, y, TOP], &[0.0, 0.0, -1.0], None, true, None, None);

        self.data.qpos_mut()[base.qpos + 2] -= LIFT;
        self.data.forward();

        if hit.is_some() && distance > 0.0 {
            TOP - distance
        } else {
            0.0
        }
    }

    /// Lowest world-space point of the robot, ignoring the world body.
    fn lowest_point(&self) -> Option<f64> {
        let model = self.data.model();
        let body_id = model.geom_bodyid();
        let mesh_id = model.geom_dataid();
        let vertex_start = model.mesh_vertadr();
        let vertex_count = model.mesh_vertnum();
        let vertices = model.mesh_vert();
        let radius = model.geom_rbound();
        let position = self.data.geom_xpos();
        let rotation = self.data.geom_xmat();

        let mut lowest = f64::INFINITY;
        for geom in 0..body_id.len() {
            if body_id[geom] == 0 {
                continue;
            }
            let mesh = mesh_id[geom];
            if mesh >= 0 {
                let start = vertex_start[mesh as usize].max(0) as usize;
                let count = vertex_count[mesh as usize].max(0) as usize;
                let matrix = &rotation[geom];
                for vertex in &vertices[start..start + count] {
                    let (x, y, z) = (
                        f64::from(vertex[0]),
                        f64::from(vertex[1]),
                        f64::from(vertex[2]),
                    );
                    let world_z = matrix[6] * x + matrix[7] * y + matrix[8] * z + position[geom][2];
                    lowest = lowest.min(world_z);
                }
            } else {
                lowest = lowest.min(position[geom][2] - radius[geom]);
            }
        }
        lowest.is_finite().then_some(lowest)
    }

    /// Write one torque per joint.
    pub fn set_torque(&mut self, torque: &[f32]) -> Result<()> {
        self.write_ctrl(torque, "torque")
    }

    /// Write one target angle per joint to the position actuators.
    pub fn set_position(&mut self, targets: &[f32]) -> Result<()> {
        self.write_ctrl(targets, "position target")
    }

    fn write_ctrl(&mut self, values: &[f32], what: &str) -> Result<()> {
        let joints = self.joints.clone();
        if values.len() != joints.len() {
            return Err(Error::Physics(format!(
                "{what} has {} values, expected {}",
                values.len(),
                joints.len()
            )));
        }
        let ctrl = self.data.ctrl_mut();
        for (address, value) in joints.iter().zip(values) {
            if let Some(slot) = ctrl.get_mut(address.actuator) {
                *slot = f64::from(*value);
            }
        }
        Ok(())
    }

    /// Advance one engine tick (`substeps` physics steps).
    pub fn step(&mut self) {
        for _ in 0..self.substeps {
            self.data.step();
        }
    }

    pub fn time(&self) -> f64 {
        self.data.time()
    }

    pub fn positions(&self) -> Vec<f32> {
        let qpos = self.data.qpos();
        self.joints
            .iter()
            .map(|address| qpos[address.qpos] as f32)
            .collect()
    }

    pub fn velocities(&self) -> Vec<f32> {
        let qvel = self.data.qvel();
        self.joints
            .iter()
            .map(|address| qvel[address.dof] as f32)
            .collect()
    }

    /// Actuator force in joint space, N·m.
    pub fn torques(&self) -> Vec<f32> {
        let force = self.data.qfrc_actuator();
        self.joints
            .iter()
            .map(|address| force[address.dof] as f32)
            .collect()
    }

    /// World pose of the base body.
    pub fn base_pose(&self) -> Pose {
        let qpos = self.data.qpos();
        let Some(base) = self.base else {
            return Pose::default();
        };
        let quat = &qpos[base.qpos + 3..base.qpos + 7];
        Pose {
            position: [
                qpos[base.qpos] as f32,
                qpos[base.qpos + 1] as f32,
                qpos[base.qpos + 2] as f32,
            ],
            // MuJoCo stores `w, x, y, z`; the protocol uses ROS `x, y, z, w`.
            orientation: [
                quat[1] as f32,
                quat[2] as f32,
                quat[3] as f32,
                quat[0] as f32,
            ],
        }
    }

    /// `(world linear velocity, body-frame angular velocity)` of the base.
    pub fn base_velocity(&self) -> ([f32; 3], [f32; 3]) {
        let qvel = self.data.qvel();
        let Some(base) = self.base else {
            return ([0.0; 3], [0.0; 3]);
        };
        (
            [
                qvel[base.dof] as f32,
                qvel[base.dof + 1] as f32,
                qvel[base.dof + 2] as f32,
            ],
            [
                qvel[base.dof + 3] as f32,
                qvel[base.dof + 4] as f32,
                qvel[base.dof + 5] as f32,
            ],
        )
    }

    /// The HIPNUC sample the same state would produce.
    pub fn imu(&self) -> ImuSample {
        let orientation = self.sensor(self.sensors.orientation);
        let gyro = self.sensor(self.sensors.gyro);
        let accel = self.sensor(self.sensors.accel);
        ImuSample {
            // MuJoCo stores `w, x, y, z`; the protocol uses ROS `x, y, z, w`.
            orientation: [
                orientation[1] as f32,
                orientation[2] as f32,
                orientation[3] as f32,
                orientation[0] as f32,
            ],
            gyro: [gyro[0] as f32, gyro[1] as f32, gyro[2] as f32],
            accel: [accel[0] as f32, accel[1] as f32, accel[2] as f32],
            temperature_c: 25.0,
        }
    }

    /// Every contact of the current state.
    ///
    /// The pinned MJCF enables self collision on the visual meshes, so a
    /// standing robot also reports contacts between its own links; those are
    /// flagged `with_world = false`.
    pub fn contacts(&self) -> Vec<ContactPoint> {
        let contacts = self.data.contact();
        let bodies = self.data.model().geom_bodyid();
        let mut points = Vec::with_capacity(contacts.len());
        for (index, contact) in contacts.iter().enumerate() {
            let geom1 = contact.geom1 as usize;
            let geom2 = contact.geom2 as usize;
            let force = self.data.try_contact_force(index).map(|f| f[0] as f32);
            points.push(ContactPoint {
                position: [
                    contact.pos[0] as f32,
                    contact.pos[1] as f32,
                    contact.pos[2] as f32,
                ],
                normal_force: force.unwrap_or(0.0),
                depth: contact.dist as f32,
                geom1,
                geom2,
                // Body 0 is the world, so a contact touching it is a contact
                // with the terrain.
                with_world: bodies.get(geom1) == Some(&0) || bodies.get(geom2) == Some(&0),
            });
        }
        points
    }

    /// Left and right foot state: world position, ground contact and force.
    ///
    /// The position is the sole geom's frame, which is rigidly attached to the
    /// foot, so it does not jump when the contact point moves under the sole;
    /// that keeps stride and slip measurements continuous.
    pub fn feet(&self) -> [FootState; 2] {
        let mut feet = [FootState::default(); 2];
        let positions = self.data.geom_xpos();
        for (slot, geom) in self.foot_geoms.iter().enumerate() {
            if let Some(geom) = geom {
                let position = positions[*geom];
                feet[slot].position = [position[0] as f32, position[1] as f32, position[2] as f32];
            }
        }

        if self.foot_bodies.iter().all(Option::is_none) {
            return feet;
        }
        let bodies = self.data.model().geom_bodyid();
        for (index, contact) in self.data.contact().iter().enumerate() {
            let geom1 = contact.geom1 as usize;
            let geom2 = contact.geom2 as usize;
            let body1 = bodies.get(geom1).copied();
            let body2 = bodies.get(geom2).copied();
            for (slot, foot) in self.foot_bodies.iter().enumerate() {
                let Some(foot) = foot else { continue };
                let foot_id = Some(*foot as i32);
                let on_ground = (body1 == foot_id && body2 == Some(0))
                    || (body2 == foot_id && body1 == Some(0));
                if !on_ground {
                    continue;
                }
                feet[slot].contact = true;
                feet[slot].force += self
                    .data
                    .try_contact_force(index)
                    .map_or(0.0, |force| force[0] as f32);
            }
        }
        feet
    }

    fn sensor(&self, address: SensorAddress) -> &[f64] {
        let data = self.data.sensordata();
        let end = (address.adr + address.dim).min(data.len());
        &data[address.adr.min(end)..end]
    }
}

fn sensor(model: &MjModel, name: &str) -> Result<SensorAddress> {
    let id = model
        .name_to_id(MjtObjBase::mjOBJ_SENSOR, name)
        .ok_or_else(|| Error::Physics(format!("MuJoCo model has no sensor `{name}`")))?;
    Ok(SensorAddress {
        adr: model.sensor_adr()[id] as usize,
        dim: model.sensor_dim()[id] as usize,
    })
}

/// Result of the pre-compilation rewrite.
struct Rewrite {
    /// Edited document, or `None` when the source can be compiled unchanged.
    text: Option<String>,
    /// True when the base joint was missing and gravity was disabled instead.
    fallback: bool,
}

/// Apply `--fixed-base`, `--friction`, `--slope` and `--actuator-mode` to the
/// MJCF text.
fn rewrite(source: &str, options: &MujocoOptions) -> Rewrite {
    if !options.fixed_base
        && options.friction.is_none()
        && options.slope_deg.is_none()
        && options.actuator == ActuatorMode::PdTorque
    {
        return Rewrite {
            text: None,
            fallback: false,
        };
    }

    let mut text = String::with_capacity(source.len());
    for line in source.lines() {
        match edit_ground(line, options) {
            Some(edited) => {
                text.push_str(&edited);
                text.push('\n');
            }
            None => {
                text.push_str(line);
                text.push('\n');
            }
        }
    }

    if options.actuator == ActuatorMode::Position {
        text = position_actuators(&text, &options.gains);
    }

    let mut fallback = false;
    if options.fixed_base {
        match remove_free_joint(&text) {
            Some(stripped) => text = stripped,
            // No free joint to remove: fall back to zero gravity, which keeps
            // the base in place as long as the contacts do not push it around.
            None => {
                text = zero_gravity(&text);
                fallback = true;
            }
        }
    }

    Rewrite {
        text: Some(text),
        fallback,
    }
}

/// Replace every `<motor>` actuator with a `<position>` servo.
///
/// The deploy stack drives the DM motors in MIT mode, where the motor closes a
/// position loop around the commanded angle. A MuJoCo `motor` only accepts a
/// torque, so `--actuator-mode position` swaps the actuator type instead of
/// pretending the two are the same.
fn position_actuators(text: &str, gains: &ActuatorGains) -> String {
    let mut out = String::with_capacity(text.len());
    for line in text.lines() {
        let trimmed = line.trim_start();
        let Some(rest) = trimmed.strip_prefix("<motor ") else {
            out.push_str(line);
            out.push('\n');
            continue;
        };
        let Some(joint) = attribute(rest, "joint") else {
            out.push_str(line);
            out.push('\n');
            continue;
        };
        let Some(index) = JOINT_NAMES.iter().position(|name| *name == joint) else {
            out.push_str(line);
            out.push('\n');
            continue;
        };
        let [lower, upper] = gains.limits[index];
        let indent = &line[..line.len() - trimmed.len()];
        out.push_str(&format!(
            "{indent}<position name=\"{joint}\" joint=\"{joint}\" kp=\"{}\" kv=\"{}\" \
             ctrllimited=\"true\" ctrlrange=\"{lower} {upper}\"/>\n",
            gains.kp[index], gains.kd[index]
        ));
    }
    out
}

/// Value of `name="..."` inside an XML attribute list.
fn attribute<'a>(text: &'a str, name: &str) -> Option<&'a str> {
    let marker = format!("{name}=\"");
    let start = text.find(&marker)? + marker.len();
    let end = start + text[start..].find('"')?;
    Some(&text[start..end])
}

/// Delete the free base joint, leaving the base body static.
fn remove_free_joint(text: &str) -> Option<String> {
    let marker = format!("<joint name=\"{BASE_JOINT}\"");
    let start = text.find(&marker)?;
    let end = start + text[start..].find("/>")? + 2;

    // Take the leading indentation with the element.
    let mut from = start;
    while from > 0 && matches!(text.as_bytes()[from - 1], b' ' | b'\t') {
        from -= 1;
    }
    let line_start = text[..from].rfind('\n').map_or(0, |index| index + 1);
    let mut to = end;
    if text[line_start..from].trim().is_empty() {
        // The element owned its line: drop the line break as well.
        while to < text.len() && matches!(text.as_bytes()[to], b' ' | b'\t') {
            to += 1;
        }
        if to < text.len() && text.as_bytes()[to] == b'\n' {
            to += 1;
        }
    }

    Some(format!("{}{}", &text[..from], &text[to..]))
}

/// Disable gravity in an MJCF document.
fn zero_gravity(text: &str) -> String {
    if let Some(start) = text.find("gravity=\"") {
        let value = start + "gravity=\"".len();
        if let Some(length) = text[value..].find('"') {
            let mut out = String::with_capacity(text.len());
            out.push_str(&text[..value]);
            out.push_str("0 0 0");
            out.push_str(&text[value + length..]);
            return out;
        }
    }

    if let Some(start) = text.find("<option") {
        if let Some(offset) = text[start..].find('>') {
            let mut out = String::with_capacity(text.len() + 18);
            out.push_str(&text[..start + offset]);
            out.push_str(" gravity=\"0 0 0\"");
            out.push_str(&text[start + offset..]);
            return out;
        }
    }

    if let Some(start) = text.find("<mujoco") {
        if let Some(offset) = text[start..].find('>') {
            let insert = start + offset + 1;
            let mut out = String::with_capacity(text.len() + 40);
            out.push_str(&text[..insert]);
            out.push_str("\n  <option gravity=\"0 0 0\"/>");
            out.push_str(&text[insert..]);
            return out;
        }
    }

    text.to_string()
}

/// Add friction/slope to the ground plane line, when this is that line.
fn edit_ground(line: &str, options: &MujocoOptions) -> Option<String> {
    if !line.contains("name=\"ground\"") {
        return None;
    }

    let mut edited = line.to_string();
    if let Some(slope) = options.slope_deg {
        // The pinned MJCF compiles with `angle="radian"`, so the attribute is
        // written in radians even though the CLI takes degrees.
        let radians = f64::from(slope).to_radians();
        edited = edited.replace("quat=\"1 0 0 0\"", &format!("euler=\"{radians} 0 0\""));
    }
    if let Some(friction) = options.friction {
        let friction = format!("friction=\"{friction} 0.005 0.0001\" ");
        if let Some(index) = edited.rfind("/>") {
            edited.insert_str(index, &friction);
        }
    }
    Some(edited)
}

/// Compile an edited document from a sibling file so `meshdir` still resolves.
fn compile_next_to(mjcf: &Path, text: &str) -> Result<MjModel> {
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let directory = mjcf.parent().unwrap_or_else(|| Path::new("."));
    let name = format!(
        ".robospace-{}-{}.xml",
        std::process::id(),
        COUNTER.fetch_add(1, Ordering::Relaxed)
    );
    let temporary: PathBuf = directory.join(name);
    std::fs::write(&temporary, text).map_err(|error| Error::io(&temporary, error))?;

    let model = MjModel::from_xml(&temporary);
    let _ = std::fs::remove_file(&temporary);
    model.map_err(|error| Error::Physics(format!("{}: {error}", mjcf.display())))
}

#[cfg(test)]
mod tests {
    use super::*;

    const PENDULUM: &str = r#"
<mujoco model="pendulum">
  <compiler angle="radian"/>
  <option timestep="0.001"/>
  <worldbody>
    <geom name="ground" type="plane" size="1 1 0.1" quat="1 0 0 0"/>
    <body name="arm" pos="0 0 0.15">
      <joint name="swing" type="hinge" axis="0 1 0" range="-1.5 1.5"/>
      <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.02" mass="1"/>
      <site name="imu" size="0.01"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="swing" joint="swing" gear="1" ctrlrange="-10 10"/>
  </actuator>
  <sensor>
    <framequat name="orientation" objtype="site" objname="imu"/>
    <gyro name="angular-velocity" site="imu"/>
    <accelerometer name="linear-acceleration" site="imu"/>
  </sensor>
</mujoco>
"#;

    /// Same arm, but with a joint name the robot actually has, so the
    /// `--actuator-mode position` rewrite recognises it.
    const SERVO: &str = r#"
<mujoco model="servo">
  <compiler angle="radian"/>
  <option timestep="0.001"/>
  <worldbody>
    <body name="arm" pos="0 0 0.15">
      <joint name="left_knee_joint" type="hinge" axis="0 1 0" range="-1 1"/>
      <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.02" mass="1"/>
      <site name="imu" size="0.01"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="left_knee_joint" joint="left_knee_joint" gear="1" ctrllimited="true" ctrlrange="-120 120"/>
  </actuator>
  <sensor>
    <framequat name="orientation" objtype="site" objname="imu"/>
    <gyro name="angular-velocity" site="imu"/>
    <accelerometer name="linear-acceleration" site="imu"/>
  </sensor>
</mujoco>
"#;

    fn sim(options: &MujocoOptions) -> MujocoSim {
        let model = MjModel::from_xml_string(PENDULUM).expect("test model");
        MujocoSim::from_model(model, &["swing"], options, false).expect("bind")
    }

    #[test]
    fn binds_the_requested_joint() {
        let sim = sim(&MujocoOptions::default());
        assert_eq!(sim.joints.len(), 1);
        assert_eq!(sim.positions().len(), 1);
        assert_eq!(sim.base, None);
    }

    #[test]
    fn missing_joint_is_reported() {
        let model = MjModel::from_xml_string(PENDULUM).expect("test model");
        let error = MujocoSim::from_model(model, &["nope"], &MujocoOptions::default(), false)
            .expect_err("unknown joint must fail");
        assert!(error.to_string().contains("nope"), "{error}");
    }

    #[test]
    fn torque_moves_the_joint_and_reports_state() {
        let mut sim = sim(&MujocoOptions::default());
        sim.reset_pose(&[0.0]);
        sim.set_torque(&[5.0]).expect("torque");
        for _ in 0..200 {
            sim.step();
        }
        let position = sim.positions()[0];
        assert!(position > 0.05, "joint did not move: {position}");
        assert!(sim.velocities()[0].abs() > 1e-3);
        assert!(sim.time() > 0.0);
    }

    #[test]
    fn reset_restores_the_initial_pose() {
        let mut sim = sim(&MujocoOptions::default());
        sim.reset_pose(&[0.0]);
        sim.set_torque(&[5.0]).expect("torque");
        for _ in 0..100 {
            sim.step();
        }
        sim.reset_pose(&[0.3]);
        assert!((sim.positions()[0] - 0.3).abs() < 1e-6);
        assert!(sim.velocities()[0].abs() < 1e-9);
    }

    #[test]
    fn imu_reports_gravity_at_rest() {
        let mut sim = sim(&MujocoOptions::default());
        sim.reset_pose(&[0.0]);
        sim.step();
        let sample = sim.imu();
        let norm = (sample.accel[0] * sample.accel[0]
            + sample.accel[1] * sample.accel[1]
            + sample.accel[2] * sample.accel[2])
            .sqrt();
        assert!((norm - 9.81).abs() < 0.5, "accel norm {norm}");
        let quat = sample.orientation;
        let quat_norm =
            (quat[0] * quat[0] + quat[1] * quat[1] + quat[2] * quat[2] + quat[3] * quat[3]).sqrt();
        assert!(
            (quat_norm - 1.0).abs() < 1e-5,
            "quaternion norm {quat_norm}"
        );
    }

    #[test]
    fn falling_arm_produces_a_contact() {
        let mut sim = sim(&MujocoOptions::default());
        sim.reset_pose(&[0.0]);
        for _ in 0..2000 {
            sim.step();
        }
        // The arm swings down into the ground plane at z = 0.5 - 0.2.
        assert!(
            !sim.contacts().is_empty(),
            "expected the arm to rest on the ground"
        );
    }

    #[test]
    fn fixed_base_removes_the_free_joint() {
        let options = MujocoOptions {
            fixed_base: true,
            ..MujocoOptions::default()
        };
        // A document without the free joint falls back to zero gravity.
        let edited = rewrite(PENDULUM, &options);
        assert!(edited.fallback);
        assert!(edited.text.expect("edited").contains("<body name=\"arm\""));

        let source = format!(
            "<mujoco><option gravity=\"0 0 -9.81\"/><worldbody><body name=\"base\"><joint name=\"{BASE_JOINT}\" type=\"free\"/></body></worldbody></mujoco>"
        );
        let edited = rewrite(&source, &options);
        assert!(!edited.fallback);
        let text = edited.text.expect("edited");
        assert!(!text.contains(BASE_JOINT), "{text}");
        assert!(text.contains("gravity=\"0 0 -9.81\""), "{text}");
    }

    #[test]
    fn friction_and_slope_edit_the_ground_line() {
        let options = MujocoOptions {
            friction: Some(0.8),
            slope_deg: Some(5.0),
            ..MujocoOptions::default()
        };
        let edited = rewrite(PENDULUM, &options);
        let text = edited.text.expect("edited");
        assert!(text.contains("friction=\"0.8 0.005 0.0001\""), "{text}");
        let radians = 5.0f64.to_radians();
        assert!(text.contains(&format!("euler=\"{radians} 0 0\"")), "{text}");
        assert!(!text.contains("quat=\"1 0 0 0\""), "{text}");
    }

    fn position_options() -> MujocoOptions {
        MujocoOptions {
            actuator: ActuatorMode::Position,
            gains: ActuatorGains {
                kp: [80.0; JOINT_COUNT],
                kd: [2.0; JOINT_COUNT],
                limits: [[-1.0, 1.0]; JOINT_COUNT],
            },
            ..MujocoOptions::default()
        }
    }

    #[test]
    fn position_mode_swaps_the_actuator_and_tracks_the_target() {
        let options = position_options();
        let edited = rewrite(SERVO, &options);
        let text = edited.text.expect("edited");
        assert!(
            text.contains("<position name=\"left_knee_joint\" joint=\"left_knee_joint\""),
            "{text}"
        );
        assert!(text.contains("kp=\"80\""), "{text}");
        assert!(text.contains("ctrlrange=\"-1 1\""), "{text}");
        assert!(!text.contains("<motor"), "{text}");

        let model = MjModel::from_xml_string(&text).expect("compiled");
        let mut sim =
            MujocoSim::from_model(model, &["left_knee_joint"], &options, false).expect("bind");
        sim.reset_pose(&[0.0]);
        sim.set_position(&[0.4]).expect("target");
        for _ in 0..2000 {
            sim.step();
        }
        let position = sim.positions()[0];
        assert!((position - 0.4).abs() < 0.05, "position {position}");
    }

    #[test]
    fn position_mode_leaves_motors_it_cannot_rewrite_alone() {
        let source = "<mujoco><actuator>\n  <motor name=\"x\"/>\n  \
                      <motor name=\"y\" joint=\"unknown\"/>\n</actuator></mujoco>";
        let text = position_actuators(source, &position_options().gains);
        assert!(text.contains("<motor name=\"x\"/>"), "{text}");
        assert!(
            text.contains("<motor name=\"y\" joint=\"unknown\"/>"),
            "{text}"
        );
    }

    #[test]
    fn removing_the_free_joint_takes_its_indented_line_with_it() {
        let text = format!(
            "<mujoco>\n  <worldbody>\n    <body name=\"base\">\n      \
             <joint name=\"{BASE_JOINT}\" type=\"free\"/>\n    </body>\n  </worldbody>\n</mujoco>"
        );
        let stripped = remove_free_joint(&text).expect("the free joint is there");
        assert!(!stripped.contains(BASE_JOINT), "{stripped}");
        assert!(!stripped.contains("      \n"), "{stripped:?}");
        assert!(stripped.contains("<body name=\"base\">"), "{stripped}");
    }

    #[test]
    fn zero_gravity_replaces_an_existing_gravity_attribute() {
        let text = zero_gravity("<mujoco><option gravity=\"0 0 -9.81\"/></mujoco>");
        assert!(text.contains("gravity=\"0 0 0\""), "{text}");
        assert!(!text.contains("-9.81"), "{text}");
    }

    #[test]
    fn zero_gravity_adds_an_option_when_the_document_has_none() {
        let text = zero_gravity("<mujoco model=\"x\"><worldbody/></mujoco>");
        assert!(text.contains("<option gravity=\"0 0 0\"/>"), "{text}");
        assert!(text.starts_with("<mujoco model=\"x\">"), "{text}");
    }

    #[test]
    fn zero_gravity_leaves_a_document_it_cannot_edit_alone() {
        let text = "not xml at all";
        assert_eq!(zero_gravity(text), text);
    }

    #[test]
    fn the_debug_output_names_the_bindings() {
        let sim = sim(&MujocoOptions::default());
        let text = format!("{sim:?}");
        assert!(text.contains("MujocoSim"), "{text}");
        assert!(text.contains("joints"), "{text}");
    }

    #[test]
    fn a_control_vector_of_the_wrong_length_is_reported() {
        let mut sim = sim(&MujocoOptions::default());
        let error = sim.set_torque(&[1.0, 2.0]).unwrap_err().to_string();
        assert!(error.contains("torque"), "{error}");
        assert!(error.contains("expected 1"), "{error}");
    }

    #[test]
    fn a_fixed_base_reports_a_default_pose_and_velocity() {
        let sim = sim(&MujocoOptions::default());
        assert_eq!(sim.base_pose(), Pose::default());
        assert_eq!(sim.base_velocity(), ([0.0; 3], [0.0; 3]));
        // No foot geometry is bound, so the feet stay at their defaults.
        assert_eq!(sim.feet(), [FootState::default(); 2]);
    }

    #[test]
    fn a_model_without_the_imu_sensors_is_reported() {
        let source = PENDULUM.replace(
            "<sensor>\n    <framequat name=\"orientation\" objtype=\"site\" objname=\"imu\"/>\n    \
             <gyro name=\"angular-velocity\" site=\"imu\"/>\n    \
             <accelerometer name=\"linear-acceleration\" site=\"imu\"/>\n  </sensor>",
            "",
        );
        assert!(
            !source.contains("<sensor>"),
            "the fixture must lose its sensors"
        );
        let model = MjModel::from_xml_string(&source).expect("test model");
        let error = MujocoSim::from_model(model, &["swing"], &MujocoOptions::default(), false)
            .expect_err("a model without the IMU sensors must be refused");
        assert!(error.to_string().contains("sensor"), "{error}");
    }
}
