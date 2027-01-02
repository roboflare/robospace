//! Mechanical plant. MuJoCo is used when the feature is on and `rpo.xml` loads.
//! Otherwise a fixed-base inertial tracker keeps the joint interface identical.

#[cfg(feature = "mujoco")]
use crate::error::Error;
use crate::error::Result;
use crate::joints::JOINT_COUNT;

/// IMU reading in the plant frame. Gyro is rad/s, accel is m/s², quat is WXYZ.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub gyro: [f32; 3],
    pub accel: [f32; 3],
    pub quat: [f32; 4],
}

impl ImuSample {
    pub const fn rest() -> Self {
        Self {
            gyro: [0.0, 0.0, 0.0],
            accel: [0.0, 0.0, 9.8],
            quat: [1.0, 0.0, 0.0, 0.0],
        }
    }
}

pub struct Plant {
    q: Vec<f32>,
    qd: Vec<f32>,
    tau: Vec<f32>,
    kind: &'static str,
    #[cfg(feature = "mujoco")]
    mujoco: Option<MujocoPlant>,
}

impl Plant {
    pub fn open(mjcf: Option<&std::path::Path>, fixed_base: bool) -> Result<Self> {
        #[allow(unused_mut)]
        let mut plant = Self {
            q: vec![0.0; JOINT_COUNT],
            qd: vec![0.0; JOINT_COUNT],
            tau: vec![0.0; JOINT_COUNT],
            kind: "kinematic",
            #[cfg(feature = "mujoco")]
            mujoco: None,
        };
        #[cfg(feature = "mujoco")]
        if let Some(path) = mjcf {
            if path.is_file() {
                plant.mujoco = Some(MujocoPlant::load(path, fixed_base)?);
                plant.kind = "mujoco";
                let (q, qd) = plant.mujoco.as_ref().unwrap().state();
                plant.q = q;
                plant.qd = qd;
            }
        }
        let _ = (mjcf, fixed_base);
        Ok(plant)
    }

    pub fn kind(&self) -> &'static str {
        self.kind
    }

    pub fn positions(&self) -> &[f32] {
        &self.q
    }

    pub fn velocities(&self) -> &[f32] {
        &self.qd
    }

    pub fn torques(&self) -> &[f32] {
        &self.tau
    }

    pub fn prepare_rays(&mut self) {
        #[cfg(feature = "mujoco")]
        if let Some(mujoco) = &mut self.mujoco {
            mujoco.data.forward();
        }
    }

    pub fn ray(&mut self, origin: [f64; 3], direction: [f64; 3]) -> Option<f64> {
        #[cfg(feature = "mujoco")]
        if let Some(mujoco) = &mut self.mujoco {
            return mujoco.ray(origin, direction);
        }
        let _ = (origin, direction);
        None
    }

    pub fn imu(&self) -> ImuSample {
        #[cfg(feature = "mujoco")]
        if let Some(mujoco) = &self.mujoco {
            return mujoco.imu();
        }
        ImuSample::rest()
    }

    pub fn set_pose(&mut self, pose: &[f32]) {
        for (slot, value) in self.q.iter_mut().zip(pose) {
            *slot = *value;
        }
        self.qd.fill(0.0);
        #[cfg(feature = "mujoco")]
        if let Some(mujoco) = &mut self.mujoco {
            mujoco.write_pose(&self.q);
            let (q, qd) = mujoco.state();
            self.q = q;
            self.qd = qd;
        }
    }

    pub fn step(&mut self, torque: &[f32], dt: f32) {
        self.tau = torque.to_vec();
        #[cfg(feature = "mujoco")]
        if let Some(mujoco) = &mut self.mujoco {
            mujoco.step(torque, dt);
            let (q, qd) = mujoco.state();
            self.q = q;
            self.qd = qd;
            return;
        }
        const INERTIA: f32 = 0.05;
        for index in 0..JOINT_COUNT {
            let tau = torque.get(index).copied().unwrap_or(0.0);
            let qd = self.qd[index] + tau / INERTIA * dt;
            self.qd[index] = qd * 0.995;
            self.q[index] += self.qd[index] * dt;
        }
    }
}

#[cfg(feature = "mujoco")]
struct MujocoPlant {
    data: mujoco_rs::prelude::MjData<Box<mujoco_rs::prelude::MjModel>>,
    qpos: Vec<usize>,
    qvel: Vec<usize>,
    actuator: Vec<usize>,
    gyro: Option<usize>,
    accel: Option<usize>,
    quat: Option<usize>,
    fixed_base: bool,
}

#[cfg(feature = "mujoco")]
impl MujocoPlant {
    fn load(path: &std::path::Path, fixed_base: bool) -> Result<Self> {
        use mujoco_rs::prelude::{MjData, MjModel};
        use mujoco_rs::wrappers::mj_model::MjtObjBase;

        let source =
            std::fs::read_to_string(path).map_err(|error| crate::error::Error::io(path, error))?;
        let source = prepare_mjcf(&source, fixed_base);
        let model = if source_was_rewritten(path, &source) {
            compile_sibling(path, &source)?
        } else {
            MjModel::from_xml(path)
                .map_err(|error| Error::Physics(format!("{}: {error}", path.display())))?
        };
        let data = crate::error::adapt_display(
            MjData::try_new(Box::new(model)),
            "allocating MuJoCo data",
        )?;
        let model = data.model();
        let mut qpos = Vec::new();
        let mut qvel = Vec::new();
        let mut actuator = Vec::new();
        for name in crate::joints::JOINT_NAMES {
            let joint = model
                .name_to_id(MjtObjBase::mjOBJ_JOINT, name)
                .ok_or_else(|| Error::Physics(format!("MuJoCo model has no joint `{name}`")))?;
            let act = model
                .name_to_id(MjtObjBase::mjOBJ_ACTUATOR, name)
                .ok_or_else(|| Error::Physics(format!("MuJoCo model has no actuator `{name}`")))?;
            qpos.push(model.jnt_qposadr()[joint] as usize);
            qvel.push(model.jnt_dofadr()[joint] as usize);
            actuator.push(act);
        }
        let gyro = model.name_to_id(MjtObjBase::mjOBJ_SENSOR, "angular-velocity");
        let accel = model.name_to_id(MjtObjBase::mjOBJ_SENSOR, "linear-acceleration");
        let quat = model.name_to_id(MjtObjBase::mjOBJ_SENSOR, "orientation");
        let _ = model;
        Ok(Self {
            data,
            qpos,
            qvel,
            actuator,
            gyro,
            accel,
            quat,
            fixed_base,
        })
    }

    fn ray(&mut self, origin: [f64; 3], direction: [f64; 3]) -> Option<f64> {
        let (_, distance) = self.data.ray(&origin, &direction, None, true, None, None);
        if distance >= 0.0 {
            Some(distance)
        } else {
            None
        }
    }

    fn imu(&self) -> ImuSample {
        let mut sample = ImuSample::rest();
        if let Some(id) = self.gyro {
            let values = self.data.read_sensor_fixed::<3>(id, 0.0, 0);
            sample.gyro = [values[0] as f32, values[1] as f32, values[2] as f32];
        }
        if let Some(id) = self.quat {
            let values = self.data.read_sensor_fixed::<4>(id, 0.0, 0);
            sample.quat = [
                values[0] as f32,
                values[1] as f32,
                values[2] as f32,
                values[3] as f32,
            ];
        }
        if let Some(id) = self.accel {
            let values = self.data.read_sensor_fixed::<3>(id, 0.0, 0);
            sample.accel = [values[0] as f32, values[1] as f32, values[2] as f32];
            // A welded `base_link` reports zero kinematic acceleration. A real
            // IMU still measures gravity, so add the specific force in the site frame.
            if self.fixed_base {
                let gravity = self.data.model().opt().gravity;
                let specific = [-gravity[0] as f32, -gravity[1] as f32, -gravity[2] as f32];
                let rotated = rotate_world_to_site(sample.quat, specific);
                sample.accel[0] += rotated[0];
                sample.accel[1] += rotated[1];
                sample.accel[2] += rotated[2];
            }
        }
        sample
    }

    fn state(&self) -> (Vec<f32>, Vec<f32>) {
        let qpos = self.data.qpos();
        let qvel = self.data.qvel();
        let q = self.qpos.iter().map(|index| qpos[*index] as f32).collect();
        let qd = self.qvel.iter().map(|index| qvel[*index] as f32).collect();
        (q, qd)
    }

    fn write_pose(&mut self, pose: &[f32]) {
        let qpos = self.data.qpos_mut();
        for (address, value) in self.qpos.iter().zip(pose) {
            qpos[*address] = f64::from(*value);
        }
        self.data.qvel_mut().fill(0.0);
        self.data.forward();
    }

    fn step(&mut self, torque: &[f32], _dt: f32) {
        let ctrl = self.data.ctrl_mut();
        for (actuator, value) in self.actuator.iter().zip(torque) {
            write_ctrl(ctrl, *actuator, f64::from(*value));
        }
        self.data.step();
    }
}

#[cfg(feature = "mujoco")]
fn rotate_world_to_site(quat: [f32; 4], vector: [f32; 3]) -> [f32; 3] {
    let [w, x, y, z] = quat;
    let uv = [
        y * vector[2] - z * vector[1],
        z * vector[0] - x * vector[2],
        x * vector[1] - y * vector[0],
    ];
    let uuv = [
        y * uv[2] - z * uv[1],
        z * uv[0] - x * uv[2],
        x * uv[1] - y * uv[0],
    ];
    [
        vector[0] + 2.0 * (-w * uv[0] + uuv[0]),
        vector[1] + 2.0 * (-w * uv[1] + uuv[1]),
        vector[2] + 2.0 * (-w * uv[2] + uuv[2]),
    ]
}

#[cfg(feature = "mujoco")]
fn write_ctrl(ctrl: &mut [f64], index: usize, value: f64) {
    if let Some(slot) = ctrl.get_mut(index) {
        *slot = value;
    }
}

#[cfg(feature = "mujoco")]
fn source_was_rewritten(path: &std::path::Path, source: &str) -> bool {
    std::fs::read_to_string(path).ok().as_deref() != Some(source)
}

#[cfg(feature = "mujoco")]
fn compile_sibling(path: &std::path::Path, source: &str) -> Result<mujoco_rs::prelude::MjModel> {
    use std::sync::atomic::{AtomicU64, Ordering};
    static SEQ: AtomicU64 = AtomicU64::new(0);
    let directory = path.parent().unwrap_or_else(|| std::path::Path::new("."));
    let temporary = directory.join(format!(
        ".robospace-{}-{}-fixed.xml",
        std::process::id(),
        SEQ.fetch_add(1, Ordering::Relaxed)
    ));
    crate::error::adapt_io(std::fs::write(&temporary, source), &temporary)?;
    let model = mujoco_rs::prelude::MjModel::from_xml(&temporary);
    let _ = std::fs::remove_file(&temporary);
    model.map_err(|error| Error::Physics(format!("{}: {error}", path.display())))
}

#[cfg(feature = "mujoco")]
fn prepare_mjcf(source: &str, fixed_base: bool) -> String {
    let mut text = source.to_string();
    if fixed_base {
        if let Some(rewritten) = remove_free_joint(&text) {
            text = rewritten;
        }
        // Mesh self-hits and the ground plane drive the knees onto the -0.2 rad
        // stops at the default pose. Drop those contacts for the fixed base.
        text = text.replace(
            "contype=\"1\" conaffinity=\"1\"",
            "contype=\"1\" conaffinity=\"0\"",
        );
        text = text.replace("conaffinity=\"15\"", "conaffinity=\"0\"");
    }
    text
}

#[cfg(feature = "mujoco")]
fn remove_free_joint(text: &str) -> Option<String> {
    let marker = "<joint name=\"floating_base_joint\"";
    let start = text.find(marker)?;
    let end = start + text[start..].find("/>")? + 2;
    let line_start = text[..start].rfind('\n').map_or(0, |index| index + 1);
    let from = if text[line_start..start].trim().is_empty() {
        line_start
    } else {
        start
    };
    let mut to = end;
    if from == line_start && text.as_bytes().get(to) == Some(&b'\n') {
        to += 1;
    }
    Some(format!("{}{}", &text[..from], &text[to..]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kinematic_plant_integrates_torque() {
        let mut plant = Plant::open(None, true).unwrap();
        plant.step(&[1.0; JOINT_COUNT], 0.01);
        assert!(plant.positions()[0].abs() > 0.0);
        assert_eq!(plant.kind(), "kinematic");
        assert_eq!(plant.imu(), ImuSample::rest());
        plant.prepare_rays();
        assert!(plant.ray([0.0, 0.0, 1.0], [0.0, 0.0, -1.0]).is_none());
    }

    #[cfg(feature = "mujoco")]
    #[test]
    fn mujoco_joint_moves_under_torque() {
        let dir = std::env::temp_dir().join(format!("robospace-mj-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut bodies = String::new();
        let mut actuators = String::new();
        for name in crate::joints::JOINT_NAMES {
            bodies.push_str(&format!(
                "<body name=\"{name}_link\" pos=\"0 0 0.02\"><joint name=\"{name}\" type=\"hinge\" axis=\"0 1 0\"/><geom type=\"sphere\" size=\"0.01\" mass=\"0.1\"/></body>"
            ));
            actuators.push_str(&format!("<motor name=\"{name}\" joint=\"{name}\"/>"));
        }
        let xml = format!(
            "<mujoco><option timestep=\"0.002\"/><worldbody><body name=\"root\" pos=\"0 0 0.5\">{bodies}</body></worldbody><actuator>{actuators}</actuator></mujoco>"
        );
        let path = dir.join("robot.xml");
        std::fs::write(&path, xml).unwrap();
        let mut plant = Plant::open(Some(&path), true).unwrap();
        assert_eq!(plant.kind(), "mujoco");
        assert_eq!(plant.imu(), ImuSample::rest());
        let mut torque = vec![0.0; JOINT_COUNT];
        torque[3] = 2.0;
        for _ in 0..40 {
            plant.step(&torque, 0.002);
        }
        assert!(
            plant.positions()[3].abs() > 0.01,
            "mujoco hinge did not move: {}",
            plant.positions()[3]
        );
        plant.prepare_rays();
        let hit = plant.ray([0.0, 0.0, 2.0], [0.0, 0.0, -1.0]);
        assert!(hit.is_some(), "downward ray should hit the stacked spheres");
        assert!(plant.ray([0.0, 0.0, 2.0], [0.0, 0.0, 1.0]).is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn missing_mjcf_stays_kinematic_and_a_short_torque_is_zero() {
        let missing =
            std::env::temp_dir().join(format!("robospace-missing-{}.xml", std::process::id()));
        let mut plant = Plant::open(Some(&missing), true).unwrap();
        assert_eq!(plant.kind(), "kinematic");
        plant.set_pose(&[0.25]);
        assert!((plant.positions()[0] - 0.25).abs() < 1e-6);
        assert_eq!(plant.velocities()[0], 0.0);
        plant.step(&[], 0.01);
        assert_eq!(plant.torques().len(), 0);
    }

    #[cfg(feature = "mujoco")]
    fn hinged(dir: &std::path::Path, free_joint: bool, actuators: bool) -> std::path::PathBuf {
        let mut bodies = String::new();
        let mut motors = String::new();
        if free_joint {
            bodies.push_str("<joint name=\"floating_base_joint\" type=\"free\"/>");
        }
        for name in crate::joints::JOINT_NAMES {
            bodies.push_str(&format!(
                "<body name=\"{name}_link\" pos=\"0 0 0.02\"><joint name=\"{name}\" type=\"hinge\" axis=\"0 1 0\"/><geom type=\"sphere\" size=\"0.01\" mass=\"0.1\"/></body>"
            ));
            if actuators {
                motors.push_str(&format!("<motor name=\"{name}\" joint=\"{name}\"/>"));
            }
        }
        let xml = format!(
            "<mujoco><option timestep=\"0.002\"/><worldbody><body name=\"root\" pos=\"0 0 0.5\">{bodies}</body></worldbody><actuator>{motors}</actuator></mujoco>"
        );
        let path = dir.join(if free_joint { "free.xml" } else { "hinge.xml" });
        std::fs::write(&path, xml).unwrap();
        path
    }

    #[cfg(feature = "mujoco")]
    #[test]
    fn mujoco_load_covers_rewrite_errors_and_pose() {
        let dir = std::env::temp_dir().join(format!("robospace-mj2-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        assert!(remove_free_joint("nothing").is_none());
        let prepared = prepare_mjcf(
            "<mujoco><default><geom contype=\"1\" conaffinity=\"1\"/></default><geom conaffinity=\"15\"/><joint name=\"floating_base_joint\"/></mujoco>",
            true,
        );
        assert!(prepared.contains("conaffinity=\"0\""));
        assert!(!prepared.contains("conaffinity=\"15\""));
        assert!(!prepared.contains("floating_base_joint"));
        assert_eq!(
            prepare_mjcf("<geom contype=\"1\" conaffinity=\"1\"/>", false),
            "<geom contype=\"1\" conaffinity=\"1\"/>"
        );
        assert!(remove_free_joint("<joint name=\"floating_base_joint\"").is_none());
        let leading = remove_free_joint("<joint name=\"floating_base_joint\"/>\n").unwrap();
        assert!(!leading.contains("floating_base_joint"));
        let after_newline = remove_free_joint("\n<joint name=\"floating_base_joint\"/>").unwrap();
        assert!(!after_newline.contains("floating_base_joint"));
        let _ = compile_sibling(std::path::Path::new("/"), "not xml");
        let rewritten =
            remove_free_joint("  <joint name=\"floating_base_joint\" type=\"free\"/>\n").unwrap();
        assert!(!rewritten.contains("floating_base_joint"));
        let inline = remove_free_joint("keep <joint name=\"floating_base_joint\"/> tail").unwrap();
        assert!(inline.contains("keep") && inline.contains("tail"));

        let garbage = dir.join("garbage.xml");
        std::fs::write(&garbage, "<not-mujoco>").unwrap();
        assert!(Plant::open(Some(&garbage), false).is_err());

        let bare = hinged(&dir, false, false);
        assert!(Plant::open(Some(&bare), true).is_err());
        let powered = hinged(&dir, false, true);
        let mut xml = std::fs::read_to_string(&powered).unwrap();
        xml = xml.replacen(
            "<joint name=\"left_thigh_yaw_joint\"",
            "<joint name=\"not_a_joint\"",
            1,
        );
        xml = xml.replacen("joint=\"left_thigh_yaw_joint\"", "joint=\"not_a_joint\"", 1);
        let renamed = dir.join("renamed.xml");
        std::fs::write(&renamed, xml).unwrap();
        let outcome = |path: &std::path::Path| match Plant::open(Some(path), true) {
            Err(error) => error.to_string(),
            Ok(plant) => plant.kind().to_string(),
        };
        let missing_joint = outcome(&renamed);
        assert!(missing_joint.contains("no joint"), "{missing_joint}");
        assert_eq!(outcome(&powered), "mujoco");
        let mut ctrl = [0.0];
        write_ctrl(&mut ctrl, 0, 1.5);
        write_ctrl(&mut ctrl, 4, 1.5);
        assert!((ctrl[0] - 1.5).abs() < 1e-6);

        let free = hinged(&dir, true, true);
        let mut plant = Plant::open(Some(&free), true).unwrap();
        assert_eq!(plant.kind(), "mujoco");
        plant.set_pose(&[0.1; JOINT_COUNT]);
        assert!((plant.positions()[0] - 0.1).abs() < 1e-5);
        assert!(plant.velocities()[0].abs() < 1e-5);
        plant.prepare_rays();
        let hit = plant.ray([0.0, 0.0, 1.2], [0.0, 0.0, -1.0]);
        assert!(hit.is_some(), "downward ray should hit a hinge sphere");
        assert!(plant.ray([0.0, 0.0, 1.2], [0.0, 0.0, 0.0]).is_none());
        plant.step(&[0.0; JOINT_COUNT], 0.002);

        let hinge = hinged(&dir, false, true);
        let floating = Plant::open(Some(&hinge), false).unwrap();
        assert_eq!(floating.kind(), "mujoco");

        let blocked = dir.join("blocked.xml");
        std::fs::write(&blocked, std::fs::read(&hinge).unwrap()).unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mut permissions = std::fs::metadata(&blocked).unwrap().permissions();
            permissions.set_mode(0o000);
            std::fs::set_permissions(&blocked, permissions.clone()).unwrap();
            let _ = Plant::open(Some(&blocked), true);
            permissions.set_mode(0o644);
            std::fs::set_permissions(&blocked, permissions).unwrap();
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[cfg(feature = "mujoco")]
    #[test]
    fn mujoco_imu_sensors_read_rest_acceleration() {
        let dir = std::env::temp_dir().join(format!("robospace-mj-imu-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut bodies = String::new();
        let mut actuators = String::new();
        for name in crate::joints::JOINT_NAMES {
            bodies.push_str(&format!(
                "<body name=\"{name}_link\" pos=\"0 0 0.02\"><joint name=\"{name}\" type=\"hinge\" axis=\"0 1 0\"/><geom type=\"sphere\" size=\"0.01\" mass=\"0.1\"/></body>"
            ));
            actuators.push_str(&format!("<motor name=\"{name}\" joint=\"{name}\"/>"));
        }
        let xml = format!(
            "<mujoco><option timestep=\"0.002\" gravity=\"0 0 -9.81\"/><worldbody><body name=\"root\" pos=\"0 0 0.5\"><site name=\"imu\" pos=\"0 0 0\"/>{bodies}</body></worldbody><actuator>{actuators}</actuator><sensor><gyro name=\"angular-velocity\" site=\"imu\"/><accelerometer name=\"linear-acceleration\" site=\"imu\"/><framequat name=\"orientation\" objtype=\"site\" objname=\"imu\"/></sensor></mujoco>"
        );
        let path = dir.join("imu.xml");
        std::fs::write(&path, xml).unwrap();
        let mut plant = Plant::open(Some(&path), true).unwrap();
        plant.set_pose(&[0.0; JOINT_COUNT]);
        plant.step(&[0.0; JOINT_COUNT], 0.002);
        let sample = plant.imu();
        assert!(
            sample.gyro.iter().all(|value| value.abs() < 0.05),
            "{sample:?}"
        );
        assert!(
            (sample.accel[2] - 9.8).abs() < 0.4,
            "rest accel should be near 1 g, got {:?}",
            sample.accel
        );
        assert!((sample.quat[0].abs() - 1.0).abs() < 0.05, "{sample:?}");
        let turned = rotate_world_to_site([0.70710677, 0.70710677, 0.0, 0.0], [0.0, 0.0, 9.8]);
        assert!(turned[1].abs() > 9.0, "{turned:?}");
        let floating = Plant::open(Some(&path), false).unwrap();
        let moving = floating.imu();
        assert!(moving.accel.iter().all(|value| value.is_finite()));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
