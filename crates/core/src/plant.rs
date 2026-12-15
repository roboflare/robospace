//! Mechanical plant. MuJoCo is used when the feature is on and `rpo.xml` loads.
//! Otherwise a fixed-base inertial tracker keeps the joint interface identical.

#[cfg(feature = "mujoco")]
use crate::error::Error;
use crate::error::Result;
use crate::joints::JOINT_COUNT;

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

    pub fn set_pose(&mut self, pose: &[f32]) {
        for (slot, value) in self.q.iter_mut().zip(pose) {
            *slot = *value;
        }
        #[cfg(feature = "mujoco")]
        if let Some(mujoco) = &mut self.mujoco {
            mujoco.write_pose(&self.q);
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
}

#[cfg(feature = "mujoco")]
impl MujocoPlant {
    fn load(path: &std::path::Path, fixed_base: bool) -> Result<Self> {
        use mujoco_rs::prelude::{MjData, MjModel};
        use mujoco_rs::wrappers::mj_model::MjtObjBase;

        let source =
            std::fs::read_to_string(path).map_err(|error| crate::error::Error::io(path, error))?;
        let source = if fixed_base {
            remove_free_joint(&source).unwrap_or(source)
        } else {
            source
        };
        let model = if source_was_rewritten(path, &source) {
            compile_sibling(path, &source)?
        } else {
            MjModel::from_xml(path)
                .map_err(|error| Error::Physics(format!("{}: {error}", path.display())))?
        };
        let data = MjData::try_new(Box::new(model))
            .map_err(|error| Error::Physics(format!("allocating MuJoCo data: {error}")))?;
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
        let _ = model;
        Ok(Self {
            data,
            qpos,
            qvel,
            actuator,
        })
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
    }

    fn step(&mut self, torque: &[f32], _dt: f32) {
        let ctrl = self.data.ctrl_mut();
        for (actuator, value) in self.actuator.iter().zip(torque) {
            if let Some(slot) = ctrl.get_mut(*actuator) {
                *slot = f64::from(*value);
            }
        }
        self.data.step();
    }
}

#[cfg(feature = "mujoco")]
fn source_was_rewritten(path: &std::path::Path, source: &str) -> bool {
    std::fs::read_to_string(path).ok().as_deref() != Some(source)
}

#[cfg(feature = "mujoco")]
fn compile_sibling(path: &std::path::Path, source: &str) -> Result<mujoco_rs::prelude::MjModel> {
    let directory = path.parent().unwrap_or_else(|| std::path::Path::new("."));
    let temporary = directory.join(format!(".robospace-{}-fixed.xml", std::process::id()));
    std::fs::write(&temporary, source)
        .map_err(|error| crate::error::Error::io(&temporary, error))?;
    let model = mujoco_rs::prelude::MjModel::from_xml(&temporary);
    let _ = std::fs::remove_file(&temporary);
    model.map_err(|error| Error::Physics(format!("{}: {error}", path.display())))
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
        let _ = std::fs::remove_dir_all(&dir);
    }
}
