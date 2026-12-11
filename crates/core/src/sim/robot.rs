//! Robot description: URDF parsing, hardware binding and the scene graph.
//!
//! The URDF is the only place joint order comes from, and every array in
//! [`crate::protocol::Snapshot`] is indexed by that order. [`RobotModel::load`]
//! therefore refuses a description whose actuated joints are not exactly
//! [`JOINT_NAMES`] in the same order: a silent reordering upstream would make
//! every joint command drive the wrong motor.
//!
//! The document is parsed with an event stream rather than serde because URDF
//! interleaves `<link>` and `<joint>` elements, which a derived struct cannot
//! collect into two vectors.

use std::collections::HashMap;
use std::path::Path;

use quick_xml::events::{BytesStart, Event};
use quick_xml::{Reader, XmlVersion};

use crate::assets;
use crate::config::RobotConfig;
use crate::devices::DmModel;
use crate::protocol::{Pose, SceneGraph, SceneJoint, SceneLink, SceneMesh};
use crate::{Error, JOINT_COUNT, JOINT_NAMES, Result};

/// One rigid body of the description.
#[derive(Debug, Clone, PartialEq)]
pub struct Link {
    pub name: String,
    /// Parent link, `None` for the base.
    pub parent: Option<String>,
    /// Bundle-relative path of the visual mesh, when the link has one.
    pub mesh: Option<String>,
    pub mass: f32,
    /// Centre of mass in the link frame, m.
    pub com: [f32; 3],
}

/// How a joint is wired to the hardware.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorBinding {
    /// DM CAN id.
    pub id: u16,
    /// CAN channel index `0..CAN_CHANNELS`.
    pub channel: u8,
    pub model: DmModel,
    /// `+1` or `-1`, applied to the joint coordinate.
    pub sign: f32,
    /// Encoder zero, rad.
    pub zero_offset: f32,
    /// Driven through a closed linkage (ankle pitch/roll).
    pub close_chain: bool,
}

/// One joint of the description.
#[derive(Debug, Clone, PartialEq)]
pub struct Joint {
    pub name: String,
    /// Index in [`JOINT_NAMES`] for actuated joints.
    pub index: Option<usize>,
    pub kind: String,
    pub parent_link: String,
    pub child_link: String,
    /// Joint frame in the parent link.
    pub origin: Pose,
    pub axis: [f32; 3],
    pub limits: Option<[f32; 2]>,
    pub effort: Option<f32>,
    pub velocity: Option<f32>,
    pub motor: Option<MotorBinding>,
}

/// Parsed robot: links, joints, hardware binding and the shared scene graph.
#[derive(Debug, Clone, PartialEq)]
pub struct RobotModel {
    pub name: String,
    pub base_link: String,
    pub links: Vec<Link>,
    pub joints: Vec<Joint>,
    pub scene: SceneGraph,
}

impl RobotModel {
    /// Load and validate the description against the hardware contract.
    pub fn load(urdf: &Path, config: &RobotConfig) -> Result<Self> {
        let text = std::fs::read_to_string(urdf).map_err(|error| Error::io(urdf, error))?;
        let parsed = parse_urdf(&text)
            .map_err(|error| Error::Asset(format!("{}: {error}", urdf.display())))?;
        Self::from_parts(parsed, config)
    }

    fn from_parts(parsed: RawRobot, config: &RobotConfig) -> Result<Self> {
        if parsed.links.is_empty() {
            return Err(Error::Asset("URDF contains no links".into()));
        }

        let actuated: Vec<&RawJoint> = parsed
            .joints
            .iter()
            .filter(|joint| joint.kind != "fixed")
            .collect();
        if actuated.len() != JOINT_COUNT {
            return Err(Error::Asset(format!(
                "URDF has {} actuated joints, expected {JOINT_COUNT}",
                actuated.len()
            )));
        }
        for (index, joint) in actuated.iter().enumerate() {
            if joint.name != JOINT_NAMES[index] {
                return Err(Error::Asset(format!(
                    "URDF joint {index} is `{}` but the simulator expects `{}`; \
                     joint order is the ABI of every snapshot array",
                    joint.name, JOINT_NAMES[index]
                )));
            }
        }

        let mut parent_of: HashMap<&str, &str> = HashMap::new();
        for joint in &parsed.joints {
            parent_of.insert(joint.child.as_str(), joint.parent.as_str());
        }

        let mut meshes: Vec<SceneMesh> = Vec::new();
        let mut mesh_index: HashMap<String, usize> = HashMap::new();
        let mut links = Vec::with_capacity(parsed.links.len());
        let mut link_meshes: Vec<Option<usize>> = Vec::with_capacity(parsed.links.len());

        for link in &parsed.links {
            let mesh = match &link.mesh {
                Some(filename) => {
                    let path = resolve_mesh_path("description/urdf", filename)?;
                    let entry = assets::manifest::file(&path).ok_or_else(|| {
                        Error::Asset(format!(
                            "mesh `{path}` referenced by link `{}` is not part of the pinned bundle",
                            link.name
                        ))
                    })?;
                    Some((path, entry.sha256))
                }
                None => None,
            };

            let mesh_id = match mesh {
                Some((path, sha256)) => {
                    if let Some(existing) = mesh_index.get(&path) {
                        Some(*existing)
                    } else {
                        let index = meshes.len();
                        meshes.push(SceneMesh {
                            url: format!("/api/assets/{sha256}/{}", mesh_file_name(&path)),
                            path: path.clone(),
                            sha256: sha256.to_string(),
                        });
                        mesh_index.insert(path.clone(), index);
                        Some(index)
                    }
                }
                None => None,
            };

            link_meshes.push(mesh_id);
            links.push(Link {
                name: link.name.clone(),
                parent: parent_of
                    .get(link.name.as_str())
                    .map(|parent| (*parent).to_string()),
                mesh: link.mesh.clone(),
                mass: link.mass,
                com: link.com,
            });
        }

        let base_link = links
            .iter()
            .find(|link| link.parent.is_none())
            .map(|link| link.name.clone())
            .ok_or_else(|| Error::Asset("URDF has no base link".into()))?;

        let mut joints = Vec::with_capacity(parsed.joints.len());
        let mut scene_joints = Vec::with_capacity(parsed.joints.len());
        let mut next_index = 0usize;

        for joint in &parsed.joints {
            let index = if joint.kind == "fixed" {
                None
            } else {
                let index = next_index;
                next_index += 1;
                Some(index)
            };
            let motor = index.map(|index| binding_for(index, config)).transpose()?;
            let quaternion = rpy_to_quaternion(joint.origin_rpy);
            let limits = match (joint.lower, joint.upper) {
                (Some(lower), Some(upper)) => Some([lower, upper]),
                _ => None,
            };

            joints.push(Joint {
                name: joint.name.clone(),
                index,
                kind: joint.kind.clone(),
                parent_link: joint.parent.clone(),
                child_link: joint.child.clone(),
                origin: Pose {
                    position: joint.origin_xyz,
                    orientation: quaternion,
                },
                axis: joint.axis,
                limits,
                effort: joint.effort,
                velocity: joint.velocity,
                motor,
            });

            scene_joints.push(SceneJoint {
                name: joint.name.clone(),
                index,
                parent_link: joint.parent.clone(),
                child_link: joint.child.clone(),
                axis: joint.axis,
                origin: [
                    joint.origin_xyz[0],
                    joint.origin_xyz[1],
                    joint.origin_xyz[2],
                    quaternion[0],
                    quaternion[1],
                    quaternion[2],
                    quaternion[3],
                ],
                limits,
                motor_id: motor.map(|motor| motor.id),
                can_channel: motor.map(|motor| motor.channel),
                default_angle: 0.0,
            });
        }

        let scene = SceneGraph {
            schema: crate::SCHEMA_VERSION,
            robot: parsed.name.clone(),
            base_link: base_link.clone(),
            links: links
                .iter()
                .zip(link_meshes.iter())
                .map(|(link, mesh)| SceneLink {
                    name: link.name.clone(),
                    parent: link.parent.clone(),
                    mesh: *mesh,
                    mass: link.mass,
                    com: link.com,
                })
                .collect(),
            joints: scene_joints,
            meshes,
        };

        Ok(Self {
            name: parsed.name,
            base_link,
            links,
            joints,
            scene,
        })
    }

    /// Joint by name.
    pub fn joint(&self, name: &str) -> Option<&Joint> {
        self.joints.iter().find(|joint| joint.name == name)
    }

    /// Actuated joints in canonical order.
    pub fn actuated(&self) -> impl Iterator<Item = &Joint> {
        self.joints.iter().filter(|joint| joint.index.is_some())
    }

    /// Hardware binding of joint `index`.
    pub fn binding(&self, index: usize) -> Option<&MotorBinding> {
        self.actuated()
            .find(|joint| joint.index == Some(index))
            .and_then(|joint| joint.motor.as_ref())
    }

    /// Joint limits of joint `index`.
    pub fn limits(&self, index: usize) -> Option<[f32; 2]> {
        self.actuated()
            .find(|joint| joint.index == Some(index))
            .and_then(|joint| joint.limits)
    }

    /// Sum of the link masses, kg; used by the cost of transport.
    pub fn total_mass(&self) -> f32 {
        self.links.iter().map(|link| link.mass).sum()
    }
}

fn binding_for(index: usize, config: &RobotConfig) -> Result<MotorBinding> {
    let motor_index = config.motor_index_of_joint(index)?;
    Ok(MotorBinding {
        id: config.motor_id_of_joint(index)?,
        channel: config.channel_of_joint(motor_index)? as u8,
        model: DmModel::from_index(
            *config
                .motors
                .motor_model
                .get(motor_index)
                .ok_or_else(|| Error::Config(format!("motor_model has no entry {motor_index}")))?,
        )?,
        sign: f32::from(config.robot.motor_sign[index]),
        zero_offset: config.motors.motor_zero_offset[index],
        close_chain: config.robot.close_chain_motor_idx.contains(&motor_index),
    })
}

fn mesh_file_name(path: &str) -> &str {
    path.rsplit('/').next().unwrap_or(path)
}

/// Resolve a URDF mesh reference against the description root.
///
/// `description/urdf` + `../meshes/base_link.STL` becomes
/// `description/meshes/base_link.STL`.
fn resolve_mesh_path(urdf_dir: &str, filename: &str) -> Result<String> {
    let mut parts: Vec<&str> = urdf_dir
        .split('/')
        .filter(|part| !part.is_empty())
        .collect();
    for segment in filename.split('/') {
        match segment {
            "" | "." => {}
            ".." => {
                parts.pop().ok_or_else(|| {
                    Error::Asset(format!("mesh path `{filename}` escapes the bundle"))
                })?;
            }
            other => parts.push(other),
        }
    }
    Ok(parts.join("/"))
}

fn parse_vector(text: &str, default: [f32; 3]) -> [f32; 3] {
    let mut values = default;
    for (index, chunk) in text.split_whitespace().take(3).enumerate() {
        if let Ok(value) = chunk.parse::<f32>() {
            values[index] = value;
        }
    }
    values
}

/// URDF fixed-axis roll-pitch-yaw to a unit quaternion in `x, y, z, w` order.
fn rpy_to_quaternion(rpy: [f32; 3]) -> [f32; 4] {
    let (sr, cr) = (rpy[0] * 0.5).sin_cos();
    let (sp, cp) = (rpy[1] * 0.5).sin_cos();
    let (sy, cy) = (rpy[2] * 0.5).sin_cos();
    [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ]
}

// ---------------------------------------------------------------------------
// Event-stream URDF parser
// ---------------------------------------------------------------------------

#[derive(Debug, Default)]
struct RawLink {
    name: String,
    mass: f32,
    com: [f32; 3],
    mesh: Option<String>,
}

#[derive(Debug)]
struct RawJoint {
    name: String,
    kind: String,
    parent: String,
    child: String,
    axis: [f32; 3],
    origin_xyz: [f32; 3],
    origin_rpy: [f32; 3],
    lower: Option<f32>,
    upper: Option<f32>,
    effort: Option<f32>,
    velocity: Option<f32>,
}

impl Default for RawJoint {
    fn default() -> Self {
        Self {
            name: String::new(),
            kind: String::new(),
            parent: String::new(),
            child: String::new(),
            // URDF defaults a missing `<axis>` to the z axis.
            axis: [0.0, 0.0, 1.0],
            origin_xyz: [0.0; 3],
            origin_rpy: [0.0; 3],
            lower: None,
            upper: None,
            effort: None,
            velocity: None,
        }
    }
}

#[derive(Debug, Default)]
struct RawRobot {
    name: String,
    links: Vec<RawLink>,
    joints: Vec<RawJoint>,
}

fn parse_urdf(text: &str) -> std::result::Result<RawRobot, String> {
    let mut reader = Reader::from_str(text);
    reader.config_mut().trim_text(true);

    let mut robot = RawRobot::default();
    let mut path: Vec<String> = Vec::new();
    let mut link: Option<RawLink> = None;
    let mut joint: Option<RawJoint> = None;
    let mut buffer = Vec::new();

    loop {
        let event = reader
            .read_event_into(&mut buffer)
            .map_err(|error| error.to_string())?;

        match event {
            Event::Start(ref element) | Event::Empty(ref element) => {
                let tag = local_name(element);
                let at_robot = path.last().map(String::as_str) == Some("robot");
                // `<link>` and `<joint>` are only collected directly under
                // `<robot>`; nested `<link>` elements (gazebo extensions) are not
                // part of the kinematic description.
                if at_robot {
                    match tag.as_str() {
                        "link" => link = Some(RawLink::default()),
                        "joint" => joint = Some(RawJoint::default()),
                        _ => {}
                    }
                }
                apply_element(
                    &tag,
                    element,
                    &path,
                    &mut robot.name,
                    link.as_mut(),
                    joint.as_mut(),
                )?;
                if matches!(event, Event::Start(_)) {
                    path.push(tag);
                } else if at_robot {
                    // An empty element has no end tag, so finish it here.
                    match tag.as_str() {
                        "link" => {
                            if let Some(finished) = link.take() {
                                robot.links.push(finished);
                            }
                        }
                        "joint" => {
                            if let Some(finished) = joint.take() {
                                robot.joints.push(finished);
                            }
                        }
                        _ => {}
                    }
                }
            }
            Event::End(_) => {
                if let Some(tag) = path.pop() {
                    match tag.as_str() {
                        "link" => {
                            if let Some(finished) = link.take() {
                                robot.links.push(finished);
                            }
                        }
                        "joint" => {
                            if let Some(finished) = joint.take() {
                                robot.joints.push(finished);
                            }
                        }
                        _ => {}
                    }
                }
            }
            Event::Eof => break,
            _ => {}
        }
        buffer.clear();
    }

    Ok(robot)
}

fn local_name(element: &BytesStart<'_>) -> String {
    element.name().local_name().as_ref().to_string()
}

fn attribute(element: &BytesStart<'_>, key: &str) -> Option<String> {
    element
        .attributes()
        .flatten()
        .find(|attribute| attribute.key.as_ref() == key)
        .and_then(|attribute| attribute.normalized_value(XmlVersion::Implicit1_0).ok())
        .map(|value| value.into_owned())
}

fn apply_element(
    tag: &str,
    element: &BytesStart<'_>,
    path: &[String],
    robot_name: &mut String,
    link: Option<&mut RawLink>,
    joint: Option<&mut RawJoint>,
) -> std::result::Result<(), String> {
    let in_visual = path.iter().any(|ancestor| ancestor == "visual");
    let in_inertial = path.iter().any(|ancestor| ancestor == "inertial");

    match tag {
        "robot" => {
            if let Some(name) = attribute(element, "name") {
                *robot_name = name;
            }
        }
        "link" => {
            if let Some(link) = link {
                link.name = attribute(element, "name").unwrap_or_default();
            }
        }
        "joint" => {
            if let Some(joint) = joint {
                joint.name = attribute(element, "name").unwrap_or_default();
                joint.kind = attribute(element, "type").unwrap_or_default();
            }
        }
        "origin" => {
            let xyz = parse_vector(&attribute(element, "xyz").unwrap_or_default(), [0.0; 3]);
            let rpy = parse_vector(&attribute(element, "rpy").unwrap_or_default(), [0.0; 3]);
            if in_inertial {
                if let Some(link) = link {
                    link.com = xyz;
                }
            } else if !in_visual {
                if let Some(joint) = joint {
                    joint.origin_xyz = xyz;
                    joint.origin_rpy = rpy;
                }
            }
        }
        "mass" => {
            if let Some(link) = link {
                if let Some(value) = attribute(element, "value") {
                    link.mass = value.parse().unwrap_or(0.0);
                }
            }
        }
        "mesh" => {
            if in_visual {
                if let Some(link) = link {
                    link.mesh = attribute(element, "filename");
                }
            }
        }
        "parent" => {
            if let Some(joint) = joint {
                joint.parent = attribute(element, "link").unwrap_or_default();
            }
        }
        "child" => {
            if let Some(joint) = joint {
                joint.child = attribute(element, "link").unwrap_or_default();
            }
        }
        "axis" => {
            if let Some(joint) = joint {
                joint.axis = parse_vector(
                    &attribute(element, "xyz").unwrap_or_default(),
                    [0.0, 0.0, 1.0],
                );
            }
        }
        "limit" => {
            if let Some(joint) = joint {
                joint.lower = attribute(element, "lower").and_then(|v| v.parse().ok());
                joint.upper = attribute(element, "upper").and_then(|v| v.parse().ok());
                joint.effort = attribute(element, "effort").and_then(|v| v.parse().ok());
                joint.velocity = attribute(element, "velocity").and_then(|v| v.parse().ok());
            }
        }
        _ => {}
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const SNIPPET: &str = r#"
<robot name="demo">
  <mujoco><compiler meshdir="."/></mujoco>
  <link name="base_link">
    <inertial>
      <origin xyz="-0.05 0 0.01" rpy="0 0 0"/>
      <mass value="5.5"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="../meshes/base_link.STL"/></geometry>
    </visual>
    <collision>
      <geometry><mesh filename="../meshes/base_link.STL"/></geometry>
    </collision>
  </link>
  <joint name="a_joint" type="revolute">
    <origin xyz="0 0 -0.25" rpy="0 0 0.1"/>
    <parent link="base_link"/>
    <child link="a_link"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.2" upper="2.5" effort="120" velocity="25"/>
  </joint>
  <link name="a_link">
    <inertial><mass value="1.5"/></inertial>
  </link>
  <joint name="fixed_joint" type="fixed">
    <origin xyz="0 0 0"/>
    <parent link="a_link"/>
    <child link="b_link"/>
  </joint>
  <link name="b_link"/>
</robot>
"#;

    #[test]
    fn parses_interleaved_links_and_joints() {
        let robot = parse_urdf(SNIPPET).unwrap();
        assert_eq!(robot.name, "demo");
        assert_eq!(robot.links.len(), 3);
        assert_eq!(robot.joints.len(), 2);

        let base = &robot.links[0];
        assert_eq!(base.name, "base_link");
        assert_eq!(base.mass, 5.5);
        assert_eq!(base.com, [-0.05, 0.0, 0.01]);
        // Only the visual mesh counts, not the collision one.
        assert_eq!(base.mesh.as_deref(), Some("../meshes/base_link.STL"));
        assert_eq!(robot.links[2].mesh, None);

        let joint = &robot.joints[0];
        assert_eq!(joint.name, "a_joint");
        assert_eq!(joint.kind, "revolute");
        assert_eq!(joint.parent, "base_link");
        assert_eq!(joint.child, "a_link");
        assert_eq!(joint.axis, [0.0, 1.0, 0.0]);
        assert_eq!(joint.origin_xyz, [0.0, 0.0, -0.25]);
        assert_eq!(joint.lower, Some(-0.2));
        assert_eq!(joint.upper, Some(2.5));
        assert_eq!(joint.effort, Some(120.0));
        assert_eq!(joint.velocity, Some(25.0));
        assert_eq!(robot.joints[1].kind, "fixed");
    }

    #[test]
    fn normalises_relative_mesh_paths() {
        assert_eq!(
            resolve_mesh_path("description/urdf", "../meshes/base_link.STL").unwrap(),
            "description/meshes/base_link.STL"
        );
        assert_eq!(
            resolve_mesh_path("description/urdf", "./meshes/x.STL").unwrap(),
            "description/urdf/meshes/x.STL"
        );
        assert!(resolve_mesh_path("description", "../../etc/passwd").is_err());
    }

    #[test]
    fn converts_rpy_to_quaternion() {
        let identity = rpy_to_quaternion([0.0, 0.0, 0.0]);
        assert!((identity[3] - 1.0).abs() < 1e-6);

        let quarter = rpy_to_quaternion([0.0, 0.0, std::f32::consts::FRAC_PI_2]);
        assert!((quarter[2] - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-6);
        assert!((quarter[3] - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-6);
    }

    #[test]
    fn parses_vectors_with_defaults() {
        assert_eq!(parse_vector("1 2 3", [0.0; 3]), [1.0, 2.0, 3.0]);
        assert_eq!(parse_vector("1 2", [9.0; 3]), [1.0, 2.0, 9.0]);
        assert_eq!(parse_vector("", [7.0; 3]), [7.0; 3]);
    }

    #[test]
    fn rejects_malformed_xml() {
        assert!(parse_urdf("<robot name='x'><link></robot>").is_err());
    }
}
