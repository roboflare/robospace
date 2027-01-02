//! Forward kinematics for the stick view.
//!
//! When `rpo.xml` is on disk the body tree comes from that file. Otherwise a
//! built-in skeleton with the published limb lengths is used and labelled as
//! approximate, so a missing mesh bundle is not presented as the product CAD.

use crate::joints::{joint_index, JOINT_COUNT, JOINT_NAMES};
use crate::protocol::{BodyPose, LinkSegment};

#[derive(Debug, Clone)]
pub struct BodyNode {
    pub name: String,
    pub parent: Option<usize>,
    pub joint: Option<usize>,
    pub axis: [f32; 3],
    pub local: [f32; 3],
    pub mesh: Option<String>,
    /// Rest rotation relative to the parent, MuJoCo wxyz. Identity when omitted.
    pub quat: [f32; 4],
    /// Cache-relative asset path for overlay meshes. Official meshes use `mesh`.
    pub asset: Option<String>,
    pub scale: f32,
    pub kind: String,
}

impl BodyNode {
    pub fn plain(name: &str) -> Self {
        Self {
            name: name.into(),
            parent: None,
            joint: None,
            axis: [0.0, 0.0, 1.0],
            local: [0.0, 0.0, 0.0],
            mesh: None,
            quat: [1.0, 0.0, 0.0, 0.0],
            asset: None,
            scale: 1.0,
            kind: "stl".into(),
        }
    }
}

#[derive(Clone, Copy)]
struct Mat3([[f32; 3]; 3]);

impl Mat3 {
    fn id() -> Self {
        Self([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn mul_vec(self, v: [f32; 3]) -> [f32; 3] {
        let mut out = [0.0; 3];
        for row in 0..3 {
            out[row] = self.0[row][0] * v[0] + self.0[row][1] * v[1] + self.0[row][2] * v[2];
        }
        out
    }

    fn from_quat(quat: [f32; 4]) -> Self {
        let norm =
            (quat[0] * quat[0] + quat[1] * quat[1] + quat[2] * quat[2] + quat[3] * quat[3]).sqrt();
        if norm < 1e-6 {
            return Self::id();
        }
        let (w, x, y, z) = (
            quat[0] / norm,
            quat[1] / norm,
            quat[2] / norm,
            quat[3] / norm,
        );
        Self([
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w),
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w),
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ])
    }

    fn mul(self, other: Self) -> Self {
        let mut out = Self::id();
        for row in 0..3 {
            for col in 0..3 {
                out.0[row][col] = self.0[row][0] * other.0[0][col]
                    + self.0[row][1] * other.0[1][col]
                    + self.0[row][2] * other.0[2][col];
            }
        }
        out
    }
}

fn axis_angle(axis: [f32; 3], angle: f32) -> Mat3 {
    let norm = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
    if norm < 1e-6 || angle.abs() < 1e-8 {
        return Mat3::id();
    }
    let (x, y, z) = (axis[0] / norm, axis[1] / norm, axis[2] / norm);
    let (c, s) = (angle.cos(), angle.sin());
    let t = 1.0 - c;
    Mat3([
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ])
}

pub fn builtin_skeleton() -> Vec<BodyNode> {
    let mut nodes = Vec::new();
    let push = |nodes: &mut Vec<BodyNode>,
                name: &str,
                parent: Option<usize>,
                joint: Option<&str>,
                axis: [f32; 3],
                local: [f32; 3]| {
        let mut node = BodyNode::plain(name);
        node.parent = parent;
        node.joint = joint.and_then(joint_index);
        node.axis = axis;
        node.local = local;
        nodes.push(node);
    };
    push(
        &mut nodes,
        "pelvis",
        None,
        None,
        [0.0, 0.0, 1.0],
        [0.0, 0.0, 0.90],
    );
    let pelvis = 0;
    // Left leg. Thigh 250 mm, shank 300 mm, from the ROBOTO ORIGIN product page.
    push(
        &mut nodes,
        "left_thigh_yaw",
        Some(pelvis),
        Some("left_thigh_yaw_joint"),
        [0.0, 0.0, 1.0],
        [0.0, 0.10, -0.05],
    );
    push(
        &mut nodes,
        "left_thigh_roll",
        Some(1),
        Some("left_thigh_roll_joint"),
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
    );
    push(
        &mut nodes,
        "left_thigh",
        Some(2),
        Some("left_thigh_pitch_joint"),
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0],
    );
    push(
        &mut nodes,
        "left_shank",
        Some(3),
        Some("left_knee_joint"),
        [0.0, 1.0, 0.0],
        [0.0, 0.0, -0.25],
    );
    push(
        &mut nodes,
        "left_ankle_pitch",
        Some(4),
        Some("left_ankle_pitch_joint"),
        [0.0, 1.0, 0.0],
        [0.0, 0.0, -0.30],
    );
    push(
        &mut nodes,
        "left_foot",
        Some(5),
        Some("left_ankle_roll_joint"),
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -0.04],
    );
    push(
        &mut nodes,
        "right_thigh_yaw",
        Some(pelvis),
        Some("right_thigh_yaw_joint"),
        [0.0, 0.0, 1.0],
        [0.0, -0.10, -0.05],
    );
    push(
        &mut nodes,
        "right_thigh_roll",
        Some(7),
        Some("right_thigh_roll_joint"),
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
    );
    push(
        &mut nodes,
        "right_thigh",
        Some(8),
        Some("right_thigh_pitch_joint"),
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0],
    );
    push(
        &mut nodes,
        "right_shank",
        Some(9),
        Some("right_knee_joint"),
        [0.0, 1.0, 0.0],
        [0.0, 0.0, -0.25],
    );
    push(
        &mut nodes,
        "right_ankle_pitch",
        Some(10),
        Some("right_ankle_pitch_joint"),
        [0.0, 1.0, 0.0],
        [0.0, 0.0, -0.30],
    );
    push(
        &mut nodes,
        "right_foot",
        Some(11),
        Some("right_ankle_roll_joint"),
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -0.04],
    );
    push(
        &mut nodes,
        "torso",
        Some(pelvis),
        Some("torso_joint"),
        [0.0, 0.0, 1.0],
        [0.0, 0.0, 0.05],
    );
    let torso = 13;
    push(
        &mut nodes,
        "left_arm_pitch",
        Some(torso),
        Some("left_arm_pitch_joint"),
        [0.0, 1.0, 0.0],
        [0.0, 0.18, 0.28],
    );
    push(
        &mut nodes,
        "left_arm_roll",
        Some(14),
        Some("left_arm_roll_joint"),
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -0.08],
    );
    push(
        &mut nodes,
        "left_arm_yaw",
        Some(15),
        Some("left_arm_yaw_joint"),
        [0.0, 0.0, 1.0],
        [0.0, 0.0, -0.08],
    );
    push(
        &mut nodes,
        "left_elbow",
        Some(16),
        Some("left_elbow_pitch_joint"),
        [0.0, 1.0, 0.0],
        [0.0, 0.0, -0.12],
    );
    push(
        &mut nodes,
        "left_hand",
        Some(17),
        Some("left_elbow_yaw_joint"),
        [0.0, 0.0, 1.0],
        [0.0, 0.0, -0.16],
    );
    push(
        &mut nodes,
        "right_arm_pitch",
        Some(torso),
        Some("right_arm_pitch_joint"),
        [0.0, 1.0, 0.0],
        [0.0, -0.18, 0.28],
    );
    push(
        &mut nodes,
        "right_arm_roll",
        Some(19),
        Some("right_arm_roll_joint"),
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -0.08],
    );
    push(
        &mut nodes,
        "right_arm_yaw",
        Some(20),
        Some("right_arm_yaw_joint"),
        [0.0, 0.0, 1.0],
        [0.0, 0.0, -0.08],
    );
    push(
        &mut nodes,
        "right_elbow",
        Some(21),
        Some("right_elbow_pitch_joint"),
        [0.0, 1.0, 0.0],
        [0.0, 0.0, -0.12],
    );
    push(
        &mut nodes,
        "right_hand",
        Some(22),
        Some("right_elbow_yaw_joint"),
        [0.0, 0.0, 1.0],
        [0.0, 0.0, -0.16],
    );
    let _ = JOINT_COUNT;
    nodes
}

pub fn parse_mjcf_bodies(xml: &str) -> Vec<BodyNode> {
    let mut nodes = Vec::new();
    let mut stack: Vec<usize> = Vec::new();
    let mut rest = xml;
    while let Some(start) = rest.find('<') {
        rest = &rest[start..];
        if rest.starts_with("</body") {
            stack.pop();
            rest = &rest[6..];
            continue;
        }
        let Some(end) = rest.find('>') else { break };
        let tag = &rest[1..end];
        let self_close = tag.ends_with('/');
        let tag = tag.trim_end_matches('/').trim();
        if let Some(body) = tag.strip_prefix("body ") {
            let name = attr(body, "name").unwrap_or("body").to_string();
            let local = parse_vec3(attr(body, "pos").unwrap_or("0 0 0"));
            let parent = stack.last().copied();
            let mut node = BodyNode::plain(&name);
            node.parent = parent;
            node.local = local;
            node.quat = parse_quat(attr(body, "quat").unwrap_or("1 0 0 0"));
            nodes.push(node);
            let index = nodes.len() - 1;
            if !self_close {
                stack.push(index);
            }
        } else if let Some(joint) = tag.strip_prefix("joint ") {
            if let Some(index) = stack.last().copied() {
                let kind = attr(joint, "type").unwrap_or("hinge");
                if kind != "free" {
                    if let Some(name) = attr(joint, "name") {
                        nodes[index].joint = joint_index(name);
                    }
                    nodes[index].axis = parse_vec3(attr(joint, "axis").unwrap_or("0 0 1"));
                }
            }
        } else if let Some(geom) = tag.strip_prefix("geom ") {
            if let Some(index) = stack.last().copied() {
                if let Some(mesh) = attr(geom, "mesh") {
                    nodes[index].mesh = Some(mesh.to_string());
                }
            }
        }
        rest = &rest[end + 1..];
    }
    if nodes.is_empty() {
        builtin_skeleton()
    } else {
        nodes
    }
}

fn attr<'a>(tag: &'a str, name: &str) -> Option<&'a str> {
    let marker = format!("{name}=\"");
    let start = tag.find(&marker)? + marker.len();
    let end = start + tag[start..].find('"')?;
    Some(&tag[start..end])
}

fn parse_vec3(text: &str) -> [f32; 3] {
    let mut values = [0.0; 3];
    for (index, part) in text.split_whitespace().take(3).enumerate() {
        values[index] = part.parse().unwrap_or(0.0);
    }
    values
}

fn parse_quat(text: &str) -> [f32; 4] {
    let mut values = [1.0, 0.0, 0.0, 0.0];
    for (index, part) in text.split_whitespace().take(4).enumerate() {
        values[index] = part.parse().unwrap_or(values[index]);
    }
    values
}

fn place(nodes: &[BodyNode], q: &[f32]) -> (Vec<[f32; 3]>, Vec<Mat3>) {
    let mut origin = vec![[0.0_f32; 3]; nodes.len()];
    let mut rotation = vec![Mat3::id(); nodes.len()];
    for (index, node) in nodes.iter().enumerate() {
        let (parent_pos, parent_rot) = node
            .parent
            .map(|parent| (origin[parent], rotation[parent]))
            .unwrap_or(([0.0; 3], Mat3::id()));
        let translated = add(parent_pos, parent_rot.mul_vec(node.local));
        let angle = node
            .joint
            .and_then(|joint| q.get(joint).copied())
            .unwrap_or(0.0);
        origin[index] = translated;
        rotation[index] = parent_rot
            .mul(Mat3::from_quat(node.quat))
            .mul(axis_angle(node.axis, angle));
    }
    (origin, rotation)
}

pub fn forward(nodes: &[BodyNode], q: &[f32]) -> Vec<LinkSegment> {
    let (origin, rotation) = place(nodes, q);
    let mut segments = Vec::new();
    for (index, node) in nodes.iter().enumerate() {
        if visual_overlay(node) {
            continue;
        }
        let translated = origin[index];
        let rot = rotation[index];
        let tip = if let Some(child) = nodes.iter().position(|other| other.parent == Some(index)) {
            add(translated, rot.mul_vec(nodes[child].local))
        } else {
            add(translated, rot.mul_vec([0.0, 0.0, -0.04]))
        };
        if distance(translated, tip) > 1e-4 {
            segments.push(LinkSegment {
                name: node.name.clone(),
                from: translated,
                to: tip,
            });
        }
    }
    let _ = JOINT_NAMES;
    segments
}

/// Body frames for the STL view. `rotation` is row-major in the MJCF frame.
pub fn body_poses(nodes: &[BodyNode], q: &[f32]) -> Vec<BodyPose> {
    let (origin, rotation) = place(nodes, q);
    nodes
        .iter()
        .enumerate()
        .map(|(index, node)| {
            let matrix = rotation[index];
            BodyPose {
                name: node.name.clone(),
                position: origin[index],
                rotation: [
                    matrix.0[0][0],
                    matrix.0[0][1],
                    matrix.0[0][2],
                    matrix.0[1][0],
                    matrix.0[1][1],
                    matrix.0[1][2],
                    matrix.0[2][0],
                    matrix.0[2][1],
                    matrix.0[2][2],
                ],
                joint: node.joint.map(|joint| JOINT_NAMES[joint].to_string()),
            }
        })
        .collect()
}

fn visual_overlay(node: &BodyNode) -> bool {
    node.asset.is_some() || matches!(node.name.as_str(), "head_link" | "d435i_link")
}

fn add(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn distance(a: [f32; 3], b: [f32; 3]) -> f32 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn knee_bend_moves_the_foot() {
        let nodes = builtin_skeleton();
        let straight = forward(&nodes, &[0.0; JOINT_COUNT]);
        let mut q = [0.0; JOINT_COUNT];
        q[joint_index("left_knee_joint").unwrap()] = 0.6;
        let bent = forward(&nodes, &q);
        let foot = |links: &[LinkSegment]| {
            links
                .iter()
                .find(|link| link.name == "left_foot")
                .unwrap()
                .to
        };
        assert!((foot(&straight)[0] - foot(&bent)[0]).abs() > 0.01);
    }

    #[test]
    fn yaw_turns_the_child_frame() {
        let nodes = vec![
            {
                let mut node = BodyNode::plain("root");
                node.joint = Some(0);
                node.local = [0.0, 0.0, 1.0];
                node
            },
            {
                let mut node = BodyNode::plain("child");
                node.parent = Some(0);
                node.local = [0.0, 0.2, 0.0];
                node
            },
        ];
        let mut q = [0.0; JOINT_COUNT];
        q[0] = std::f32::consts::FRAC_PI_2;
        let poses = body_poses(&nodes, &q);
        assert!((poses[0].position[2] - 1.0).abs() < 1e-5);
        assert!((poses[0].rotation[1] + 1.0).abs() < 1e-5);
        assert!((poses[1].position[0] + 0.2).abs() < 1e-4);
        assert!(poses[1].position[1].abs() < 1e-4);
        assert!((poses[1].position[2] - 1.0).abs() < 1e-4);
        assert_eq!(poses[0].joint.as_deref(), Some(JOINT_NAMES[0]));
        assert!(poses[1].joint.is_none());
    }

    #[test]
    fn mjcf_parser_keeps_joint_and_skips_free_joint() {
        let xml = r#"
        <mujoco>
          <worldbody>
            <body name="pelvis" pos="0 0 1">
              <joint name="floating_base_joint" type="free"/>
              <body name="thigh" pos="0 0.1 -0.05">
                <joint type="hinge"/>
                <joint name="left_thigh_pitch_joint" type="hinge" axis="0 1 0"/>
                <geom type="mesh" mesh="left_thigh_pitch_link"/>
              </body>
            </body>
          </worldbody>
        </mujoco>
        "#;
        let nodes = parse_mjcf_bodies(xml);
        assert!(nodes[0].joint.is_none());
        assert_eq!(nodes[1].joint, joint_index("left_thigh_pitch_joint"));
        assert_eq!(nodes[1].mesh.as_deref(), Some("left_thigh_pitch_link"));
        assert!((nodes[1].local[1] - 0.1).abs() < 1e-6);
        assert!(!parse_mjcf_bodies("no tags").is_empty());
        assert!(!parse_mjcf_bodies("<body name=\"open\"").is_empty());
        let closed = parse_mjcf_bodies("<body name=\"solo\" pos=\"bad 1 2\"/>");
        assert_eq!(closed[0].name, "solo");
        assert!(closed[0].joint.is_none());
        let outside = parse_mjcf_bodies(
            "<joint name=\"left_knee_joint\" type=\"hinge\" axis=\"0 0 0\"/><geom mesh=\"none\"/>",
        );
        assert!(outside[0].joint.is_none());
        let skipped = parse_mjcf_bodies(
            "<body name=\"parent\" pos=\"0 0 1\"><joint name=\"left_knee_joint\" type=\"hinge\" axis=\"0 0 0\"/><body name=\"child\" pos=\"0 0 0\"/></body>",
        );
        let links = forward(&skipped, &[0.4; JOINT_COUNT]);
        assert!(links.iter().all(|link| link.name != "parent"));
        let _ = axis_angle([0.0, 0.0, 0.0], 1.0);
        let _ = axis_angle([0.0, 1.0, 0.0], 0.0);
        let _ = attr("name=foo", "name");
        let _ = parse_vec3("nope");
        let _ = parse_quat("nope");
        let turned = parse_mjcf_bodies(
            "<body name=\"cam\" pos=\"0 0 0\" quat=\"0.866 0 0.5 0\"><geom mesh=\"d435i\"/></body>",
        );
        assert!((turned[0].quat[0] - 0.866).abs() < 1e-6);
        let poses = body_poses(&turned, &[0.0; JOINT_COUNT]);
        // 60 deg pitch about Y sends body +X toward +Z? y=0.5 w=0.866 is +60 deg about Y,
        // which maps +X to (0.5, 0, -0.866).
        assert!((poses[0].rotation[0] - 0.5).abs() < 1e-3);
        assert!(poses[0].rotation[6] < -0.8);
        let _ = Mat3::from_quat([0.0, 0.0, 0.0, 0.0]);
        let _ = BodyNode::plain("plain");
        let mut overlay = BodyNode::plain("head_link");
        overlay.parent = Some(0);
        overlay.local = [0.0, 0.0, 0.2];
        let mut nodes = vec![BodyNode::plain("torso"), overlay];
        nodes[1].asset = None;
        let links = forward(&nodes, &[0.0; JOINT_COUNT]);
        assert!(links.iter().all(|link| link.name != "head_link"));
        let mut meshed = BodyNode::plain("neck_link");
        meshed.parent = Some(0);
        meshed.asset = Some("appearance/neck.STL".into());
        meshed.local = [0.0, 0.0, 0.1];
        nodes.push(meshed);
        let links = forward(&nodes, &[0.0; JOINT_COUNT]);
        assert!(links.iter().all(|link| link.name != "neck_link"));
    }
}
