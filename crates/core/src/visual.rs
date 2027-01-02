//! Head shells, V2.0 structural STEP and the D435i body, hung on the torso.

use std::fs;
use std::path::{Path, PathBuf};

use serde::Deserialize;

use crate::error::{Error, Result};
use crate::fk::BodyNode;
use crate::model::configs_dir;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct OverlayFile {
    source: String,
    bodies: Vec<OverlayBody>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct OverlayBody {
    name: String,
    parent: String,
    pos: [f32; 3],
    #[serde(default = "identity_quat")]
    quat: [f32; 4],
    #[serde(default)]
    mesh: Option<String>,
    #[serde(default = "one")]
    scale: f32,
    #[serde(default = "stl_kind")]
    kind: String,
    source: String,
}

fn identity_quat() -> [f32; 4] {
    [1.0, 0.0, 0.0, 0.0]
}

fn one() -> f32 {
    1.0
}

fn stl_kind() -> String {
    "stl".into()
}

pub fn overlay_path() -> PathBuf {
    configs_dir().join("robots/roboto_origin_visual.yaml")
}

pub fn attach(nodes: &mut Vec<BodyNode>) {
    attach_from(nodes, &overlay_path());
}

fn attach_from(nodes: &mut Vec<BodyNode>, path: &Path) {
    if let Ok(overlay) = load(path) {
        attach_overlay(nodes, &overlay);
    }
}

fn load(path: &Path) -> Result<OverlayFile> {
    let text = fs::read_to_string(path).map_err(|error| Error::io(path, error))?;
    let overlay: OverlayFile = serde_yaml_ng::from_str(&text)
        .map_err(|error| Error::Config(format!("{}: {error}", path.display())))?;
    if overlay.source.trim().is_empty() {
        return Err(Error::Config(format!(
            "{} overlay is missing source",
            path.display()
        )));
    }
    for body in &overlay.bodies {
        if body.name.trim().is_empty()
            || body.parent.trim().is_empty()
            || body.source.trim().is_empty()
            || !body.scale.is_finite()
            || body.scale <= 0.0
        {
            return Err(Error::Config(format!(
                "{} body `{}` needs a parent, a source and a positive scale",
                path.display(),
                body.name
            )));
        }
    }
    Ok(overlay)
}

fn attach_overlay(nodes: &mut Vec<BodyNode>, overlay: &OverlayFile) {
    for body in &overlay.bodies {
        let Some(parent) = parent_index(nodes, &body.parent) else {
            continue;
        };
        if nodes.iter().any(|node| node.name == body.name) {
            continue;
        }
        nodes.push(BodyNode {
            name: body.name.clone(),
            parent: Some(parent),
            joint: None,
            axis: [0.0, 0.0, 1.0],
            local: body.pos,
            mesh: body.mesh.clone(),
            quat: body.quat,
            asset: body.mesh.clone(),
            scale: body.scale,
            kind: body.kind.clone(),
        });
    }
}

fn parent_index(nodes: &[BodyNode], name: &str) -> Option<usize> {
    nodes.iter().position(|node| node.name == name).or_else(|| {
        if name == "torso_link" {
            nodes.iter().position(|node| node.name == "torso")
        } else {
            None
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fk::{builtin_skeleton, parse_mjcf_bodies};

    #[test]
    fn overlay_hangs_the_head_and_camera_on_the_torso() {
        let overlay = load(&overlay_path()).unwrap();
        assert!(overlay.source.contains("rpo_appearance"));
        let mut nodes = parse_mjcf_bodies(
            "<body name=\"torso_link\" pos=\"0 0 0.2\"><joint name=\"torso_joint\" type=\"hinge\" axis=\"0 0 1\"/></body>",
        );
        attach_overlay(&mut nodes, &overlay);
        assert!(nodes.iter().any(|node| node.name == "head_link"));
        assert!(nodes.iter().any(|node| node.name == "d435i_link"));
        let camera = nodes.iter().find(|node| node.name == "d435i_link").unwrap();
        assert!((camera.local[0] - 0.0875).abs() < 1e-6);
        assert!((camera.quat[0] - 0.866).abs() < 1e-6);
        let neck = nodes.iter().find(|node| node.name == "neck_link").unwrap();
        assert_eq!(neck.asset.as_deref(), Some("appearance/neck.STL"));
        assert!((neck.scale - 0.001).abs() < 1e-9);
        attach_overlay(&mut nodes, &overlay);
        assert_eq!(
            nodes.iter().filter(|node| node.name == "head_link").count(),
            1
        );

        let mut skeleton = builtin_skeleton();
        attach(&mut skeleton);
        assert!(skeleton.iter().any(|node| node.name == "neck_link"));
        let parent = skeleton
            .iter()
            .find(|node| node.name == "neck_link")
            .unwrap()
            .parent
            .unwrap();
        assert_eq!(skeleton[parent].name, "torso");

        let mut orphan = vec![BodyNode::plain("root")];
        attach_overlay(&mut orphan, &overlay);
        assert_eq!(orphan.len(), 1);
        attach_from(&mut orphan, Path::new("/no/such/overlay.yaml"));
        assert_eq!(orphan.len(), 1);
        let unknown = OverlayFile {
            source: "test".into(),
            bodies: vec![OverlayBody {
                name: "ghost".into(),
                parent: "missing_link".into(),
                pos: [0.0, 0.0, 0.0],
                quat: identity_quat(),
                mesh: None,
                scale: 1.0,
                kind: stl_kind(),
                source: "test".into(),
            }],
        };
        attach_overlay(&mut skeleton, &unknown);
        assert!(!skeleton.iter().any(|node| node.name == "ghost"));

        let bad =
            std::env::temp_dir().join(format!("robospace-overlay-{}.yaml", std::process::id()));
        fs::write(&bad, "source: ''\nbodies: []\n").unwrap();
        assert!(load(&bad).is_err());
        fs::write(
            &bad,
            "source: test\nbodies:\n  - name: a\n    parent: b\n    pos: [0, 0, 0]\n    source: ''\n",
        )
        .unwrap();
        assert!(load(&bad).is_err());
        fs::write(&bad, "[\n").unwrap();
        assert!(load(&bad).is_err());
        assert!(load(Path::new("/no/such/overlay.yaml")).is_err());
        let _ = fs::remove_file(&bad);
        let _ = identity_quat();
        let _ = one();
        let _ = stl_kind();
    }
}
