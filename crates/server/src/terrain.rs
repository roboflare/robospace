//! Terrain geometry for the 3D view.
//!
//! The browser cannot read MJCF, and teaching it would duplicate the physics
//! description in a second language. Instead the server extracts just enough
//! shape information to draw the ground: a plane, a height-field image, or the
//! box list the stairs preset is built from.

use std::collections::HashMap;
use std::path::Path;

use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};
use robospace_core::Terrain;
use serde::Serialize;

/// One drawable box, in world coordinates.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct TerrainBox {
    /// Half extents, m.
    pub size: [f32; 3],
    /// Centre, m.
    pub position: [f32; 3],
}

/// How the client should draw the ground.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum TerrainKind {
    /// Infinite flat plane.
    Plane,
    /// Height field sampled from `image`.
    Hfield,
    /// Explicit box list.
    Boxes,
}

/// Everything the viewport needs to render the current terrain.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct TerrainScene {
    pub terrain: Terrain,
    pub kind: TerrainKind,
    /// Height-field image URL; only set for [`TerrainKind::Hfield`].
    #[serde(skip_serializing_if = "Option::is_none")]
    pub image: Option<String>,
    /// `[radius_x, radius_y, radius_z, base_z]` for height fields,
    /// `[half_x, half_y, 0, 0]` for planes.
    pub size: [f32; 4],
    /// Height-field origin, m.
    pub position: [f32; 3],
    pub boxes: Vec<TerrainBox>,
}

impl TerrainScene {
    fn plane(terrain: Terrain, half: f32) -> Self {
        Self {
            terrain,
            kind: TerrainKind::Plane,
            image: None,
            size: [half, half, 0.0, 0.0],
            position: [0.0; 3],
            boxes: Vec::new(),
        }
    }
}

/// Read `mjcf` and describe its ground for the viewport.
pub fn build(terrain: Terrain, mjcf: &Path) -> Result<TerrainScene, String> {
    if terrain == Terrain::Flat {
        return Ok(TerrainScene::plane(terrain, 20.0));
    }

    let text = std::fs::read_to_string(mjcf)
        .map_err(|error| format!("reading {}: {error}", mjcf.display()))?;

    let mut reader = Reader::from_str(&text);
    let mut body_offsets: Vec<[f32; 3]> = Vec::new();
    let mut height_field: Option<(String, [f32; 4])> = None;
    let mut height_field_pos = [0.0f32; 3];
    let mut boxes = Vec::new();

    loop {
        let event = reader
            .read_event()
            .map_err(|error| format!("parsing {}: {error}", mjcf.display()))?;
        let empty = matches!(&event, Event::Empty(_));
        match event {
            Event::Start(element) | Event::Empty(element) => {
                let name = element.name();
                let attributes = attributes(&element);
                match name.as_ref() {
                    "body" => {
                        if !empty {
                            let own = vector3(&attributes, "pos");
                            let parent = body_offsets.last().copied().unwrap_or([0.0; 3]);
                            body_offsets.push(add(parent, own));
                        }
                    }
                    "hfield" => {
                        if let (Some(file), Some(size)) =
                            (attributes.get("file"), attributes.get("size"))
                        {
                            height_field = Some((file.clone(), vector4(size)));
                        }
                    }
                    "geom" => {
                        let kind = attributes.get("type").map(String::as_str);
                        let size = attributes.get("size").map(|value| vector3_str(value));
                        let pos = vector3(&attributes, "pos");
                        match kind {
                            Some("hfield") => height_field_pos = pos,
                            Some("plane") => {}
                            _ => {
                                // Stairs geoms take their type from a default
                                // class, so anything sized and inside a body is
                                // drawn as a box.
                                if let (Some(size), Some(offset)) =
                                    (size, body_offsets.last().copied())
                                {
                                    if size.iter().any(|extent| *extent > 0.0) {
                                        boxes.push(TerrainBox {
                                            size,
                                            position: add(offset, pos),
                                        });
                                    }
                                }
                            }
                        }
                    }
                    _ => {}
                }
            }
            Event::End(element) => {
                if element.name().as_ref() == "body" {
                    body_offsets.pop();
                }
            }
            Event::Eof => break,
            _ => {}
        }
    }

    if let Some((file, size)) = height_field {
        let bundle_path = format!("description/terrain_assets/{}", file_name(&file));
        let entry = robospace_core::assets::manifest::file(&bundle_path)
            .ok_or_else(|| format!("height field `{file}` is not part of the pinned bundle"))?;
        let image = format!(
            "/api/assets/{}/{}",
            entry.sha256,
            file_name(entry.bundle_path)
        );
        return Ok(TerrainScene {
            terrain,
            kind: TerrainKind::Hfield,
            image: Some(image),
            size,
            position: height_field_pos,
            boxes: Vec::new(),
        });
    }

    if !boxes.is_empty() {
        return Ok(TerrainScene {
            terrain,
            kind: TerrainKind::Boxes,
            image: None,
            size: [20.0, 20.0, 0.0, 0.0],
            position: [0.0; 3],
            boxes,
        });
    }

    Ok(TerrainScene::plane(terrain, 20.0))
}

fn attributes(element: &BytesStart<'_>) -> HashMap<String, String> {
    element
        .attributes()
        .flatten()
        .filter_map(|attribute| {
            let key = attribute.key.as_ref().to_string();
            let value = attribute
                .normalized_value(quick_xml::XmlVersion::Implicit1_0)
                .ok()?
                .into_owned();
            Some((key, value))
        })
        .collect()
}

fn vector3(attributes: &HashMap<String, String>, key: &str) -> [f32; 3] {
    attributes
        .get(key)
        .map_or([0.0; 3], |value| vector3_str(value))
}

fn vector3_str(value: &str) -> [f32; 3] {
    let mut out = [0.0f32; 3];
    for (slot, text) in out.iter_mut().zip(value.split_whitespace()) {
        *slot = text.parse().unwrap_or(0.0);
    }
    out
}

fn vector4(value: &str) -> [f32; 4] {
    let mut out = [0.0f32; 4];
    for (slot, text) in out.iter_mut().zip(value.split_whitespace()) {
        *slot = text.parse().unwrap_or(0.0);
    }
    out
}

fn add(left: [f32; 3], right: [f32; 3]) -> [f32; 3] {
    [left[0] + right[0], left[1] + right[1], left[2] + right[2]]
}

fn file_name(path: &str) -> &str {
    path.rsplit(['/', '\\']).next().unwrap_or(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    fn mjcf(contents: &str) -> tempfile::NamedTempFile {
        let mut file = tempfile::NamedTempFile::new().unwrap();
        file.write_all(contents.as_bytes()).unwrap();
        file.flush().unwrap();
        file
    }

    #[test]
    fn numbers_parse_defensively() {
        assert_eq!(vector3_str("1 2 3"), [1.0, 2.0, 3.0]);
        assert_eq!(vector3_str("1"), [1.0, 0.0, 0.0]);
        assert_eq!(vector3_str("1 x 3"), [1.0, 0.0, 3.0]);
        assert_eq!(vector4("10 5 0.2 .1"), [10.0, 5.0, 0.2, 0.1]);
        assert_eq!(file_name("a/b/c.png"), "c.png");
    }

    #[test]
    fn flat_never_reads_the_file() {
        let scene = build(Terrain::Flat, Path::new("/definitely/not/here.xml")).unwrap();
        assert_eq!(scene.terrain, Terrain::Flat);
        assert_eq!(scene.kind, TerrainKind::Plane);
        assert_eq!(scene.size, [20.0, 20.0, 0.0, 0.0]);
        assert_eq!(scene.position, [0.0; 3]);
        assert!(scene.boxes.is_empty());
        assert!(scene.image.is_none());
    }

    #[test]
    fn nested_bodies_accumulate_their_offsets() {
        let file = mjcf(
            r#"<mujoco><worldbody>
  <body pos="1 0 0">
    <body pos="0 2 0">
      <geom size="0.5 0.5 0.1" pos="0 0 0.3"/>
    </body>
    <geom size="1 1 0.2"/>
  </body>
</worldbody></mujoco>"#,
        );
        let scene = build(Terrain::Stairs, file.path()).unwrap();
        assert_eq!(scene.kind, TerrainKind::Boxes);
        assert_eq!(scene.boxes.len(), 2);
        // The inner box is the child body's offset plus its own position.
        assert_eq!(scene.boxes[0].position, [1.0, 2.0, 0.3]);
        assert_eq!(scene.boxes[0].size, [0.5, 0.5, 0.1]);
        // The sibling geom only sees the outer body's offset.
        assert_eq!(scene.boxes[1].position, [1.0, 0.0, 0.0]);
    }

    #[test]
    fn geoms_without_extent_are_not_boxes() {
        let file = mjcf(
            r#"<mujoco><worldbody>
  <body>
    <geom size="0 0 0"/>
    <geom type="plane" size="10 10 1"/>
    <geom/>
  </body>
</worldbody></mujoco>"#,
        );
        let scene = build(Terrain::Stairs, file.path()).unwrap();
        assert_eq!(scene.kind, TerrainKind::Plane);
        assert!(scene.boxes.is_empty());
    }

    #[test]
    fn a_height_field_becomes_an_asset_url() {
        let file = mjcf(
            r#"<mujoco><asset>
  <hfield name="ground" file="terrain_hfield.png" size="10 5 0.2 0.1"/>
</asset><worldbody>
  <geom type="hfield" pos="0 0 -0.1"/>
</worldbody></mujoco>"#,
        );
        let scene = build(Terrain::Rough, file.path()).unwrap();
        assert_eq!(scene.kind, TerrainKind::Hfield);
        assert_eq!(scene.size, [10.0, 5.0, 0.2, 0.1]);
        assert_eq!(scene.position, [0.0, 0.0, -0.1]);
        assert!(scene.boxes.is_empty());
        let image = scene.image.unwrap();
        assert!(image.starts_with("/api/assets/"), "{image}");
        assert!(image.ends_with("/terrain_hfield.png"), "{image}");
    }

    #[test]
    fn an_unpinned_height_field_is_an_error() {
        let file = mjcf(
            r#"<mujoco><asset>
  <hfield file="moon.png" size="1 1 1 1"/>
</asset></mujoco>"#,
        );
        let error = build(Terrain::Rough, file.path()).unwrap_err();
        assert!(error.contains("not part of the pinned bundle"), "{error}");
    }

    #[test]
    fn a_missing_file_reports_the_path() {
        let error = build(Terrain::Stairs, Path::new("/definitely/not/here.xml")).unwrap_err();
        assert!(
            error.starts_with("reading /definitely/not/here.xml"),
            "{error}"
        );
    }

    #[test]
    fn malformed_xml_reports_the_parse_failure() {
        let file = mjcf("<mujoco><worldbody></mujoco>");
        let error = build(Terrain::Stairs, file.path()).unwrap_err();
        assert!(error.starts_with("parsing "), "{error}");
    }
}
