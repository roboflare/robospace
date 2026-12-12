//! Ground geometry for the viewport.
//!
//! The server already reduced the MJCF to a plane, a height-field image or a
//! box list (`/api/terrain`); this module turns that description into triangles.
//! Nothing is re-derived from the physics file here.

use robospace_core::assets::{AssetLayout, manifest};
use robospace_server::{TerrainKind, TerrainScene};

use super::mesh::{MeshData, box_mesh};

/// Samples per side of the height-field mesh. The upstream image is 667²,
/// which is far more triangles than the viewport needs.
const FIELD_SEGMENTS: usize = 160;

const GROUND: [f32; 3] = [0.021, 0.029, 0.041];
const GROUND_ALT: [f32; 3] = [0.027, 0.037, 0.052];
const HEIGHTFIELD: [f32; 3] = [0.055, 0.071, 0.098];
const STAIR: [f32; 3] = [0.30, 0.20, 0.11];

/// Build the drawable ground for `scene`.
pub fn build_terrain(scene: &TerrainScene, layout: &AssetLayout) -> Result<MeshData, String> {
    match scene.kind {
        TerrainKind::Hfield => height_field(scene, layout),
        TerrainKind::Boxes => Ok(boxes(scene)),
        TerrainKind::Plane => Ok(plane(scene.size[0].max(1.0))),
    }
}

/// Flat ground with a one-metre checker, so motion is visible.
fn plane(half: f32) -> MeshData {
    let steps = (half * 2.0).round().clamp(4.0, 60.0) as usize;
    let step = half * 2.0 / steps as f32;
    let mut mesh = MeshData::default();
    for row in 0..steps {
        for column in 0..steps {
            let x0 = -half + column as f32 * step;
            let y0 = -half + row as f32 * step;
            let color = if (row + column) % 2 == 0 {
                GROUND
            } else {
                GROUND_ALT
            };
            mesh_quad(
                &mut mesh,
                [
                    [x0, y0, 0.0],
                    [x0 + step, y0, 0.0],
                    [x0 + step, y0 + step, 0.0],
                    [x0, y0 + step, 0.0],
                ],
                color,
            );
        }
    }
    mesh
}

fn boxes(scene: &TerrainScene) -> MeshData {
    let mut mesh = plane(scene.size[0].max(1.0));
    for entry in &scene.boxes {
        let block = box_mesh(entry.size, entry.position, STAIR);
        append(&mut mesh, block);
    }
    mesh
}

fn height_field(scene: &TerrainScene, layout: &AssetLayout) -> Result<MeshData, String> {
    let url = scene
        .image
        .as_deref()
        .ok_or("the height-field terrain has no image")?;
    let bytes = read_asset(url, layout)?;
    let (width, height, heights) = decode_heights(&bytes)?;
    if width < 2 || height < 2 {
        return Err(format!(
            "height field is {width}x{height}, needs at least 2x2"
        ));
    }

    let side = FIELD_SEGMENTS;
    let mut samples = vec![0.0f32; side * side];
    for row in 0..side {
        for column in 0..side {
            let source_x = column * width / side;
            let source_y = row * height / side;
            samples[row * side + column] =
                heights[source_y.min(height - 1) * width + source_x.min(width - 1)];
        }
    }
    // MuJoCo puts the bulk of the field at `base` and lets pits and peaks
    // deviate around it, which is where the robot stands; anchor the mesh the
    // same way so the drawn ground meets the feet.
    let anchor = mode(&samples);

    let [radius_x, radius_y, radius_z, base] = scene.size;
    let [offset_x, offset_y, offset_z] = scene.position;
    let mut positions = Vec::with_capacity(side * side);
    for row in 0..side {
        for column in 0..side {
            let u = column as f32 / (side - 1) as f32;
            let v = row as f32 / (side - 1) as f32;
            let elevation = samples[row * side + column];
            positions.push([
                offset_x - radius_x + 2.0 * radius_x * u,
                offset_y + radius_y - 2.0 * radius_y * v,
                offset_z + base + (elevation - anchor) * radius_z,
            ]);
        }
    }

    let mut normals = vec![[0.0f32; 3]; side * side];
    let mut indices = Vec::with_capacity((side - 1) * (side - 1) * 6);
    for row in 0..side - 1 {
        for column in 0..side - 1 {
            let a = (row * side + column) as u32;
            let b = a + 1;
            let c = a + side as u32 + 1;
            let d = a + side as u32;
            // Two triangles, wound so their normal points up.
            indices.extend_from_slice(&[a, d, c, a, c, b]);
            accumulate_normal(&positions, &mut normals, [a, d, c]);
            accumulate_normal(&positions, &mut normals, [a, c, b]);
        }
    }

    let mut mesh = MeshData {
        vertices: Vec::with_capacity(side * side),
        indices,
    };
    for (position, normal) in positions.iter().zip(&normals) {
        let length = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
        let normal = if length > 1e-6 {
            [normal[0] / length, normal[1] / length, normal[2] / length]
        } else {
            [0.0, 0.0, 1.0]
        };
        mesh.vertices.push(super::mesh::Vertex {
            position: *position,
            normal,
            color: HEIGHTFIELD,
        });
    }
    Ok(mesh)
}

/// Read a `/api/assets/{sha}/{name}` URL from the pinned bundle.
fn read_asset(url: &str, layout: &AssetLayout) -> Result<Vec<u8>, String> {
    let mut parts = url.trim_start_matches('/').split('/');
    let (Some("api"), Some("assets"), Some(sha), Some(name), None) = (
        parts.next(),
        parts.next(),
        parts.next(),
        parts.next(),
        parts.next(),
    ) else {
        return Err(format!("`{url}` is not an asset URL"));
    };
    let entry = manifest::FILES
        .iter()
        .find(|file| file.sha256 == sha)
        .ok_or_else(|| format!("no pinned asset with hash {sha}"))?;
    if !entry.bundle_path.ends_with(name) {
        return Err(format!("hash {sha} is {}, not {name}", entry.bundle_path));
    }
    let path = layout.bundle_dir().join(entry.bundle_path);
    std::fs::read(&path).map_err(|error| {
        format!(
            "reading {}: {error}; run `robospace assets fetch rpo`",
            path.display()
        )
    })
}

/// Decode the height map into `0.0..=1.0` samples, row-major.
fn decode_heights(bytes: &[u8]) -> Result<(usize, usize, Vec<f32>), String> {
    let decoder = png::Decoder::new(std::io::Cursor::new(bytes));
    let mut reader = decoder
        .read_info()
        .map_err(|error| format!("height field is not a PNG: {error}"))?;
    let mut buffer = vec![
        0u8;
        reader
            .output_buffer_size()
            .ok_or("the height field is too large to decode")?
    ];
    let info = reader
        .next_frame(&mut buffer)
        .map_err(|error| format!("decoding the height field: {error}"))?;
    let width = info.width as usize;
    let height = info.height as usize;
    let channels = match info.color_type {
        png::ColorType::Grayscale => 1,
        png::ColorType::GrayscaleAlpha => 2,
        png::ColorType::Rgb => 3,
        png::ColorType::Rgba => 4,
        other => return Err(format!("height field colour type {other:?} is unsupported")),
    };

    let mut samples = Vec::with_capacity(width * height);
    match info.bit_depth {
        png::BitDepth::Sixteen => {
            for index in 0..width * height {
                let at = index * channels * 2;
                samples.push(u16::from_be_bytes([buffer[at], buffer[at + 1]]) as f32 / 65535.0);
            }
        }
        png::BitDepth::Eight => {
            for index in 0..width * height {
                samples.push(buffer[index * channels] as f32 / 255.0);
            }
        }
        other => return Err(format!("height field bit depth {other:?} is unsupported")),
    }
    Ok((width, height, samples))
}

/// Most common sample, quantised so a noisy map still has a mode.
fn mode(values: &[f32]) -> f32 {
    let mut buckets = [0u32; 256];
    for value in values {
        let bucket = (value * 255.0).round().clamp(0.0, 255.0) as usize;
        buckets[bucket] += 1;
    }
    let mut best = 0;
    for (index, count) in buckets.iter().enumerate() {
        if *count > buckets[best] {
            best = index;
        }
    }
    best as f32 / 255.0
}

fn accumulate_normal(positions: &[[f32; 3]], normals: &mut [[f32; 3]], [a, b, c]: [u32; 3]) {
    let [p0, p1, p2] = [
        positions[a as usize],
        positions[b as usize],
        positions[c as usize],
    ];
    let u = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let v = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let normal = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    for index in [a, b, c] {
        let slot = &mut normals[index as usize];
        for axis in 0..3 {
            slot[axis] += normal[axis];
        }
    }
}

fn mesh_quad(mesh: &mut MeshData, corners: [[f32; 3]; 4], color: [f32; 3]) {
    let base = mesh.vertices.len() as u32;
    for corner in corners {
        mesh.vertices.push(super::mesh::Vertex {
            position: corner,
            normal: [0.0, 0.0, 1.0],
            color,
        });
    }
    mesh.indices
        .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
}

fn append(mesh: &mut MeshData, mut other: MeshData) {
    let base = mesh.vertices.len() as u32;
    mesh.vertices.append(&mut other.vertices);
    mesh.indices
        .extend(other.indices.iter().map(|index| index + base));
}

#[cfg(test)]
mod tests {
    use super::*;
    use robospace_core::Terrain;
    use robospace_server::TerrainBox;

    #[test]
    fn a_plane_is_double_sided_from_above() {
        let mesh = plane(4.0);
        assert_eq!(mesh.vertices.len(), 64 * 4, "eight by eight checker");
        assert_eq!(mesh.indices.len(), 64 * 6);
        assert!(mesh.vertices.iter().all(|vertex| vertex.position[2] == 0.0));
    }

    #[test]
    fn boxes_sit_on_the_plane() {
        let scene = TerrainScene {
            terrain: Terrain::Stairs,
            kind: TerrainKind::Boxes,
            image: None,
            size: [4.0, 4.0, 0.0, 0.0],
            position: [0.0; 3],
            boxes: vec![TerrainBox {
                size: [0.5, 0.5, 0.1],
                position: [1.0, 0.0, 0.1],
            }],
        };
        let mesh = boxes(&scene);
        assert_eq!(mesh.indices.len(), 64 * 6 + 36);
    }

    #[test]
    fn plane_mesh_density_is_clamped() {
        let tiny = plane(0.0);
        let huge = plane(1_000.0);
        assert_eq!(tiny.vertices.len(), 4 * 4 * 4, "four steps per side");
        assert_eq!(huge.vertices.len(), 60 * 60 * 4, "sixty steps per side");
        let dark = tiny
            .vertices
            .iter()
            .filter(|vertex| vertex.color == GROUND)
            .count();
        let light = tiny
            .vertices
            .iter()
            .filter(|vertex| vertex.color == GROUND_ALT)
            .count();
        assert_eq!(dark + light, tiny.vertices.len());
        assert!(dark > 0 && light > 0, "the checker alternates two colours");
    }

    #[test]
    fn a_plane_scene_builds_the_ground() {
        let scene = TerrainScene {
            terrain: Terrain::Flat,
            kind: TerrainKind::Plane,
            image: None,
            size: [2.0, 2.0, 0.0, 0.0],
            position: [0.0; 3],
            boxes: Vec::new(),
        };
        let mesh = build_terrain(&scene, &AssetLayout::discover()).expect("a plane mesh");
        assert_eq!(mesh.vertices.len(), 4 * 4 * 4);
    }

    #[test]
    fn the_mode_finds_the_plateau() {
        let values = [0.5, 0.5, 0.5, 0.9];
        assert!((mode(&values) - 0.5).abs() < 0.01);
        assert_eq!(mode(&[]), 0.0);
    }

    #[test]
    fn an_asset_url_must_have_four_segments() {
        let layout = AssetLayout::discover();
        assert!(read_asset("/api/assets/abc", &layout).is_err());
        assert!(read_asset("/api/assets/abc/def/extra", &layout).is_err());
        assert!(read_asset("not-a-url", &layout).is_err());
        assert!(read_asset("/api/assets/unknown/thing.png", &layout).is_err());

        let entry = manifest::FILES[0];
        let wrong_name = format!("/api/assets/{}/wrong-name.bin", entry.sha256);
        let error = read_asset(&wrong_name, &layout).unwrap_err();
        assert!(error.contains("not wrong-name.bin"), "{error}");
    }

    /// A PNG encoded in memory, so the decoder is tested without the bundle.
    fn png_bytes(
        width: u32,
        height: u32,
        color: png::ColorType,
        depth: png::BitDepth,
        data: &[u8],
    ) -> Vec<u8> {
        let mut out = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut out, width, height);
            encoder.set_color(color);
            encoder.set_depth(depth);
            let mut writer = encoder.write_header().expect("png header");
            writer.write_image_data(data).expect("png data");
        }
        out
    }

    #[test]
    fn an_eight_bit_height_field_decodes_to_unit_samples() {
        let bytes = png_bytes(
            2,
            2,
            png::ColorType::Grayscale,
            png::BitDepth::Eight,
            &[0, 51, 102, 255],
        );
        let (width, height, samples) = decode_heights(&bytes).unwrap();
        assert_eq!((width, height), (2, 2));
        assert_eq!(samples[0], 0.0);
        assert!((samples[1] - 0.2).abs() < 1e-6);
        assert!((samples[3] - 1.0).abs() < 1e-6);
    }

    #[test]
    fn a_sixteen_bit_height_field_decodes_to_unit_samples() {
        let mut data = Vec::new();
        for value in [0u16, 32_767, 65_535] {
            data.extend_from_slice(&value.to_be_bytes());
        }
        let bytes = png_bytes(
            3,
            1,
            png::ColorType::Grayscale,
            png::BitDepth::Sixteen,
            &data,
        );
        let (_, _, samples) = decode_heights(&bytes).unwrap();
        assert_eq!(samples[0], 0.0);
        assert!((samples[1] - 0.5).abs() < 1e-3);
        assert!((samples[2] - 1.0).abs() < 1e-6);
    }

    #[test]
    fn every_channel_layout_uses_the_first_channel() {
        for (color, channels) in [
            (png::ColorType::Grayscale, 1usize),
            (png::ColorType::GrayscaleAlpha, 2),
            (png::ColorType::Rgb, 3),
            (png::ColorType::Rgba, 4),
        ] {
            let data: Vec<u8> = (0..4u8)
                .flat_map(|index| {
                    let mut pixel = vec![0u8; channels];
                    pixel[0] = index * 60;
                    pixel
                })
                .collect();
            let bytes = png_bytes(2, 2, color, png::BitDepth::Eight, &data);
            let (_, _, samples) = decode_heights(&bytes).unwrap();
            assert_eq!(samples.len(), 4, "{color:?}");
            assert!((samples[2] - 120.0 / 255.0).abs() < 1e-6, "{color:?}");
        }
    }

    #[test]
    fn a_file_that_is_not_a_png_is_reported() {
        let error = decode_heights(b"not a png").unwrap_err();
        assert!(error.contains("not a PNG"), "{error}");
    }

    #[test]
    fn an_indexed_png_is_reported_as_unsupported() {
        let mut out = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut out, 2, 2);
            encoder.set_color(png::ColorType::Indexed);
            encoder.set_depth(png::BitDepth::Eight);
            encoder.set_palette(vec![0, 0, 0, 255, 255, 255]);
            let mut writer = encoder.write_header().expect("png header");
            writer.write_image_data(&[0, 1, 0, 1]).expect("png data");
        }
        let error = decode_heights(&out).unwrap_err();
        assert!(error.contains("unsupported"), "{error}");
    }

    #[test]
    fn an_unsupported_bit_depth_is_reported() {
        let bytes = png_bytes(
            2,
            2,
            png::ColorType::Grayscale,
            png::BitDepth::Four,
            &[0x00, 0x0F],
        );
        let error = decode_heights(&bytes).unwrap_err();
        assert!(error.contains("bit depth"), "{error}");
    }

    #[test]
    fn a_height_field_without_an_image_is_reported() {
        let scene = TerrainScene {
            terrain: Terrain::Rough,
            kind: TerrainKind::Hfield,
            image: None,
            size: [4.0, 4.0, 0.3, 0.1],
            position: [0.0; 3],
            boxes: Vec::new(),
        };
        let layout = AssetLayout::discover();
        let error = build_terrain(&scene, &layout).unwrap_err();
        assert!(error.contains("no image"), "{error}");
    }

    #[test]
    fn the_pinned_height_field_builds_a_mesh() {
        let layout = AssetLayout::discover();
        let entry = manifest::FILES
            .iter()
            .find(|file| file.bundle_path.ends_with(".png"))
            .expect("the pinned bundle declares a height field");
        if !layout.bundle_dir().join(entry.bundle_path).is_file() {
            eprintln!("skipping the_pinned_height_field_builds_a_mesh: no bundle installed");
            return;
        }
        // The URL's last segment has to be the file's own name: the loader
        // checks it against the pinned path for that hash.
        let name = entry.bundle_path.rsplit('/').next().expect("a file name");
        let scene = TerrainScene {
            terrain: Terrain::Rough,
            kind: TerrainKind::Hfield,
            image: Some(format!("/api/assets/{}/{name}", entry.sha256)),
            size: [4.0, 4.0, 0.3, 0.1],
            position: [0.0; 3],
            boxes: Vec::new(),
        };
        let mesh = build_terrain(&scene, &layout).expect("the height field builds");
        assert!(!mesh.vertices.is_empty());
        assert!(!mesh.indices.is_empty());
        assert!(mesh.vertices.iter().all(|vertex| vertex.normal[2] > 0.0));
    }
}
