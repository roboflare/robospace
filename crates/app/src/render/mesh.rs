//! CPU meshes and their GPU buffers.
//!
//! Robot geometry is STL, the same files the web client loads through
//! `/api/assets`. Parsing happens once at startup; per frame only the instance
//! transforms change.

use std::collections::HashMap;

use bytemuck::{Pod, Zeroable};
use eframe::egui_wgpu::wgpu;

/// Interleaved position/normal/colour. Colour is baked in so the ground can
/// carry a grid and the boxes their own tint without extra draw calls.
#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct Vertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 3],
}

const VERTEX_ATTRIBUTES: [wgpu::VertexAttribute; 3] =
    wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x3];

impl Vertex {
    pub fn layout() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Vertex>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &VERTEX_ATTRIBUTES,
        }
    }
}

/// A triangle mesh ready to be uploaded.
#[derive(Clone, Debug, Default)]
pub struct MeshData {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
}

impl MeshData {
    fn push_vertex(&mut self, position: [f32; 3], normal: [f32; 3], color: [f32; 3]) -> u32 {
        let index = self.vertices.len() as u32;
        self.vertices.push(Vertex {
            position,
            normal,
            color,
        });
        index
    }

    /// Append a quad `a b c d` (counter-clockwise seen from the front).
    fn push_quad(&mut self, corners: [[f32; 3]; 4], normal: [f32; 3], color: [f32; 3]) {
        let base = self.vertices.len() as u32;
        for corner in corners {
            self.push_vertex(corner, normal, color);
        }
        self.indices
            .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
}

/// Axis-aligned box with half extents `half` centred on `center`.
pub fn box_mesh(half: [f32; 3], center: [f32; 3], color: [f32; 3]) -> MeshData {
    let mut mesh = MeshData::default();
    let [hx, hy, hz] = half;
    let [cx, cy, cz] = center;
    let faces: [([f32; 3], [[f32; 3]; 4]); 6] = [
        (
            [0.0, 0.0, 1.0],
            [
                [cx - hx, cy - hy, cz + hz],
                [cx + hx, cy - hy, cz + hz],
                [cx + hx, cy + hy, cz + hz],
                [cx - hx, cy + hy, cz + hz],
            ],
        ),
        (
            [0.0, 0.0, -1.0],
            [
                [cx - hx, cy + hy, cz - hz],
                [cx + hx, cy + hy, cz - hz],
                [cx + hx, cy - hy, cz - hz],
                [cx - hx, cy - hy, cz - hz],
            ],
        ),
        (
            [1.0, 0.0, 0.0],
            [
                [cx + hx, cy - hy, cz - hz],
                [cx + hx, cy + hy, cz - hz],
                [cx + hx, cy + hy, cz + hz],
                [cx + hx, cy - hy, cz + hz],
            ],
        ),
        (
            [-1.0, 0.0, 0.0],
            [
                [cx - hx, cy + hy, cz - hz],
                [cx - hx, cy - hy, cz - hz],
                [cx - hx, cy - hy, cz + hz],
                [cx - hx, cy + hy, cz + hz],
            ],
        ),
        (
            [0.0, 1.0, 0.0],
            [
                [cx + hx, cy + hy, cz - hz],
                [cx - hx, cy + hy, cz - hz],
                [cx - hx, cy + hy, cz + hz],
                [cx + hx, cy + hy, cz + hz],
            ],
        ),
        (
            [0.0, -1.0, 0.0],
            [
                [cx - hx, cy - hy, cz - hz],
                [cx + hx, cy - hy, cz - hz],
                [cx + hx, cy - hy, cz + hz],
                [cx - hx, cy - hy, cz + hz],
            ],
        ),
    ];
    for (normal, corners) in faces {
        mesh.push_quad(corners, normal, color);
    }
    mesh
}

/// Parse a binary or ASCII STL.
///
/// Vertices are welded by position before normals are averaged: STL stores one
/// normal per facet, and drawing those directly makes a smooth shell look like
/// crumpled foil.
pub fn load_stl(bytes: &[u8]) -> Result<MeshData, String> {
    let triangles = if is_binary(bytes) {
        parse_binary(bytes)?
    } else {
        parse_ascii(bytes)?
    };
    Ok(weld(&triangles))
}

fn is_binary(bytes: &[u8]) -> bool {
    if bytes.len() < 84 {
        return false;
    }
    let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
    84 + count * 50 == bytes.len()
}

/// One facet: three corners in order.
type Triangle = [[f32; 3]; 3];

fn parse_binary(bytes: &[u8]) -> Result<Vec<Triangle>, String> {
    let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
    let mut triangles = Vec::with_capacity(count);
    for index in 0..count {
        let base = 84 + index * 50;
        let mut corners = [[0.0f32; 3]; 3];
        for (corner, offset) in corners.iter_mut().zip([12usize, 24, 36]) {
            for (axis, slot) in corner.iter_mut().enumerate() {
                let start = base + offset + axis * 4;
                *slot = f32::from_le_bytes([
                    bytes[start],
                    bytes[start + 1],
                    bytes[start + 2],
                    bytes[start + 3],
                ]);
            }
        }
        triangles.push(corners);
    }
    Ok(triangles)
}

fn parse_ascii(bytes: &[u8]) -> Result<Vec<Triangle>, String> {
    let text = std::str::from_utf8(bytes).map_err(|error| format!("not a text STL: {error}"))?;
    let mut triangles = Vec::new();
    let mut corners: Vec<[f32; 3]> = Vec::with_capacity(3);
    for line in text.lines() {
        let mut words = line.split_whitespace();
        if !matches!(words.next(), Some("vertex")) {
            continue;
        }
        let mut corner = [0.0f32; 3];
        for (slot, word) in corner.iter_mut().zip(words) {
            *slot = word.parse().unwrap_or(0.0);
        }
        corners.push(corner);
        if corners.len() == 3 {
            triangles.push([corners[0], corners[1], corners[2]]);
            corners.clear();
        }
    }
    if triangles.is_empty() {
        return Err("the STL has no facets".to_string());
    }
    Ok(triangles)
}

fn weld(triangles: &[Triangle]) -> MeshData {
    let mut lookup: HashMap<[i64; 3], u32> = HashMap::new();
    let mut mesh = MeshData {
        vertices: Vec::with_capacity(triangles.len()),
        indices: Vec::with_capacity(triangles.len() * 3),
    };
    let mut normals: Vec<[f32; 3]> = Vec::with_capacity(triangles.len());

    for triangle in triangles {
        let normal = face_normal(triangle);
        for corner in triangle {
            // 0.1 mm buckets: fine enough for a robot, coarse enough to weld.
            let key = [
                (corner[0] * 10_000.0).round() as i64,
                (corner[1] * 10_000.0).round() as i64,
                (corner[2] * 10_000.0).round() as i64,
            ];
            let index = *lookup.entry(key).or_insert_with(|| {
                let index = mesh.vertices.len() as u32;
                mesh.vertices.push(Vertex {
                    position: *corner,
                    normal: [0.0; 3],
                    color: [1.0; 3],
                });
                normals.push([0.0; 3]);
                index
            });
            let slot = &mut normals[index as usize];
            for axis in 0..3 {
                slot[axis] += normal[axis];
            }
            mesh.indices.push(index);
        }
    }

    for (vertex, normal) in mesh.vertices.iter_mut().zip(&normals) {
        let length = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
        vertex.normal = if length > 1e-6 {
            [normal[0] / length, normal[1] / length, normal[2] / length]
        } else {
            [0.0, 0.0, 1.0]
        };
    }
    mesh
}

fn face_normal(triangle: &Triangle) -> [f32; 3] {
    let [a, b, c] = *triangle;
    let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    // Unnormalised: the length is twice the triangle area, which weights the
    // average towards the larger facets.
    [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ]
}

/// Mesh that lives on the GPU for the lifetime of the app.
pub struct GpuMesh {
    pub vertex_buffer: wgpu::Buffer,
    pub index_buffer: wgpu::Buffer,
    pub index_count: u32,
}

impl GpuMesh {
    pub fn upload(device: &wgpu::Device, label: &str, data: &MeshData) -> Self {
        use wgpu::util::DeviceExt as _;
        let vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some(&format!("{label} vertices")),
            contents: bytemuck::cast_slice(&data.vertices),
            usage: wgpu::BufferUsages::VERTEX,
        });
        let index_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some(&format!("{label} indices")),
            contents: bytemuck::cast_slice(&data.indices),
            usage: wgpu::BufferUsages::INDEX,
        });
        Self {
            vertex_buffer,
            index_buffer,
            index_count: data.indices.len() as u32,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn binary_stl(triangles: &[Triangle]) -> Vec<u8> {
        let mut bytes = vec![0u8; 80];
        bytes.extend_from_slice(&(triangles.len() as u32).to_le_bytes());
        for triangle in triangles {
            for value in [0.0f32, 0.0, 1.0] {
                bytes.extend_from_slice(&value.to_le_bytes());
            }
            for corner in triangle {
                for value in corner {
                    bytes.extend_from_slice(&value.to_le_bytes());
                }
            }
            bytes.extend_from_slice(&[0, 0]);
        }
        bytes
    }

    #[test]
    fn binary_stl_welds_shared_corners() {
        let quad: [Triangle; 2] = [
            [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]],
            [[0.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
        ];
        let mesh = load_stl(&binary_stl(&quad)).expect("parses");
        assert_eq!(mesh.vertices.len(), 4, "the shared corners are welded");
        assert_eq!(mesh.indices.len(), 6);
        for vertex in &mesh.vertices {
            assert!((vertex.normal[2] - 1.0).abs() < 1e-5, "flat quad faces +z");
        }
    }

    #[test]
    fn ascii_stl_parses() {
        let text = "solid t\nfacet normal 0 0 1\nouter loop\n\
                    vertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\n\
                    endloop\nendfacet\nendsolid t\n";
        let mesh = load_stl(text.as_bytes()).expect("parses");
        assert_eq!(mesh.indices.len(), 3);
        assert_eq!(mesh.vertices.len(), 3);
    }

    #[test]
    fn a_box_has_twelve_triangles() {
        let mesh = box_mesh([0.5; 3], [0.0; 3], [1.0; 3]);
        assert_eq!(mesh.indices.len(), 36);
        assert_eq!(mesh.vertices.len(), 24);
    }
}
