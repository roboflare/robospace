//! The wgpu side of the viewport.
//!
//! Drawing goes into egui's own render pass through `egui_wgpu::CallbackTrait`,
//! so the 3D view is a widget rather than a second window. `prepare()` uploads
//! the camera and the per-link instance transforms; `paint()` issues one indexed
//! draw per link. The pass carries a depth buffer because `NativeOptions` asks
//! for one (`depth_buffer: 24`).

use std::sync::Arc;

use bytemuck::{Pod, Zeroable};
use eframe::egui;
use eframe::egui_wgpu::{self, wgpu};
use glam::{Mat4, Vec3};

use super::mesh::GpuMesh;

/// Upper bound on draws per frame: 24 links, a terrain and the stair boxes.
pub const MAX_INSTANCES: usize = 256;

const INSTANCE_SIZE: u64 = std::mem::size_of::<Instance>() as u64;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct CameraUniform {
    pub view_proj: [[f32; 4]; 4],
    /// `xyz` is the eye position, `w` unused.
    pub eye: [f32; 4],
    /// `xyz` is the direction towards the light, `w` unused.
    pub light: [f32; 4],
}

impl CameraUniform {
    pub fn new(view_proj: Mat4, eye: Vec3) -> Self {
        Self {
            view_proj: view_proj.to_cols_array_2d(),
            eye: eye.extend(0.0).to_array(),
            light: Vec3::new(0.45, 0.35, 0.82)
                .normalize()
                .extend(0.0)
                .to_array(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Instance {
    model: [[f32; 4]; 4],
    color: [f32; 4],
}

const INSTANCE_ATTRIBUTES: [wgpu::VertexAttribute; 5] = wgpu::vertex_attr_array![
    3 => Float32x4,
    4 => Float32x4,
    5 => Float32x4,
    6 => Float32x4,
    7 => Float32x4,
];

impl Instance {
    /// The transforms ride in as instanced vertex attributes rather than a
    /// uniform array: `max_uniform_buffer_binding_size` is 16 KiB on downlevel
    /// backends (the GLES path WSLg gives us), which a 256-entry array of
    /// matrices overruns, and a vertex buffer has no such ceiling.
    fn layout() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Instance>() as u64,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &INSTANCE_ATTRIBUTES,
        }
    }
}

/// One indexed draw: which mesh, where, and what tint.
pub struct DrawItem {
    pub mesh: Arc<GpuMesh>,
    pub model: Mat4,
    pub color: [f32; 4],
}

/// Long-lived GPU state, stored in egui's callback resources so it survives
/// frames without the app holding on to wgpu handles.
pub struct ViewportResources {
    pipeline: wgpu::RenderPipeline,
    camera_buffer: wgpu::Buffer,
    camera_bind_group: wgpu::BindGroup,
    instance_buffer: wgpu::Buffer,
}

impl ViewportResources {
    pub fn new(device: &wgpu::Device, target_format: wgpu::TextureFormat) -> Self {
        use wgpu::util::DeviceExt as _;

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("robospace viewport"),
            source: wgpu::ShaderSource::Wgsl(include_str!("viewport.wgsl").into()),
        });

        let camera_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("viewport camera"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: wgpu::BufferSize::new(
                        std::mem::size_of::<CameraUniform>() as u64
                    ),
                },
                count: None,
            }],
        });

        let camera_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("viewport camera"),
            contents: bytemuck::bytes_of(&CameraUniform::new(Mat4::IDENTITY, Vec3::ZERO)),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let instance_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("viewport instances"),
            size: INSTANCE_SIZE * MAX_INSTANCES as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let camera_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("viewport camera"),
            layout: &camera_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: camera_buffer.as_entire_binding(),
            }],
        });

        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("viewport"),
            bind_group_layouts: &[Some(&camera_layout)],
            immediate_size: 0,
        });

        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("viewport"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_main"),
                buffers: &[
                    Some(super::mesh::Vertex::layout()),
                    Some(Instance::layout()),
                ],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::REPLACE),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                // STL winding is not guaranteed across exporters, and a culled
                // facet is a hole in the robot; depth testing is enough.
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth24Plus,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::Less),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        });

        Self {
            pipeline,
            camera_buffer,
            camera_bind_group,
            instance_buffer,
        }
    }
}

/// One frame of viewport data.
pub struct ViewportCallback {
    pub draws: Vec<DrawItem>,
    pub camera: CameraUniform,
}

impl egui_wgpu::CallbackTrait for ViewportCallback {
    fn prepare(
        &self,
        _device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen_descriptor: &egui_wgpu::ScreenDescriptor,
        _encoder: &mut wgpu::CommandEncoder,
        resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        if let Some(resources) = resources.get::<ViewportResources>() {
            queue.write_buffer(
                &resources.camera_buffer,
                0,
                bytemuck::bytes_of(&self.camera),
            );
            let count = self.draws.len().min(MAX_INSTANCES);
            let instances: Vec<Instance> = self.draws[..count]
                .iter()
                .map(|draw| Instance {
                    model: draw.model.to_cols_array_2d(),
                    color: draw.color,
                })
                .collect();
            if !instances.is_empty() {
                queue.write_buffer(
                    &resources.instance_buffer,
                    0,
                    bytemuck::cast_slice(&instances),
                );
            }
        }
        Vec::new()
    }

    fn paint(
        &self,
        info: egui::PaintCallbackInfo,
        pass: &mut wgpu::RenderPass<'static>,
        resources: &egui_wgpu::CallbackResources,
    ) {
        let Some(resources) = resources.get::<ViewportResources>() else {
            return;
        };
        let viewport = info.viewport_in_pixels();
        if viewport.width_px <= 0 || viewport.height_px <= 0 {
            return;
        }
        pass.set_viewport(
            viewport.left_px as f32,
            viewport.top_px as f32,
            viewport.width_px as f32,
            viewport.height_px as f32,
            0.0,
            1.0,
        );
        pass.set_pipeline(&resources.pipeline);
        pass.set_bind_group(0, &resources.camera_bind_group, &[]);
        pass.set_vertex_buffer(1, resources.instance_buffer.slice(..));
        for (index, draw) in self.draws.iter().enumerate().take(MAX_INSTANCES) {
            if draw.mesh.index_count == 0 {
                continue;
            }
            pass.set_vertex_buffer(0, draw.mesh.vertex_buffer.slice(..));
            pass.set_index_buffer(draw.mesh.index_buffer.slice(..), wgpu::IndexFormat::Uint32);
            pass.draw_indexed(0..draw.mesh.index_count, 0, index as u32..index as u32 + 1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_camera_uniform_packs_the_matrix_eye_and_normalised_light() {
        let view_proj = Mat4::from_translation(Vec3::new(1.0, 2.0, 3.0));
        let camera = CameraUniform::new(view_proj, Vec3::new(4.0, 5.0, 6.0));

        assert_eq!(camera.view_proj, view_proj.to_cols_array_2d());
        assert_eq!(camera.eye, [4.0, 5.0, 6.0, 0.0]);
        let length = (camera.light[0] * camera.light[0]
            + camera.light[1] * camera.light[1]
            + camera.light[2] * camera.light[2])
            .sqrt();
        assert!((length - 1.0).abs() < 1e-6, "{:?}", camera.light);
        assert_eq!(camera.light[3], 0.0);
    }

    #[test]
    fn the_instance_layout_matches_the_packed_struct() {
        let layout = Instance::layout();
        assert_eq!(layout.array_stride, INSTANCE_SIZE);
        assert_eq!(layout.step_mode, wgpu::VertexStepMode::Instance);
        assert_eq!(layout.attributes.len(), 5);
        assert!(
            layout
                .attributes
                .iter()
                .all(|attribute| attribute.format == wgpu::VertexFormat::Float32x4)
        );
        let offsets: Vec<u64> = layout
            .attributes
            .iter()
            .map(|attribute| attribute.offset)
            .collect();
        assert_eq!(offsets, vec![0, 16, 32, 48, 64]);
    }
}
