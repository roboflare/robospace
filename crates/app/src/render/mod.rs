//! Native 3D viewport for the desktop app.
//!
//! The browser viewport lives in `web/`; this is the same picture built from
//! the same `/api/scene` description, drawn straight into egui's render pass
//! with wgpu. Nothing here re-derives physics: the scene graph and the terrain
//! description come from the core, exactly like the web client.

pub mod camera;
pub mod mesh;
pub mod terrain;
pub mod viewport;

pub use camera::OrbitCamera;
pub use mesh::{GpuMesh, MeshData};
pub use terrain::build_terrain;
pub use viewport::{CameraUniform, DrawItem, ViewportCallback, ViewportResources};
