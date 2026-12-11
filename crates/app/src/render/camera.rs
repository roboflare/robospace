//! Orbit camera for the viewport.
//!
//! The simulator is Z-up (MuJoCo), so the camera orbits around the world Z
//! axis and `look_at` uses Z as up; there is no Y-up conversion anywhere in the
//! desktop path.

use glam::{Mat4, Vec2, Vec3};

/// Orbit camera around a target point.
#[derive(Clone, Copy, Debug)]
pub struct OrbitCamera {
    pub target: Vec3,
    /// Rotation around world Z, radians.
    pub yaw: f32,
    /// Elevation above the horizon, radians.
    pub pitch: f32,
    pub distance: f32,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self {
            target: Vec3::new(0.0, 0.0, 0.45),
            yaw: -1.15,
            pitch: 0.30,
            distance: 2.6,
        }
    }
}

impl OrbitCamera {
    pub fn eye(&self) -> Vec3 {
        let horizontal = self.distance * self.pitch.cos();
        self.target
            + Vec3::new(
                horizontal * self.yaw.cos(),
                horizontal * self.yaw.sin(),
                self.distance * self.pitch.sin(),
            )
    }

    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        let view = look_at_rh(self.eye(), self.target, Vec3::Z);
        let projection = perspective_rh(45.0f32.to_radians(), aspect.max(0.05), 0.02, 120.0);
        projection * view
    }

    /// Drag to orbit. Positive `delta.x` turns right, positive `delta.y` looks
    /// down, which is what dragging the mouse does in the web viewport.
    pub fn orbit(&mut self, delta: Vec2) {
        self.yaw -= delta.x * 0.01;
        self.pitch = (self.pitch + delta.y * 0.01).clamp(-0.10, 1.45);
    }

    /// Wheel to zoom; exponential so each notch feels the same.
    pub fn zoom(&mut self, scroll: f32) {
        self.distance = (self.distance * (-scroll * 0.12).exp()).clamp(0.6, 14.0);
    }

    /// Ease the target towards the robot. Translating the whole camera (not
    /// just the target) keeps the view direction stable while walking.
    pub fn follow(&mut self, focus: Vec3, blend: f32) {
        self.target = self.target.lerp(focus, blend.clamp(0.0, 1.0));
    }
}

/// Right-handed view matrix with `up` as the world up axis.
fn look_at_rh(eye: Vec3, target: Vec3, up: Vec3) -> Mat4 {
    let forward = (target - eye).normalize();
    let right = forward.cross(up).normalize();
    let up = right.cross(forward);
    Mat4::from_cols_array_2d(&[
        [right.x, up.x, -forward.x, 0.0],
        [right.y, up.y, -forward.y, 0.0],
        [right.z, up.z, -forward.z, 0.0],
        [-right.dot(eye), -up.dot(eye), forward.dot(eye), 1.0],
    ])
}

/// Right-handed projection with the near plane at NDC z = 0, which is what
/// wgpu expects.
fn perspective_rh(fov_y: f32, aspect: f32, near: f32, far: f32) -> Mat4 {
    let focal = 1.0 / (fov_y * 0.5).tan();
    Mat4::from_cols_array_2d(&[
        [focal / aspect, 0.0, 0.0, 0.0],
        [0.0, focal, 0.0, 0.0],
        [0.0, 0.0, far / (near - far), -1.0],
        [0.0, 0.0, (near * far) / (near - far), 0.0],
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_eye_sits_at_the_orbit_distance() {
        let camera = OrbitCamera::default();
        assert!((camera.eye().distance(camera.target) - camera.distance).abs() < 1e-4);
    }

    #[test]
    fn the_target_lands_in_the_middle_of_the_screen() {
        let camera = OrbitCamera::default();
        let clip = camera.view_proj(1.6) * camera.target.extend(1.0);
        let ndc = clip.truncate() / clip.w;
        assert!(ndc.x.abs() < 1e-4 && ndc.y.abs() < 1e-4, "{ndc:?}");
        assert!((0.0..=1.0).contains(&ndc.z), "{ndc:?}");
    }

    #[test]
    fn zoom_and_pitch_stay_in_range() {
        let mut camera = OrbitCamera::default();
        for _ in 0..100 {
            camera.zoom(1.0);
            camera.orbit(Vec2::new(0.0, 50.0));
        }
        assert!(camera.distance >= 0.6 && camera.distance <= 14.0);
        assert!(camera.pitch <= 1.45);
        for _ in 0..100 {
            camera.zoom(-1.0);
            camera.orbit(Vec2::new(0.0, -50.0));
        }
        assert!(camera.distance >= 0.6);
        assert!(camera.pitch >= -0.10);
    }
}
