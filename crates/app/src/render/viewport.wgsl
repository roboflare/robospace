// Viewport shader. World space is MuJoCo's Z-up frame; the camera supplies the
// view-projection so nothing here depends on the winding order of the meshes.

struct Camera {
    view_proj: mat4x4<f32>,
    eye: vec4<f32>,
    light: vec4<f32>,
};

@group(0) @binding(0) var<uniform> camera: Camera;

struct VertexIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec3<f32>,
    // Per-instance transform and tint, one vertex stream step per draw.
    @location(3) model_0: vec4<f32>,
    @location(4) model_1: vec4<f32>,
    @location(5) model_2: vec4<f32>,
    @location(6) model_3: vec4<f32>,
    @location(7) tint: vec4<f32>,
};

struct VertexOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec3<f32>,
};

@vertex
fn vs_main(input: VertexIn) -> VertexOut {
    let model = mat4x4<f32>(input.model_0, input.model_1, input.model_2, input.model_3);
    let world = model * vec4<f32>(input.position, 1.0);
    var out: VertexOut;
    out.clip = camera.view_proj * world;
    out.world = world.xyz;
    out.normal = (model * vec4<f32>(input.normal, 0.0)).xyz;
    out.color = input.color * input.tint.rgb;
    return out;
}

// egui targets a non-sRGB swapchain (Rgba8Unorm/Bgra8Unorm) and writes
// gamma-encoded values straight into it, so the viewport has to encode too;
// otherwise every linear colour lands several stops too dark.
fn gamma_from_linear(rgb: vec3<f32>) -> vec3<f32> {
    let cutoff = rgb < vec3<f32>(0.0031308);
    let lower = rgb * vec3<f32>(12.92);
    let higher = vec3<f32>(1.055) * pow(rgb, vec3<f32>(1.0 / 2.4)) - vec3<f32>(0.055);
    return select(higher, lower, cutoff);
}

@fragment
fn fs_main(input: VertexOut) -> @location(0) vec4<f32> {
    let normal = normalize(input.normal);
    let direction = normalize(camera.light.xyz);
    // Half-Lambert: a facet with an inverted normal still shades instead of
    // turning black, which matters because culling is off.
    let lambert = dot(normal, direction) * 0.5 + 0.5;
    let lit = input.color * (0.34 + 0.78 * lambert);

    // Fade the far ground into the background so the finite mesh edge is not a
    // hard line across the screen.
    let distance = length(camera.eye.xyz - input.world);
    let fade = 1.0 - smoothstep(11.0, 24.0, distance);
    let background = vec3<f32>(0.007, 0.010, 0.016);
    return vec4<f32>(gamma_from_linear(mix(background, lit, fade)), 1.0);
}
