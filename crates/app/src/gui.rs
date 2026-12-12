//! Desktop application: one window, one engine thread, one viewport.
//!
//! The engine runs on the same [`SimHost`] the web server uses, so the desktop
//! and the browser are two views of one simulation rather than two
//! implementations. The 3D view is drawn inside egui's own render pass; the
//! panels only produce `Command`s.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;
use std::time::{Duration, Instant};

use anyhow::{Context as _, Result};
use eframe::egui;
use eframe::egui_wgpu;
use glam::{Mat4, Quat, Vec3};

use robospace_core::assets::{AssetLayout, AssetStatus, manifest};
use robospace_core::config::RosConfig;
use robospace_core::protocol::{CmdVel, Command, PolicySource, SceneGraph, Snapshot};
use robospace_core::{AppConfig, Terrain, sim};
use robospace_server::{
    AssetIndex, Auth, EngineBuilder as _, HostOptions, RunRequest, ServerState, SimHost,
    TerrainScene, WebSource,
};

use crate::ServeFactory;
use crate::render::mesh::load_stl;
use crate::render::{
    CameraUniform, DrawItem, GpuMesh, MeshData, OrbitCamera, ViewportCallback, ViewportResources,
    build_terrain,
};
use crate::ui::controls::{self, AMBER, GREEN, MUTED, RED};
use crate::ui::{ControlState, JointRow};

/// Everything built before the window opens.
pub struct DesktopContext {
    pub host: Arc<SimHost>,
    pub runtime: tokio::runtime::Runtime,
    pub layout: AssetLayout,
    pub config: AppConfig,
    pub asset_status: AssetStatus,
    pub scene: SceneGraph,
    pub terrains: Vec<(Terrain, TerrainScene)>,
    pub backend: String,
    pub status: String,
}

/// One link of the kinematic tree, resolved from the scene graph.
struct LinkNode {
    parent: Option<usize>,
    joint: Option<JointNode>,
    mesh: Option<usize>,
    mass: f32,
}

struct JointNode {
    translation: Vec3,
    rotation: Quat,
    axis: Vec3,
    /// Index into `Snapshot::joints`, `None` for a fixed joint.
    index: Option<usize>,
}

pub struct DesktopApp {
    host: Arc<SimHost>,
    runtime: tokio::runtime::Runtime,
    render: egui_wgpu::RenderState,
    layout: AssetLayout,
    config: AppConfig,
    asset_status: AssetStatus,
    scene: SceneGraph,
    backend: String,

    meshes: Vec<Option<Arc<GpuMesh>>>,
    nodes: Vec<LinkNode>,
    base_link: usize,
    terrain_scenes: Vec<(Terrain, TerrainScene)>,
    /// The ground that is currently uploaded, with the terrain it belongs to.
    terrain_mesh: Option<(Terrain, Arc<GpuMesh>)>,

    camera: OrbitCamera,
    control: ControlState,
    joints: Vec<JointRow>,

    last_cmd: CmdVel,
    last_sent: Instant,
    keyboard: bool,

    status: String,
    web_url: Option<String>,
    command_error: Arc<std::sync::Mutex<Option<String>>>,

    fps: f32,
    fps_count: u32,
    fps_window: Instant,

    screenshot: Option<ScreenshotRun>,
}

/// `ROBOSPACE_GUI_SCREENSHOT=<path>` renders a few frames, writes the window
/// contents to a PNG and closes. WSLg has no external capture tool (no grim,
/// no scrot, and the window is a Wayland surface), so this is how a real frame
/// of GPU output gets inspected; it is also a smoke test for the viewport.
struct ScreenshotRun {
    path: PathBuf,
    state: ScreenshotState,
}

enum ScreenshotState {
    /// Waiting for the simulation to produce a snapshot and the ground mesh.
    Warming { frames: u32 },
    /// Screenshot asked for; the readback lands a frame or two later.
    Requested { frames: u32 },
}

impl DesktopApp {
    pub fn new(cc: &eframe::CreationContext<'_>, context: DesktopContext) -> Result<Self> {
        let render = cc
            .wgpu_render_state
            .clone()
            .context("the wgpu render state is missing; the desktop app needs the wgpu backend")?;

        render
            .renderer
            .write()
            .callback_resources
            .insert(ViewportResources::new(&render.device, render.target_format));

        let mut meshes = Vec::with_capacity(context.scene.meshes.len());
        for mesh in &context.scene.meshes {
            match load_mesh(&context.layout, &mesh.sha256) {
                Ok(data) => {
                    let label = mesh
                        .path
                        .rsplit('/')
                        .next()
                        .unwrap_or(&mesh.path)
                        .to_string();
                    meshes.push(Some(Arc::new(GpuMesh::upload(
                        &render.device,
                        &label,
                        &data,
                    ))));
                }
                Err(error) => {
                    tracing::warn!("mesh {}: {error}", mesh.path);
                    meshes.push(None);
                }
            }
        }

        let (nodes, base_link) = build_tree(&context.scene);
        let joints = context
            .scene
            .joints
            .iter()
            .filter(|joint| joint.index.is_some())
            .map(|joint| JointRow {
                label: controls::short_joint_name(&joint.name),
                limits: joint.limits,
            })
            .collect();

        let status = context.status;
        let mut control = ControlState::default();
        // `ROBOSPACE_GUI_DRIVE_VX=<m/s>` seeds the velocity pad, which is how
        // the drive path gets exercised without a pointer to drag the slider.
        if let Some(vx) = std::env::var("ROBOSPACE_GUI_DRIVE_VX")
            .ok()
            .and_then(|value| value.parse().ok())
        {
            control.vx = vx;
        }
        Ok(Self {
            host: context.host,
            runtime: context.runtime,
            render,
            layout: context.layout,
            config: context.config,
            asset_status: context.asset_status,
            scene: context.scene,
            backend: context.backend,
            meshes,
            nodes,
            base_link,
            terrain_scenes: context.terrains,
            terrain_mesh: None,
            camera: OrbitCamera::default(),
            control,
            joints,
            last_cmd: CmdVel::zero(),
            last_sent: Instant::now() - Duration::from_secs(1),
            keyboard: false,
            status,
            web_url: None,
            command_error: Arc::new(std::sync::Mutex::new(None)),
            fps: 0.0,
            fps_count: 0,
            fps_window: Instant::now(),
            screenshot: std::env::var_os("ROBOSPACE_GUI_SCREENSHOT").map(|path| ScreenshotRun {
                path: PathBuf::from(path),
                state: ScreenshotState::Warming { frames: 0 },
            }),
        })
    }

    /// Send a command without blocking the UI thread.
    fn send(&self, command: Command) {
        let host = self.host.clone();
        let slot = self.command_error.clone();
        self.runtime.spawn(async move {
            if let Err(error) = host.command(command).await {
                if let Ok(mut slot) = slot.lock() {
                    *slot = Some(error);
                }
            }
        });
    }

    fn pump_velocity(&mut self) {
        let target = CmdVel {
            vx: self.control.vx,
            vy: self.control.vy,
            yaw: self.control.yaw,
        };
        if target == self.last_cmd || self.last_sent.elapsed() < Duration::from_millis(50) {
            return;
        }
        self.last_cmd = target;
        self.last_sent = Instant::now();
        self.send(Command::CmdVel {
            vx: target.vx,
            vy: target.vy,
            yaw: target.yaw,
        });
    }

    fn handle_keys(&mut self, ctx: &egui::Context) {
        if ctx.egui_wants_keyboard_input() {
            return;
        }
        let (forward, back, left, right, turn_left, turn_right, stop) = ctx.input(|input| {
            (
                input.key_down(egui::Key::W),
                input.key_down(egui::Key::S),
                input.key_down(egui::Key::A),
                input.key_down(egui::Key::D),
                input.key_down(egui::Key::Q),
                input.key_down(egui::Key::E),
                input.key_pressed(egui::Key::Space),
            )
        });

        apply_keys(
            &mut self.control,
            &mut self.keyboard,
            DriveKeys {
                forward,
                back,
                left,
                right,
                turn_left,
                turn_right,
                stop,
            },
        );
    }

    fn drain_command_error(&mut self) {
        if let Ok(mut slot) = self.command_error.lock() {
            if let Some(error) = slot.take() {
                self.status = error;
            }
        }
    }

    /// Drive the optional `ROBOSPACE_GUI_SCREENSHOT` capture.
    fn capture_screenshot(&mut self, ctx: &egui::Context) {
        let Some(run) = self.screenshot.as_mut() else {
            return;
        };
        match &mut run.state {
            ScreenshotState::Warming { frames } => {
                *frames += 1;
                // 40 frames is enough for the first snapshot and the ground
                // upload, and keeps the wait short on a software rasteriser.
                if *frames < 40 {
                    return;
                }
                run.state = ScreenshotState::Requested { frames: 0 };
                let path = run.path.clone();
                ctx.request_screenshot(move |image| match write_png(&path, &image) {
                    Ok(()) => tracing::info!("screenshot written to {}", path.display()),
                    Err(error) => tracing::error!("screenshot {}: {error}", path.display()),
                });
            }
            ScreenshotState::Requested { frames } => {
                *frames += 1;
                // Give the readback a couple of frames before the window goes.
                if *frames > 6 {
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
            }
        }
    }

    /// World transform of every link, in canonical link order.
    fn link_transforms(&self, snapshot: &Snapshot) -> Vec<Mat4> {
        let mut worlds = vec![Mat4::IDENTITY; self.nodes.len()];
        let mut done = vec![false; self.nodes.len()];
        if self.base_link < worlds.len() {
            worlds[self.base_link] = base_transform(snapshot);
            done[self.base_link] = true;
        }
        for index in 0..self.nodes.len() {
            self.resolve(index, snapshot, &mut worlds, &mut done, 0);
        }
        worlds
    }

    fn resolve(
        &self,
        index: usize,
        snapshot: &Snapshot,
        worlds: &mut [Mat4],
        done: &mut [bool],
        depth: usize,
    ) {
        if done[index] || depth > 64 {
            return;
        }
        let (Some(parent), Some(joint)) = (self.nodes[index].parent, &self.nodes[index].joint)
        else {
            return;
        };
        self.resolve(parent, snapshot, worlds, done, depth + 1);
        if !done[parent] {
            return;
        }
        let angle = joint
            .index
            .and_then(|joint_index| snapshot.joints.position.get(joint_index).copied())
            .unwrap_or(0.0);
        let local = Mat4::from_translation(joint.translation)
            * Mat4::from_quat(joint.rotation)
            * Mat4::from_quat(Quat::from_axis_angle(joint.axis, angle));
        worlds[index] = worlds[parent] * local;
        done[index] = true;
    }

    fn draws(&self, worlds: &[Mat4]) -> Vec<DrawItem> {
        let mut draws = Vec::with_capacity(self.nodes.len() + 1);
        for (index, node) in self.nodes.iter().enumerate() {
            let Some(mesh_index) = node.mesh else {
                continue;
            };
            let Some(Some(mesh)) = self.meshes.get(mesh_index) else {
                continue;
            };
            // Heavy links are the torso and thighs; light ones are the shins
            // and arms. Same split as the web viewport.
            let color = if node.mass > 1.5 {
                [0.50, 0.56, 0.66, 1.0]
            } else {
                [0.26, 0.31, 0.40, 1.0]
            };
            draws.push(DrawItem {
                mesh: mesh.clone(),
                model: worlds[index],
                color,
            });
        }
        if let Some((_, mesh)) = &self.terrain_mesh {
            draws.push(DrawItem {
                mesh: mesh.clone(),
                model: Mat4::IDENTITY,
                color: [1.0, 1.0, 1.0, 1.0],
            });
        }
        draws
    }

    /// Rebuild the ground when the snapshot reports a different terrain.
    fn sync_terrain(&mut self, snapshot: &Snapshot) {
        if self
            .terrain_mesh
            .as_ref()
            .is_some_and(|(terrain, _)| *terrain == snapshot.terrain)
        {
            return;
        }
        let Some((_, scene)) = self
            .terrain_scenes
            .iter()
            .find(|(terrain, _)| *terrain == snapshot.terrain)
        else {
            return;
        };
        match build_terrain(scene, &self.layout) {
            Ok(data) => {
                let mesh = GpuMesh::upload(
                    &self.render.device,
                    &format!("terrain {}", snapshot.terrain),
                    &data,
                );
                self.terrain_mesh = Some((snapshot.terrain, Arc::new(mesh)));
            }
            Err(error) => {
                tracing::warn!("terrain {}: {error}", snapshot.terrain);
                self.status = error;
            }
        }
    }

    fn open_web(&mut self) {
        if let Some(url) = &self.web_url {
            if !open_browser(url) {
                self.status = format!("open {url} in a browser");
            }
            return;
        }

        let state = ServerState {
            host: self.host.clone(),
            scene: Arc::new(self.scene.clone()),
            terrains: Arc::new(self.terrain_scenes.clone()),
            config: Arc::new(self.config.clone()),
            assets: Arc::new(AssetIndex::new()),
            layout: Arc::new(self.layout.clone()),
            asset_status: Arc::new(self.asset_status.clone()),
            auth: Auth::new(None),
            web: Arc::new(WebSource::Embedded),
            backend: self.backend.clone().into(),
            started: Instant::now(),
        };
        let port = self.config.web.port;
        let listener = match self
            .runtime
            .block_on(async { tokio::net::TcpListener::bind(("127.0.0.1", port)).await })
        {
            Ok(listener) => listener,
            Err(error) => {
                self.status = format!("cannot bind 127.0.0.1:{port}: {error}");
                return;
            }
        };
        let bound = listener
            .local_addr()
            .map(|address| address.port())
            .unwrap_or(port);
        let url = format!("http://127.0.0.1:{bound}/");
        self.runtime.spawn(async move {
            if let Err(error) = robospace_server::serve(listener, state).await {
                tracing::error!("web server stopped: {error}");
            }
        });
        if !open_browser(&url) {
            self.status = format!("open {url} in a browser");
        }
        self.web_url = Some(url);
    }
}

/// The driving keys read from egui in one frame.
#[derive(Debug, Clone, Copy)]
struct DriveKeys {
    forward: bool,
    back: bool,
    left: bool,
    right: bool,
    turn_left: bool,
    turn_right: bool,
    stop: bool,
}

/// Map the driving keys into the velocity pad.
///
/// Kept separate from egui's input polling so the precedence (space stops,
/// release stops only a keyboard-driven pad) can be checked headlessly.
fn apply_keys(control: &mut ControlState, keyboard: &mut bool, keys: DriveKeys) {
    let DriveKeys {
        forward,
        back,
        left,
        right,
        turn_left,
        turn_right,
        stop,
    } = keys;
    if stop {
        control.vx = 0.0;
        control.vy = 0.0;
        control.yaw = 0.0;
        *keyboard = false;
        return;
    }

    let driving = forward || back || left || right || turn_left || turn_right;
    if driving {
        *keyboard = true;
        control.vx = if forward {
            0.5
        } else if back {
            -0.3
        } else {
            0.0
        };
        control.vy = if left {
            0.3
        } else if right {
            -0.3
        } else {
            0.0
        };
        control.yaw = if turn_left {
            0.8
        } else if turn_right {
            -0.8
        } else {
            0.0
        };
    } else if *keyboard {
        // Released: stop rather than leaving the last slider value behind.
        *keyboard = false;
        control.vx = 0.0;
        control.vy = 0.0;
        control.yaw = 0.0;
    }
}

impl eframe::App for DesktopApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        ctx.request_repaint_after(Duration::from_millis(16));

        self.fps_count += 1;
        if self.fps_window.elapsed() >= Duration::from_secs(1) {
            self.fps = self.fps_count as f32 / self.fps_window.elapsed().as_secs_f32();
            self.fps_count = 0;
            self.fps_window = Instant::now();
        }

        let snapshot = self.host.latest();
        self.handle_keys(&ctx);
        self.pump_velocity();
        self.drain_command_error();
        self.sync_terrain(&snapshot);

        top_bar(self, ui, &snapshot);

        egui::Panel::left("controls")
            .resizable(false)
            .exact_size(318.0)
            .show(ui, |ui| {
                if let Some(command) =
                    controls::controls(ui, &mut self.control, &snapshot, &self.joints)
                {
                    self.send(command);
                }
            });

        egui::Panel::right("telemetry")
            .resizable(false)
            .exact_size(268.0)
            .show(ui, |ui| {
                crate::ui::telemetry_panel::telemetry(ui, &snapshot);
            });

        egui::Panel::bottom("status").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new(format!(
                        "{} · {} · {} · schema {}",
                        self.backend,
                        snapshot.scenario.as_deref().unwrap_or("-"),
                        snapshot.terrain,
                        snapshot.schema
                    ))
                    .size(10.0)
                    .color(MUTED),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(
                        egui::RichText::new(&self.status)
                            .size(10.0)
                            .color(if self.status.is_empty() { MUTED } else { AMBER }),
                    );
                });
            });
        });

        egui::CentralPanel::no_frame().show(ui, |ui| {
            viewport(self, ui, &snapshot);
        });

        self.capture_screenshot(&ctx);
    }
}

/// Write an egui screenshot as an 8-bit RGBA PNG.
fn write_png(path: &Path, image: &egui::ColorImage) -> Result<()> {
    let [width, height] = image.resolution();
    let mut rgba = Vec::with_capacity(width * height * 4);
    for pixel in image.pixels() {
        rgba.extend_from_slice(&[pixel.r(), pixel.g(), pixel.b(), 255]);
    }
    let file =
        std::fs::File::create(path).with_context(|| format!("creating {}", path.display()))?;
    let mut encoder = png::Encoder::new(std::io::BufWriter::new(file), width as u32, height as u32);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header()?;
    writer.write_image_data(&rgba)?;
    Ok(())
}

fn top_bar(app: &mut DesktopApp, ui: &mut egui::Ui, snapshot: &Snapshot) {
    egui::Panel::top("bar").show(ui, |ui| {
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("robospace").strong().size(13.0));
            ui.separator();

            let (label, color) = match snapshot.policy.source {
                robospace_core::protocol::PolicySource::User => ("user model", GREEN),
                robospace_core::protocol::PolicySource::OfficialFallback => {
                    ("official fallback", AMBER)
                }
                robospace_core::protocol::PolicySource::Stand => ("stand controller", MUTED),
            };
            controls::badge(ui, label, color);

            ui.label(
                egui::RichText::new(format!(
                    "{:.1} s · {:.0}% rtf",
                    snapshot.sim_time,
                    snapshot.realtime_factor * 100.0
                ))
                .monospace()
                .size(10.5)
                .color(MUTED),
            );

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.menu_button("web ui", |ui| {
                    if ui.button("open in browser").clicked() {
                        app.open_web();
                        ui.close();
                    }
                    if let Some(url) = &app.web_url {
                        ui.label(egui::RichText::new(url).monospace().size(10.0));
                    }
                });
                ui.label(
                    egui::RichText::new(format!("{:.0} fps", app.fps))
                        .monospace()
                        .size(10.0)
                        .color(MUTED),
                );
            });
        });
    });
}

fn viewport(app: &mut DesktopApp, ui: &mut egui::Ui, snapshot: &Snapshot) {
    let (rect, response) = ui.allocate_exact_size(ui.available_size(), egui::Sense::drag());

    if response.dragged() {
        let delta = response.drag_delta();
        app.camera.orbit(glam::Vec2::new(delta.x, delta.y));
    }
    if response.hovered() {
        let scroll = ui.input(|input| input.smooth_scroll_delta.y);
        if scroll.abs() > 0.1 {
            app.camera.zoom(scroll / 60.0);
        }
    }

    // Keep the robot centred without swinging the camera around it.
    let position = snapshot.base.pose.position;
    let focus = Vec3::new(position[0], position[1], position[2] + 0.15);
    app.camera.follow(focus, 0.10);

    let worlds = app.link_transforms(snapshot);
    let draws = app.draws(&worlds);
    let camera = CameraUniform::new(
        app.camera
            .view_proj(rect.width().max(1.0) / rect.height().max(1.0)),
        app.camera.eye(),
    );
    ui.painter().add(egui_wgpu::Callback::new_paint_callback(
        rect,
        ViewportCallback { draws, camera },
    ));

    ui.painter().text(
        rect.left_bottom() + egui::vec2(10.0, -10.0),
        egui::Align2::LEFT_BOTTOM,
        "drag to orbit · wheel to zoom",
        egui::FontId::proportional(10.5),
        MUTED,
    );

    if let Some(error) = &snapshot.error {
        ui.painter().text(
            rect.center_top() + egui::vec2(0.0, 14.0),
            egui::Align2::CENTER_TOP,
            error,
            egui::FontId::proportional(12.0),
            RED,
        );
    }
}

fn base_transform(snapshot: &Snapshot) -> Mat4 {
    let [x, y, z] = snapshot.base.pose.position;
    let [qx, qy, qz, qw] = snapshot.base.pose.orientation;
    Mat4::from_scale_rotation_translation(
        Vec3::ONE,
        Quat::from_xyzw(qx, qy, qz, qw),
        Vec3::new(x, y, z),
    )
}

/// Turn the scene graph into a parent-first tree rooted at the base link.
fn build_tree(scene: &SceneGraph) -> (Vec<LinkNode>, usize) {
    let mut index_of: HashMap<&str, usize> = HashMap::new();
    let mut nodes = Vec::with_capacity(scene.links.len());
    for (index, link) in scene.links.iter().enumerate() {
        index_of.insert(link.name.as_str(), index);
        nodes.push(LinkNode {
            parent: None,
            joint: None,
            mesh: link.mesh,
            mass: link.mass,
        });
    }

    for joint in &scene.joints {
        let (Some(parent), Some(child)) = (
            index_of.get(joint.parent_link.as_str()).copied(),
            index_of.get(joint.child_link.as_str()).copied(),
        ) else {
            continue;
        };
        let [x, y, z, qx, qy, qz, qw] = joint.origin;
        let axis = Vec3::from_array(joint.axis);
        nodes[child].parent = Some(parent);
        nodes[child].joint = Some(JointNode {
            translation: Vec3::new(x, y, z),
            rotation: Quat::from_xyzw(qx, qy, qz, qw),
            axis: if axis.length_squared() > 1e-8 {
                axis.normalize()
            } else {
                Vec3::Z
            },
            index: joint.index,
        });
    }

    let base = index_of.get(scene.base_link.as_str()).copied().unwrap_or(0);
    (nodes, base)
}

fn load_mesh(layout: &AssetLayout, sha: &str) -> Result<MeshData, String> {
    let entry = manifest::FILES
        .iter()
        .find(|file| file.sha256 == sha)
        .ok_or_else(|| format!("no pinned asset with hash {sha}"))?;
    let path = layout.bundle_dir().join(entry.bundle_path);
    let bytes = std::fs::read(&path).map_err(|error| {
        format!(
            "reading {}: {error}; run `robospace assets fetch rpo`",
            path.display()
        )
    })?;
    load_stl(&bytes)
}

fn open_browser(url: &str) -> bool {
    #[cfg(target_os = "windows")]
    let attempts: [(&str, Vec<&str>); 1] = [("cmd", vec!["/C", "start", url])];
    #[cfg(target_os = "macos")]
    let attempts: [(&str, Vec<&str>); 1] = [("open", vec![url])];
    #[cfg(all(unix, not(target_os = "macos")))]
    let attempts: [(&str, Vec<&str>); 3] = [
        ("xdg-open", vec![url]),
        ("gio", vec!["open", url]),
        ("wslview", vec![url]),
    ];

    for (program, args) in attempts {
        if std::process::Command::new(program)
            .args(args)
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::null())
            .spawn()
            .is_ok()
        {
            return true;
        }
    }
    false
}

/// Start the ROS bridge for this window, when the build has one.
#[cfg(feature = "ros")]
fn start_ros(host: &Arc<SimHost>, ros: Option<&RosConfig>) -> Option<robospace_server::RosBridge> {
    let ros = ros?;
    Some(robospace_server::RosBridge::spawn(host.clone(), ros))
}

/// A build without the `ros` feature cannot bridge; say so rather than
/// pretending the topics are up.
#[cfg(not(feature = "ros"))]
fn start_ros(_host: &Arc<SimHost>, ros: Option<&RosConfig>) -> Option<()> {
    if ros.is_some() {
        tracing::warn!("the ROS bridge is not compiled in; rebuild with `--features ros`");
    }
    None
}

/// Open the desktop window; returns when the user closes it.
pub fn run(args: crate::SimRunArgs, config: AppConfig, ros: Option<RosConfig>) -> Result<ExitCode> {
    let layout = AssetLayout::discover();
    let asset_status = layout.status();

    let request = RunRequest {
        scenario: args
            .scenario
            .clone()
            .unwrap_or_else(|| "walk-straight".to_string()),
        terrain: args.terrain,
        spec: args.spec.clone(),
        model: None,
        index: Some(args.index),
        seed: args.seed,
    };

    let mut factory = ServeFactory {
        base: args.clone(),
        config: config.clone(),
    };
    let engine = factory
        .build(&request)
        .map_err(|message| anyhow::anyhow!(message))?;

    let scene = engine.robot().scene.clone();
    let backend = engine.backend().to_string();
    let policy = engine.snapshot().policy.clone();

    // Drawable ground for every preset, built once.
    let mut terrains = Vec::new();
    for terrain in Terrain::ALL {
        match sim::terrain::resolve(&layout, terrain, None, None) {
            Ok(spec) => match robospace_server::terrain::build(terrain, &spec.path) {
                Ok(scene) => terrains.push((terrain, scene)),
                Err(error) => tracing::warn!("terrain {terrain}: {error}"),
            },
            Err(error) => tracing::warn!("terrain {terrain}: {error}"),
        }
    }

    let host = Arc::new(SimHost::spawn(
        engine,
        Box::new(factory),
        request,
        HostOptions {
            // The desktop view runs at the display rate; the engine keeps its
            // own 250 Hz / 50 Hz split.
            publish_hz: 60.0,
            max_sim_seconds: args.duration,
        },
    ));

    let runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .context("building the tokio runtime")?;

    // Held until the window closes; dropping it aborts the bridge task.
    let _ros = start_ros(&host, ros.as_ref());

    let status = match policy.source {
        PolicySource::OfficialFallback => match &policy.fallback_reason {
            Some(reason) => format!("official fallback: {reason}"),
            None => "official fallback policy (no user model supplied)".to_string(),
        },
        _ => String::new(),
    };

    let context = DesktopContext {
        host,
        runtime,
        layout,
        config,
        asset_status,
        scene,
        terrains,
        backend,
        status,
    };

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1360.0, 860.0])
            .with_min_inner_size([980.0, 620.0])
            .with_title("robospace · RPO simulator"),
        // The viewport draws into egui's own pass, so the pass needs depth.
        depth_buffer: 24,
        ..Default::default()
    };

    eframe::run_native(
        "robospace",
        options,
        Box::new(move |cc| {
            DesktopApp::new(cc, context)
                .map(|app| Box::new(app) as Box<dyn eframe::App>)
                .map_err(|error| format!("{error:#}").into())
        }),
    )
    .map_err(|error| anyhow::anyhow!("{error}"))?;

    Ok(ExitCode::SUCCESS)
}

#[cfg(test)]
mod tests {
    use super::*;
    use robospace_core::protocol::{SceneJoint, SceneLink, SceneMesh};

    fn scene() -> SceneGraph {
        SceneGraph {
            schema: robospace_core::SCHEMA_VERSION,
            robot: "rpo".to_string(),
            base_link: "base_link".to_string(),
            links: vec![
                SceneLink {
                    name: "base_link".to_string(),
                    parent: None,
                    mesh: Some(0),
                    mass: 6.0,
                    com: [0.0; 3],
                },
                SceneLink {
                    name: "left_thigh".to_string(),
                    parent: Some("base_link".to_string()),
                    mesh: Some(1),
                    mass: 1.0,
                    com: [0.0; 3],
                },
            ],
            joints: vec![SceneJoint {
                name: "left_hip_joint".to_string(),
                index: Some(0),
                parent_link: "base_link".to_string(),
                child_link: "left_thigh".to_string(),
                axis: [1.0, 0.0, 0.0],
                origin: [0.0, 0.1, -0.05, 0.0, 0.0, 0.0, 1.0],
                limits: Some([-1.0, 1.0]),
                motor_id: Some(1),
                can_channel: Some(0),
                default_angle: 0.0,
            }],
            meshes: vec![
                SceneMesh {
                    path: "meshes/base.stl".to_string(),
                    sha256: "0".repeat(64),
                    url: "/api/assets/0/base.stl".to_string(),
                },
                SceneMesh {
                    path: "meshes/thigh.stl".to_string(),
                    sha256: "1".repeat(64),
                    url: "/api/assets/1/thigh.stl".to_string(),
                },
            ],
        }
    }

    #[test]
    fn the_tree_hangs_off_the_base_link() {
        let scene = scene();
        let (nodes, base) = build_tree(&scene);
        assert_eq!(base, 0);
        assert_eq!(nodes[1].parent, Some(0));
        assert_eq!(
            nodes[1].joint.as_ref().and_then(|joint| joint.index),
            Some(0)
        );
        assert_eq!(nodes[0].parent, None);
    }

    #[test]
    fn a_joint_whose_parent_is_missing_is_skipped() {
        let mut scene = scene();
        scene.joints[0].parent_link = "nowhere".to_string();
        let (nodes, base) = build_tree(&scene);
        assert_eq!(base, 0);
        assert_eq!(nodes[1].parent, None, "the orphan joint is not attached");

        // An unknown base link falls back to the first node.
        scene.base_link = "nowhere".to_string();
        let (_, base) = build_tree(&scene);
        assert_eq!(base, 0);
    }

    #[test]
    fn a_zero_length_axis_defaults_to_z() {
        let mut scene = scene();
        scene.joints[0].axis = [0.0; 3];
        let (nodes, _) = build_tree(&scene);
        let axis = nodes[1].joint.as_ref().expect("joint").axis;
        assert_eq!(axis, Vec3::Z);
    }

    #[test]
    fn a_joint_whose_child_is_missing_is_skipped() {
        let mut scene = scene();
        scene.joints[0].child_link = "nowhere".to_string();
        let (nodes, _) = build_tree(&scene);
        assert_eq!(nodes[1].parent, None, "the joint has no child node");
        assert!(nodes[1].joint.is_none());
    }

    #[test]
    fn the_base_transform_uses_the_pose_rotation() {
        let mut snapshot = Snapshot::default();
        snapshot.base.pose.position = [1.0, 2.0, 3.0];
        let half = std::f32::consts::FRAC_PI_4;
        snapshot.base.pose.orientation = [0.0, 0.0, half.sin(), half.cos()];
        let matrix = base_transform(&snapshot);
        let rotated = matrix.transform_vector3(Vec3::X);
        assert!(
            (rotated.y - 1.0).abs() < 1e-6 && rotated.x.abs() < 1e-6,
            "the X axis rotated into Y: {rotated:?}"
        );
        assert_eq!(
            matrix.transform_point3(Vec3::ZERO),
            Vec3::new(1.0, 2.0, 3.0)
        );
    }

    #[test]
    fn the_driving_keys_have_the_documented_precedence() {
        fn keys(
            forward: bool,
            back: bool,
            left: bool,
            right: bool,
            turn_left: bool,
            turn_right: bool,
            stop: bool,
        ) -> DriveKeys {
            DriveKeys {
                forward,
                back,
                left,
                right,
                turn_left,
                turn_right,
                stop,
            }
        }

        let mut control = ControlState::default();
        let mut keyboard = false;

        apply_keys(
            &mut control,
            &mut keyboard,
            keys(true, false, true, false, false, true, false),
        );
        assert_eq!((control.vx, control.vy, control.yaw), (0.5, 0.3, -0.8));
        assert!(keyboard);

        apply_keys(
            &mut control,
            &mut keyboard,
            keys(false, true, false, true, true, false, false),
        );
        assert_eq!((control.vx, control.vy, control.yaw), (-0.3, -0.3, 0.8));

        apply_keys(
            &mut control,
            &mut keyboard,
            keys(false, false, false, false, false, false, false),
        );
        assert_eq!((control.vx, control.vy, control.yaw), (0.0, 0.0, 0.0));
        assert!(!keyboard, "released keys stop a keyboard-driven pad");

        // Space stops immediately, including a slider-driven pad.
        control.vx = 0.9;
        apply_keys(
            &mut control,
            &mut keyboard,
            keys(true, false, false, false, false, false, true),
        );
        assert_eq!((control.vx, control.vy, control.yaw), (0.0, 0.0, 0.0));
        assert!(!keyboard);

        // No driving keys and no keyboard state leaves slider values alone.
        control.vx = 0.4;
        apply_keys(
            &mut control,
            &mut keyboard,
            keys(false, false, false, false, false, false, false),
        );
        assert_eq!(control.vx, 0.4);
    }

    #[test]
    fn the_base_transform_follows_the_pose() {
        let mut snapshot = Snapshot::default();
        snapshot.base.pose.position = [1.0, 2.0, 3.0];
        let matrix = base_transform(&snapshot);
        assert_eq!(
            matrix.transform_point3(Vec3::ZERO),
            Vec3::new(1.0, 2.0, 3.0)
        );
    }

    #[test]
    fn a_screenshot_is_written_as_a_png() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("shot.png");
        let image = egui::ColorImage::new([3, 2], vec![egui::Color32::from_rgb(1, 2, 3); 6]);
        write_png(&path, &image).expect("write");

        let bytes = std::fs::read(&path).unwrap();
        let decoder = png::Decoder::new(std::io::Cursor::new(bytes));
        let mut reader = decoder.read_info().expect("a PNG");
        assert_eq!(reader.info().width, 3);
        assert_eq!(reader.info().height, 2);
        let mut buffer = vec![0u8; reader.output_buffer_size().expect("a buffer")];
        reader.next_frame(&mut buffer).expect("a frame");
        assert_eq!(&buffer[..4], &[1, 2, 3, 255]);
    }

    #[test]
    fn a_screenshot_in_a_missing_directory_reports_the_error() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("missing/shot.png");
        let image = egui::ColorImage::new([1, 1], vec![egui::Color32::WHITE; 1]);
        let error = write_png(&path, &image).unwrap_err().to_string();
        assert!(error.contains("creating"), "{error}");
    }

    #[cfg(feature = "ros")]
    #[tokio::test]
    async fn a_resolved_ros_config_starts_the_bridge() {
        if !AssetLayout::discover()
            .bundle_dir()
            .join("robot.yaml")
            .is_file()
        {
            eprintln!("skipping a_resolved_ros_config_starts_the_bridge: no bundle installed");
            return;
        }
        let args = crate::tests::run_args();
        let prepared = crate::prepare_run(&args, &AppConfig::default(), "stand").expect("engine");
        let host = Arc::new(SimHost::spawn(
            prepared.engine,
            Box::new(crate::ServeFactory {
                base: args,
                config: AppConfig::default(),
            }),
            RunRequest::new("stand"),
            HostOptions::default(),
        ));
        let ros = RosConfig {
            enabled: true,
            endpoint: "tcp/127.0.0.1:1".to_string(),
            ..RosConfig::default()
        };
        let bridge = start_ros(&host, Some(&ros)).expect("a ROS-enabled build starts a bridge");
        assert_eq!(bridge.endpoint(), ros.endpoint);
        assert!(
            start_ros(&host, None).is_none(),
            "no config means no bridge"
        );
    }

    #[test]
    fn a_mesh_loads_from_the_pinned_bundle() {
        let layout = AssetLayout::discover();
        let entry = manifest::FILES
            .iter()
            .find(|file| file.bundle_path.ends_with(".STL") || file.bundle_path.ends_with(".stl"))
            .expect("the pinned bundle declares a mesh");
        if !layout.bundle_dir().join(entry.bundle_path).is_file() {
            eprintln!("skipping a_mesh_loads_from_the_pinned_bundle: no bundle installed");
            return;
        }
        let mesh = load_mesh(&layout, entry.sha256).expect("the pinned mesh loads");
        assert!(!mesh.vertices.is_empty());
        assert!(!mesh.indices.is_empty());

        let error = load_mesh(&layout, "no-such-hash").unwrap_err();
        assert!(error.contains("no pinned asset"), "{error}");
    }
}
