//! Contract tests for the HTTP and WebSocket API.
//!
//! The router needs a live engine, which needs the pinned bundle; without it
//! these tests report why they were skipped instead of failing, exactly like
//! the integration tests in `robospace-core`.

use std::sync::Arc;
use std::time::Instant;

use axum::body::Body;
use axum::http::{Request, StatusCode, header};
use http_body_util::BodyExt;
use robospace_core::assets::{AssetLayout, ModelSelection};
use robospace_core::sim::{self, Engine, EngineConfig, RobotModel};
use robospace_core::{AppConfig, PdController, PolicySpec, RobotConfig, Terrain};
use robospace_server::{
    AssetIndex, Auth, EngineBuilder, HostOptions, RunRequest, ServerState, SimHost, WebSource,
    router,
};
use serde_json::{Value, json};
use tower::ServiceExt;

/// Everything `robospace serve` loads before it starts the engine thread.
struct Fixture {
    layout: AssetLayout,
    robot: RobotModel,
    controller: PdController,
    terrain: sim::TerrainSpec,
}

impl Fixture {
    fn load() -> Option<Self> {
        let layout = AssetLayout::discover();
        let installed = layout
            .verify(ModelSelection::Default, false)
            .map(|report| report.is_ok())
            .unwrap_or(false);
        if !installed {
            eprintln!(
                "skipping api tests: no verified bundle under {}; \
                 run `robospace assets fetch rpo` first",
                layout.root().display()
            );
            return None;
        }
        let bundle = layout.bundle_dir();
        let robot_config = RobotConfig::load(bundle.join("robot.yaml")).expect("robot.yaml");
        let robot = RobotModel::load(&bundle.join("description/urdf/rpo.urdf"), &robot_config)
            .expect("rpo.urdf");
        let spec = PolicySpec::load(bundle.join("configs/default.yaml")).expect("spec");
        let controller = PdController::from_spec(&spec, &robot).expect("PD gains");
        let terrain = sim::terrain::resolve(&layout, Terrain::Flat, None, None).expect("terrain");
        Some(Self {
            layout,
            robot,
            controller,
            terrain,
        })
    }

    fn engine(&self) -> Engine {
        Engine::new(
            self.robot.clone(),
            self.controller.clone(),
            self.terrain.clone(),
            EngineConfig {
                // Tests step as fast as the CPU allows.
                realtime_factor: 0.0,
                ..EngineConfig::default()
            },
        )
        .expect("kinematic engine")
    }
}

/// Rebuilds the same run; `--spec missing` stands in for an unloadable policy.
struct Builder {
    fixture: Arc<Fixture>,
}

impl EngineBuilder for Builder {
    fn build(&mut self, request: &RunRequest) -> Result<Engine, String> {
        if request.spec.as_deref() == Some("missing") {
            return Err("no such policy spec: missing".to_string());
        }
        let terrain = match request.terrain {
            Some(terrain) => sim::terrain::resolve(&self.fixture.layout, terrain, None, None)
                .map_err(|error| error.to_string())?,
            None => self.fixture.terrain.clone(),
        };
        Ok(Engine::new(
            self.fixture.robot.clone(),
            self.fixture.controller.clone(),
            terrain,
            EngineConfig {
                realtime_factor: 0.0,
                ..EngineConfig::default()
            },
        )
        .expect("kinematic engine"))
    }
}

struct Harness {
    host: Arc<SimHost>,
    layout: AssetLayout,
    robot: RobotModel,
    config: AppConfig,
    web: Arc<WebSource>,
    token: Option<String>,
    terrains: Vec<(Terrain, robospace_server::TerrainScene)>,
    _web_dir: tempfile::TempDir,
}

impl Harness {
    fn start() -> Option<Self> {
        let fixture = Arc::new(Fixture::load()?);
        let engine = fixture.engine();
        let request = RunRequest::new("walk-straight");
        let host = SimHost::spawn(
            engine,
            Box::new(Builder {
                fixture: fixture.clone(),
            }),
            request,
            HostOptions {
                publish_hz: 200.0,
                max_sim_seconds: None,
            },
        );

        let web_dir = tempfile::tempdir().unwrap();
        std::fs::write(web_dir.path().join("index.html"), "<html>shell</html>").unwrap();

        // Every preset the UI can switch to, like `run_serve` builds them.
        let mut terrains = Vec::new();
        for terrain in Terrain::ALL {
            if let Ok(spec) = sim::terrain::resolve(&fixture.layout, terrain, None, None) {
                if let Ok(scene) = robospace_server::terrain::build(terrain, &spec.path) {
                    terrains.push((terrain, scene));
                }
            }
        }

        Some(Self {
            host: Arc::new(host),
            layout: fixture.layout.clone(),
            robot: fixture.robot.clone(),
            config: AppConfig::default(),
            web: Arc::new(WebSource::Dir(web_dir.path().to_path_buf())),
            token: None,
            terrains,
            _web_dir: web_dir,
        })
    }

    fn state(&self) -> ServerState {
        ServerState {
            host: self.host.clone(),
            scene: Arc::new(self.robot.scene.clone()),
            terrains: Arc::new(self.terrains.clone()),
            config: Arc::new(self.config.clone()),
            assets: Arc::new(AssetIndex::new()),
            layout: Arc::new(self.layout.clone()),
            asset_status: Arc::new(self.layout.status()),
            auth: Auth::new(self.token.clone()),
            web: self.web.clone(),
            backend: Arc::from("kinematic"),
            started: Instant::now(),
        }
    }

    fn app(&self) -> axum::Router {
        router(self.state())
    }

    async fn call(&self, request: Request<Body>) -> (StatusCode, Value) {
        let response = self.app().oneshot(request).await.unwrap();
        let status = response.status();
        let bytes = response.into_body().collect().await.unwrap().to_bytes();
        let value = serde_json::from_slice(&bytes).unwrap_or(Value::Null);
        (status, value)
    }

    async fn get(&self, path: &str) -> (StatusCode, Value) {
        let request = Request::builder().uri(path).body(Body::empty()).unwrap();
        self.call(request).await
    }

    async fn post(&self, path: &str, body: Value) -> (StatusCode, Value) {
        let request = Request::builder()
            .method("POST")
            .uri(path)
            .header(header::CONTENT_TYPE, "application/json")
            .body(Body::from(body.to_string()))
            .unwrap();
        self.call(request).await
    }

    /// Poll `path` until `predicate` holds.
    ///
    /// A command is acknowledged before the engine thread publishes, and a
    /// paused host publishes once a second, so reading the state once races the
    /// publisher.
    async fn wait_for_json(
        &self,
        path: &str,
        what: &str,
        predicate: impl Fn(&Value) -> bool,
    ) -> Value {
        let deadline = tokio::time::Instant::now() + std::time::Duration::from_secs(10);
        loop {
            let (_, body) = self.get(path).await;
            if predicate(&body) {
                return body;
            }
            assert!(
                tokio::time::Instant::now() < deadline,
                "timed out waiting for {what}: {body}"
            );
            tokio::time::sleep(std::time::Duration::from_millis(20)).await;
        }
    }

    /// Poll `/api/snapshot` until `predicate` holds.
    async fn wait_for_snapshot(&self, what: &str, predicate: impl Fn(&Value) -> bool) -> Value {
        self.wait_for_json("/api/snapshot", what, predicate).await
    }
}

#[tokio::test]
async fn health_reports_the_run() {
    let Some(harness) = Harness::start() else {
        return;
    };
    let (status, body) = harness.get("/api/health").await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(body["ok"], true);
    assert_eq!(body["backend"], "kinematic");
    assert_eq!(body["mujoco"], false);
    assert_eq!(body["token_required"], false);
    assert_eq!(body["schema"], robospace_core::SCHEMA_VERSION);
    assert!(
        body["uptime_s"]
            .as_f64()
            .is_some_and(|uptime| uptime >= 0.0)
    );
    assert_eq!(body["faults"].as_array().unwrap().len(), 4);
    assert!(body["assets"]["description"].as_bool().unwrap_or(false));
}

#[tokio::test]
async fn scene_config_and_snapshot_are_served() {
    let Some(harness) = Harness::start() else {
        return;
    };

    let (status, scene) = harness.get("/api/scene").await;
    assert_eq!(status, StatusCode::OK);
    assert!(!scene["joints"].as_array().unwrap().is_empty());

    let (status, config) = harness.get("/api/config").await;
    assert_eq!(status, StatusCode::OK);
    // f32 fields do not survive a JSON round trip verbatim (0.3 becomes
    // 0.30000001192092896), so compare the deserialised value.
    let parsed: AppConfig = serde_json::from_value(config).unwrap();
    assert_eq!(parsed, AppConfig::default());

    let (status, snapshot) = harness.get("/api/snapshot").await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(snapshot["terrain"], "flat");
    assert_eq!(snapshot["schema"], robospace_core::SCHEMA_VERSION);
}

#[tokio::test]
async fn terrain_follows_the_running_preset() {
    let Some(harness) = Harness::start() else {
        return;
    };

    let (status, terrain) = harness.get("/api/terrain").await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(terrain["terrain"], "flat");
    assert_eq!(terrain["kind"], "plane");

    let (status, body) = harness
        .post(
            "/api/command",
            json!({ "type": "set_terrain", "terrain": "stairs" }),
        )
        .await;
    assert_eq!(status, StatusCode::OK, "{body}");
    assert_eq!(body["ok"], true);

    let terrain = harness
        .wait_for_json("/api/terrain", "the stairs preset", |terrain| {
            terrain["terrain"] == "stairs"
        })
        .await;
    assert_eq!(terrain["terrain"], "stairs");
    assert_eq!(terrain["kind"], "boxes");
}

#[tokio::test]
async fn a_preset_without_a_scene_is_a_404() {
    let Some(harness) = Harness::start() else {
        return;
    };
    let mut state = harness.state();
    state.terrains = Arc::new(Vec::new());
    let response = router(state)
        .oneshot(
            Request::builder()
                .uri("/api/terrain")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(response.status(), StatusCode::NOT_FOUND);
    let bytes = response.into_body().collect().await.unwrap().to_bytes();
    let body: Value = serde_json::from_slice(&bytes).unwrap();
    assert_eq!(body["ok"], false);
    assert!(
        body["error"]
            .as_str()
            .unwrap()
            .contains("no terrain description")
    );
}

#[tokio::test]
async fn commands_reach_the_engine() {
    let Some(harness) = Harness::start() else {
        return;
    };

    let (status, body) = harness
        .post(
            "/api/command",
            json!({ "type": "cmd_vel", "vx": 0.2, "vy": 0.0, "yaw": 0.1 }),
        )
        .await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(body["ok"], true);

    let snapshot = harness
        .wait_for_snapshot("the published command", |snapshot| {
            snapshot["cmd"]["vx"] == 0.2
        })
        .await;
    assert_eq!(snapshot["cmd"]["vx"], 0.2);
    assert_eq!(snapshot["cmd"]["yaw"], 0.1);

    // A fault the simulated hardware cannot express is refused, not ignored.
    let (status, body) = harness
        .post(
            "/api/command",
            json!({ "type": "fault", "kind": "external_force", "enabled": true }),
        )
        .await;
    assert_eq!(status, StatusCode::BAD_REQUEST);
    assert_eq!(body["ok"], false);
    assert!(body["error"].as_str().unwrap().contains("external_force"));

    // A policy that cannot be built is reported instead of silently kept.
    let (status, body) = harness
        .post(
            "/api/command",
            json!({ "type": "set_policy", "spec": "missing" }),
        )
        .await;
    assert_eq!(status, StatusCode::BAD_REQUEST);
    assert!(body["error"].as_str().unwrap().contains("no such policy"));
}

#[tokio::test]
async fn pause_resume_and_reset_are_visible_in_the_snapshot() {
    let Some(harness) = Harness::start() else {
        return;
    };

    for (action, paused) in [("pause", true), ("resume", false)] {
        let (status, _) = harness
            .post(
                "/api/command",
                json!({ "type": "scenario", "action": action, "name": null }),
            )
            .await;
        assert_eq!(status, StatusCode::OK);
        let snapshot = harness
            .wait_for_snapshot(action, |snapshot| snapshot["paused"] == paused)
            .await;
        assert_eq!(snapshot["paused"], paused, "{action}");
    }

    let (status, _) = harness
        .post("/api/command", json!({ "type": "reset", "seed": null }))
        .await;
    assert_eq!(status, StatusCode::OK);
    let snapshot = harness
        .wait_for_snapshot("reset", |snapshot| {
            snapshot["paused"] == false && snapshot["cmd"]["vx"] == 0.0
        })
        .await;
    assert_eq!(snapshot["paused"], false);
    assert_eq!(snapshot["cmd"]["vx"], 0.0);
}

#[tokio::test]
async fn the_asset_endpoint_only_serves_pinned_files() {
    let Some(harness) = Harness::start() else {
        return;
    };

    let (status, body) = harness.get("/api/assets/deadbeef/robot.stl").await;
    assert_eq!(status, StatusCode::NOT_FOUND);
    assert!(body["error"].as_str().unwrap().contains("no pinned asset"));

    // A real hash with the wrong file name is still a 404.
    let pinned = robospace_core::assets::manifest::FILES
        .iter()
        .find(|file| file.bundle_path.ends_with(".yaml"))
        .expect("a pinned yaml");
    let (status, body) = harness
        .get(&format!("/api/assets/{}/wrong.yaml", pinned.sha256))
        .await;
    assert_eq!(status, StatusCode::NOT_FOUND);
    assert!(body["error"].as_str().unwrap().contains("not wrong.yaml"));

    // The right pair is served from the bundle, with the hashed cache policy.
    let name = pinned.bundle_path.rsplit('/').next().unwrap();
    let response = harness
        .app()
        .oneshot(
            Request::builder()
                .uri(format!("/api/assets/{}/{}", pinned.sha256, name))
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(response.status(), StatusCode::OK);
    assert_eq!(
        response
            .headers()
            .get(header::CACHE_CONTROL)
            .unwrap()
            .to_str()
            .unwrap(),
        "public, max-age=31536000, immutable"
    );
    assert!(
        response
            .headers()
            .get(header::CONTENT_TYPE)
            .unwrap()
            .to_str()
            .unwrap()
            .contains("yaml")
    );
}

#[tokio::test]
async fn a_missing_or_corrupted_bundle_file_is_reported() {
    let Some(harness) = Harness::start() else {
        return;
    };

    let pinned = robospace_core::assets::manifest::FILES
        .iter()
        .find(|file| file.bundle_path.ends_with(".yaml"))
        .expect("a pinned yaml");
    let name = pinned.bundle_path.rsplit('/').next().unwrap();

    // An empty layout: the file is pinned but not on disk.
    let empty = tempfile::tempdir().unwrap();
    let mut state = harness.state();
    state.layout = Arc::new(AssetLayout::at(empty.path()));
    let response = router(state)
        .oneshot(
            Request::builder()
                .uri(format!("/api/assets/{}/{}", pinned.sha256, name))
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(response.status(), StatusCode::NOT_FOUND);

    // A file that does not match its pinned hash is a server-side failure.
    let bundle = empty
        .path()
        .join(robospace_core::assets::manifest::BUNDLE_ID);
    let path = bundle.join(pinned.bundle_path);
    std::fs::create_dir_all(path.parent().unwrap()).unwrap();
    std::fs::write(&path, b"not the pinned bytes").unwrap();
    let mut state = harness.state();
    state.layout = Arc::new(AssetLayout::at(empty.path()));
    let response = router(state)
        .oneshot(
            Request::builder()
                .uri(format!("/api/assets/{}/{}", pinned.sha256, name))
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(response.status(), StatusCode::INTERNAL_SERVER_ERROR);
}

#[tokio::test]
async fn a_token_guards_the_api_but_not_the_shell() {
    let Some(mut harness) = Harness::start() else {
        return;
    };
    harness.token = Some("s3cret".to_string());

    let (status, _) = harness.get("/api/health").await;
    assert_eq!(status, StatusCode::UNAUTHORIZED);

    let request = Request::builder()
        .uri("/api/health")
        .header(header::AUTHORIZATION, "Bearer s3cret")
        .body(Body::empty())
        .unwrap();
    let (status, body) = harness.call(request).await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(body["token_required"], true);

    let request = Request::builder()
        .uri("/api/health")
        .header(header::AUTHORIZATION, "Bearer wrong")
        .body(Body::empty())
        .unwrap();
    let (status, _) = harness.call(request).await;
    assert_eq!(status, StatusCode::UNAUTHORIZED);

    // The SPA shell carries no simulation data, so it stays public.
    let response = harness
        .app()
        .oneshot(Request::builder().uri("/").body(Body::empty()).unwrap())
        .await
        .unwrap();
    assert_eq!(response.status(), StatusCode::OK);

    // A browser cannot set headers on a WebSocket handshake, so the stream
    // accepts the token in the query string. The handshake is real: a rejected
    // token fails before the upgrade.
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let app = harness.app();
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });
    let rejected = tokio_tungstenite::connect_async(format!("ws://{addr}/api/stream")).await;
    assert!(rejected.is_err(), "no token, no upgrade");
    let (mut socket, _) =
        tokio_tungstenite::connect_async(format!("ws://{addr}/api/stream?token=s3cret"))
            .await
            .expect("the query token authorises the upgrade");
    socket.close(None).await.unwrap();
    server.abort();
}

#[tokio::test]
async fn unknown_paths_serve_the_shell() {
    let Some(harness) = Harness::start() else {
        return;
    };
    let response = harness
        .app()
        .oneshot(
            Request::builder()
                .uri("/walk/omni")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(response.status(), StatusCode::OK);
    let bytes = response.into_body().collect().await.unwrap().to_bytes();
    assert_eq!(String::from_utf8_lossy(&bytes), "<html>shell</html>");
}

#[tokio::test]
async fn the_websocket_stream_pushes_snapshots() {
    use futures_util::StreamExt;
    use tokio_tungstenite::tungstenite::Message;

    let Some(harness) = Harness::start() else {
        return;
    };
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let app = harness.app();
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });

    let (mut socket, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/stream"))
        .await
        .expect("websocket handshake");

    let message = tokio::time::timeout(std::time::Duration::from_secs(10), socket.next())
        .await
        .expect("a snapshot within ten seconds")
        .expect("a message")
        .expect("a text frame");
    let text = match message {
        Message::Text(text) => text.to_string(),
        other => panic!("expected text, got {other:?}"),
    };
    let value: Value = serde_json::from_str(&text).unwrap();
    assert_eq!(value["type"], "snapshot");
    assert_eq!(value["schema"], robospace_core::SCHEMA_VERSION);
    assert_eq!(value["data"]["terrain"], "flat");

    // Closing the socket ends the pump instead of leaking the task.
    socket.close(None).await.unwrap();
    server.abort();
}

#[tokio::test]
async fn every_command_variant_reaches_the_engine_thread() {
    use robospace_core::protocol::{Command, ScenarioAction};
    use robospace_core::{CmdVel, FaultKind, JOINT_COUNT};

    let Some(harness) = Harness::start() else {
        return;
    };
    let host = harness.host.clone();

    // Scenario: start with a name, stop, resume, reset.
    for command in [
        Command::Scenario {
            action: ScenarioAction::Start,
            name: Some("walk-omni".to_string()),
        },
        Command::Scenario {
            action: ScenarioAction::Stop,
            name: None,
        },
        Command::Scenario {
            action: ScenarioAction::Resume,
            name: None,
        },
        Command::Scenario {
            action: ScenarioAction::Reset,
            name: None,
        },
        Command::Reset { seed: Some(7) },
        Command::Reset { seed: None },
    ] {
        host.command(command).await.expect("accepted");
    }

    // Joint targets are clamped, never rejected.
    host.command(Command::JointTargets {
        position: [0.0; JOINT_COUNT],
    })
    .await
    .expect("joint targets");

    // A policy switch only carries the fields that changed.
    host.command(Command::SetPolicy {
        spec: None,
        model: Some("policy.onnx".to_string()),
        index: Some(0),
    })
    .await
    .expect("policy switch");

    // Faults: on, idempotent on, then off.
    for enabled in [true, true, false] {
        host.command(Command::Fault {
            kind: FaultKind::CanDrop,
            enabled,
        })
        .await
        .expect("fault");
    }

    // The engine thread is still alive after all of that.
    host.command(Command::CmdVel {
        vx: 0.0,
        vy: 0.0,
        yaw: 0.0,
    })
    .await
    .expect("alive");
    let snapshot = host.latest();
    assert_eq!(snapshot.cmd, CmdVel::zero());
}

#[tokio::test]
async fn a_paused_host_keeps_heartbeating() {
    use robospace_core::protocol::{Command, ScenarioAction};

    let Some(harness) = Harness::start() else {
        return;
    };
    let mut snapshots = harness.host.subscribe();
    harness
        .host
        .command(Command::Scenario {
            action: ScenarioAction::Pause,
            name: None,
        })
        .await
        .expect("pause");

    // Nothing steps while paused, but a client must still be able to tell the
    // difference between "stopped" and "connection died". Snapshots published
    // before the pause are still queued on the channel, so drain until one
    // carries the paused flag.
    let deadline = tokio::time::Instant::now() + std::time::Duration::from_secs(10);
    loop {
        let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
        assert!(
            !remaining.is_zero(),
            "no paused snapshot within ten seconds"
        );
        let snapshot = tokio::time::timeout(remaining, snapshots.recv())
            .await
            .expect("a heartbeat within ten seconds")
            .expect("a snapshot");
        if snapshot.paused {
            break;
        }
    }
}

#[tokio::test]
async fn a_run_stops_at_its_simulated_duration() {
    let Some(fixture) = Fixture::load() else {
        return;
    };
    let fixture = Arc::new(fixture);
    let host = SimHost::spawn(
        fixture.engine(),
        Box::new(Builder {
            fixture: fixture.clone(),
        }),
        RunRequest::new("stand"),
        HostOptions {
            publish_hz: 100.0,
            max_sim_seconds: Some(0.05),
        },
    );

    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(10);
    loop {
        let snapshot = host.latest();
        if snapshot.paused {
            assert!(snapshot.sim_time >= 0.05);
            break;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "the host never reached its duration"
        );
        tokio::time::sleep(std::time::Duration::from_millis(10)).await;
    }
}
