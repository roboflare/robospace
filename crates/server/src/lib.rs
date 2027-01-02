//! axum API. The engine lives on its own thread so MuJoCo and ngspice stay off the async runtime.

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use axum::extract::ws::{Message, WebSocketUpgrade};
use axum::extract::{Path, State};
use axum::http::{header, HeaderMap, HeaderValue, StatusCode};
use axum::response::IntoResponse;
use axum::routing::{get, post};
use axum::{Json, Router};
use serde::Deserialize;
use tower_http::services::ServeDir;

use robospace_core::joy::{JoyBridge, JoyFrame};
use robospace_core::model::load_system;
use robospace_core::protocol::DepthFrame;
use robospace_core::{Engine, Scene, Snapshot};

enum Job {
    Up(Sender<std::result::Result<(), String>>),
    Down(Sender<std::result::Result<(), String>>),
    Pause(Sender<std::result::Result<(), String>>),
    Resume(Sender<std::result::Result<(), String>>),
    Exec(String, Sender<std::result::Result<(), String>>),
    Serial(String, Sender<std::result::Result<(), String>>),
    Resize(u16, u16, Sender<std::result::Result<(), String>>),
}

struct Hub {
    jobs: Sender<Job>,
    snapshot: Arc<Mutex<Snapshot>>,
    scene: Arc<Mutex<Scene>>,
    deck: Arc<String>,
    joy: Arc<JoyBridge>,
    health: Arc<Mutex<robospace_core::Health>>,
    depth: Arc<Mutex<DepthFrame>>,
    token: String,
}

static ENGINE_STOP: AtomicBool = AtomicBool::new(false);
static SERVE_STOP: AtomicBool = AtomicBool::new(false);
static STREAM_STOP: AtomicBool = AtomicBool::new(false);

pub fn request_engine_stop_for_test() {
    ENGINE_STOP.store(true, Ordering::Relaxed);
}

pub fn request_serve_stop_for_test() {
    SERVE_STOP.store(true, Ordering::Relaxed);
}

pub fn release_stream_for_test() {
    STREAM_STOP.store(true, Ordering::Relaxed);
}

pub fn reset_stops_for_test() {
    ENGINE_STOP.store(false, Ordering::Relaxed);
    SERVE_STOP.store(false, Ordering::Relaxed);
    STREAM_STOP.store(false, Ordering::Relaxed);
}

async fn serve_tick() {
    tokio::time::sleep(Duration::from_millis(15)).await;
}

async fn wait_until_serve_stop() {
    loop {
        std::hint::spin_loop();
        if SERVE_STOP.load(Ordering::Relaxed) {
            break;
        }
        serve_tick().await;
    }
}

pub struct ServeNet {
    pub bridge_host: String,
    pub can_port: Option<u16>,
    pub imu_port: Option<u16>,
    pub joy_port: Option<u16>,
    pub depth_port: Option<u16>,
}

impl Default for ServeNet {
    fn default() -> Self {
        Self {
            bridge_host: "127.0.0.1".into(),
            can_port: None,
            imu_port: None,
            joy_port: None,
            depth_port: None,
        }
    }
}

pub async fn serve(config: PathBuf, host: &str, port: u16, web_dir: PathBuf) -> anyhow::Result<()> {
    serve_with(config, host, port, web_dir, ServeNet::default()).await
}

pub async fn serve_with(
    config: PathBuf,
    host: &str,
    port: u16,
    web_dir: PathBuf,
    net: ServeNet,
) -> anyhow::Result<()> {
    let listener = tokio::net::TcpListener::bind((host, port)).await?;
    let address = listener.local_addr()?;
    println!("listening on http://{address}");
    serve_listener_with(listener, config, web_dir, wait_until_serve_stop(), net).await
}

pub async fn serve_listener(
    listener: tokio::net::TcpListener,
    config: PathBuf,
    web_dir: PathBuf,
    shutdown: impl std::future::Future<Output = ()> + Send + 'static,
) -> anyhow::Result<()> {
    serve_listener_with(listener, config, web_dir, shutdown, ServeNet::default()).await
}

pub async fn serve_listener_with(
    listener: tokio::net::TcpListener,
    config: PathBuf,
    web_dir: PathBuf,
    shutdown: impl std::future::Future<Output = ()> + Send + 'static,
    net: ServeNet,
) -> anyhow::Result<()> {
    let mut system = load_system(&config)?;
    if let Some(port) = net.can_port {
        system.motion.bridge.can_port = port;
    }
    if let Some(port) = net.imu_port {
        system.motion.bridge.imu_port = port;
    }
    if let Some(port) = net.joy_port {
        system.motion.bridge.joy_port = port;
    }
    if let Some(port) = net.depth_port {
        system.motion.bridge.depth_port = port;
    }
    let hub = spawn_engine(system, &net.bridge_host)?;
    let (tx, _) = tokio::sync::broadcast::channel::<String>(32);
    let snapshot = Arc::clone(&hub.snapshot);
    let tx_loop = tx.clone();
    tokio::spawn(async move {
        let mut last_seq = None;
        loop {
            tokio::time::sleep(Duration::from_millis(33)).await;
            let mut snap = snapshot.lock().expect("snapshot").clone();
            if last_seq == Some(snap.serial_seq) {
                snap.serial_tail.clear();
            } else {
                last_seq = Some(snap.serial_seq);
            }
            let text = serde_json::to_string(&snap).unwrap_or_default();
            let _ = tx_loop.send(text);
        }
    });
    let state = AppState { hub, tx };
    let mut router = Router::new()
        .route("/api/health", get(health))
        .route("/api/session", get(session))
        .route("/api/scene", get(scene))
        .route("/api/snapshot", get(snapshot_route))
        .route("/api/deck", get(deck))
        .route("/api/board", post(board))
        .route("/api/joy", post(joy))
        .route("/api/depth", get(depth))
        .route("/api/assets/{*path}", get(asset))
        .route("/api/stream", get(stream))
        .with_state(state);
    if web_dir.is_dir() {
        router = router.fallback_service(ServeDir::new(web_dir));
    }
    axum::serve(listener, router)
        .with_graceful_shutdown(shutdown)
        .await?;
    Ok(())
}

#[derive(Clone)]
struct AppState {
    hub: Arc<Hub>,
    tx: tokio::sync::broadcast::Sender<String>,
}

fn spawn_engine(
    system: robospace_core::LoadedSystem,
    bridge_host: &str,
) -> anyhow::Result<Arc<Hub>> {
    let rate = system.motion.rate_hz.max(1);
    let (jobs_tx, jobs_rx) = mpsc::channel::<Job>();
    let engine = Engine::open_with(system, true, bridge_host)?;
    let joy = engine.joy();
    let snapshot = Arc::new(Mutex::new(engine.snapshot()));
    let scene = Arc::new(Mutex::new(engine.scene()));
    let health = Arc::new(Mutex::new(engine.health()));
    let depth = Arc::new(Mutex::new(engine.depth_frame()));
    let deck = Arc::new(engine.deck().to_string());
    let snap_thread = Arc::clone(&snapshot);
    let scene_thread = Arc::clone(&scene);
    let health_thread = Arc::clone(&health);
    let depth_thread = Arc::clone(&depth);
    let period = Duration::from_secs_f64(1.0 / f64::from(rate));
    thread::spawn(move || {
        engine_loop(
            engine,
            jobs_rx,
            snap_thread,
            scene_thread,
            health_thread,
            depth_thread,
            period,
        )
    });
    Ok(Arc::new(Hub {
        jobs: jobs_tx,
        snapshot,
        scene,
        deck,
        joy,
        health,
        depth,
        token: session_token(),
    }))
}

fn urandom_path() -> PathBuf {
    #[cfg(test)]
    {
        if let Some(path) = URANDOM_PATH.lock().expect("urandom").clone() {
            return path;
        }
    }
    PathBuf::from("/dev/urandom")
}

fn session_token() -> String {
    if token_fallback() {
        return hex(&std::process::id().to_le_bytes());
    }
    let mut bytes = [0u8; 16];
    if let Ok(mut file) = std::fs::File::open(urandom_path()) {
        use std::io::Read;
        if file.read_exact(&mut bytes).is_ok() {
            return hex(&bytes);
        }
    }
    hex(&std::process::id().to_le_bytes())
}

fn token_fallback() -> bool {
    #[cfg(test)]
    {
        TOKEN_FALLBACK.load(Ordering::Relaxed)
    }
    #[cfg(not(test))]
    {
        false
    }
}

#[cfg(test)]
static TOKEN_FALLBACK: AtomicBool = AtomicBool::new(false);

#[cfg(test)]
static URANDOM_PATH: Mutex<Option<PathBuf>> = Mutex::new(None);

#[cfg(test)]
pub fn force_token_fallback_for_test(on: bool) {
    TOKEN_FALLBACK.store(on, Ordering::Relaxed);
}

#[cfg(test)]
pub fn set_urandom_path_for_test(path: Option<PathBuf>) {
    *URANDOM_PATH.lock().expect("urandom") = path;
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|byte| format!("{byte:02x}")).collect()
}

fn authorized(headers: &HeaderMap, token: &str) -> bool {
    headers
        .get("x-robospace-token")
        .and_then(|value| value.to_str().ok())
        == Some(token)
}

fn engine_loop(
    mut engine: Engine,
    jobs: Receiver<Job>,
    snapshot: Arc<Mutex<Snapshot>>,
    scene: Arc<Mutex<Scene>>,
    health: Arc<Mutex<robospace_core::Health>>,
    depth: Arc<Mutex<DepthFrame>>,
    period: Duration,
) {
    let publish = |engine: &Engine| {
        *snapshot.lock().expect("snapshot") = engine.snapshot();
        *scene.lock().expect("scene") = engine.scene();
        *health.lock().expect("health") = engine.health();
        *depth.lock().expect("depth") = engine.depth_frame();
    };
    loop {
        if ENGINE_STOP.load(Ordering::Relaxed) {
            break;
        }
        match jobs.recv_timeout(period) {
            Ok(Job::Up(reply)) => {
                let result = job_status(engine.board_up());
                publish(&engine);
                let _ = reply.send(result);
            }
            Ok(Job::Down(reply)) => {
                engine.board_down();
                publish(&engine);
                let _ = reply.send(Ok(()));
            }
            Ok(Job::Pause(reply)) => {
                let result = job_status(engine.pause());
                publish(&engine);
                let _ = reply.send(result);
            }
            Ok(Job::Resume(reply)) => {
                let result = job_status(engine.resume());
                publish(&engine);
                let _ = reply.send(result);
            }
            Ok(Job::Exec(command, reply)) => {
                // SSH can take seconds; keep the plant clock off that wait.
                let target = engine.exec_target().map_err(|error| error.to_string());
                thread::spawn(move || {
                    let _ = reply.send(exec_reply(target, &command));
                });
            }
            Ok(Job::Serial(data, reply)) => {
                let result = job_status(engine.board_serial(&data));
                publish(&engine);
                let _ = reply.send(result);
            }
            Ok(Job::Resize(rows, cols, reply)) => {
                // SSH can take seconds; keep the plant clock off that wait.
                let target = engine.resize_target().map_err(|error| error.to_string());
                thread::spawn(move || {
                    let _ = reply.send(resize_reply(target, rows, cols));
                });
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        }
        engine.tick();
        publish(&engine);
    }
}

async fn health(State(state): State<AppState>) -> Json<robospace_core::Health> {
    Json(state.hub.health.lock().expect("health").clone())
}

async fn session(State(state): State<AppState>) -> Json<serde_json::Value> {
    Json(serde_json::json!({ "token": state.hub.token }))
}

async fn scene(State(state): State<AppState>) -> Json<Scene> {
    Json(state.hub.scene.lock().expect("scene").clone())
}

async fn snapshot_route(State(state): State<AppState>) -> Json<Snapshot> {
    Json(state.hub.snapshot.lock().expect("snapshot").clone())
}

async fn depth(State(state): State<AppState>) -> Json<DepthFrame> {
    Json(state.hub.depth.lock().expect("depth").clone())
}

async fn deck(State(state): State<AppState>) -> impl IntoResponse {
    (
        [(
            header::CONTENT_TYPE,
            HeaderValue::from_static("text/plain; charset=utf-8"),
        )],
        state.hub.deck.as_str().to_string(),
    )
}

#[derive(Deserialize)]
struct BoardBody {
    action: String,
    #[serde(default)]
    command: String,
    #[serde(default)]
    rows: u16,
    #[serde(default)]
    cols: u16,
}

async fn board(
    State(state): State<AppState>,
    headers: HeaderMap,
    Json(body): Json<BoardBody>,
) -> impl IntoResponse {
    if !authorized(&headers, &state.hub.token) {
        return (StatusCode::UNAUTHORIZED, "missing session token".into());
    }
    let (tx, rx) = mpsc::channel();
    let job = match body.action.as_str() {
        "up" => Job::Up(tx),
        "down" => Job::Down(tx),
        "pause" => Job::Pause(tx),
        "resume" => Job::Resume(tx),
        "exec" => Job::Exec(body.command, tx),
        "serial" => Job::Serial(body.command, tx),
        "resize" => Job::Resize(body.rows, body.cols, tx),
        other => {
            return (
                StatusCode::BAD_REQUEST,
                format!("unknown board action `{other}`"),
            );
        }
    };
    if state.hub.jobs.send(job).is_err() {
        return (StatusCode::INTERNAL_SERVER_ERROR, "engine stopped".into());
    }
    board_status(rx.recv())
}

#[derive(Deserialize)]
struct JoyBody {
    #[serde(default)]
    buttons: Vec<u8>,
    #[serde(default)]
    axes: Vec<i16>,
}

async fn joy(
    State(state): State<AppState>,
    headers: HeaderMap,
    Json(body): Json<JoyBody>,
) -> impl IntoResponse {
    if !authorized(&headers, &state.hub.token) {
        return (StatusCode::UNAUTHORIZED, "missing session token".into());
    }
    let Some(frame) = JoyFrame::from_lists(&body.buttons, &body.axes) else {
        return (
            StatusCode::BAD_REQUEST,
            "joy frame needs 11 buttons and 6 axes".to_string(),
        );
    };
    state.hub.joy.inject(frame);
    (StatusCode::OK, "ok".into())
}

fn job_status(result: robospace_core::Result<()>) -> std::result::Result<(), String> {
    result.map_err(|error| error.to_string())
}

fn resize_reply(
    target: std::result::Result<robospace_core::model::GuestConfig, String>,
    rows: u16,
    cols: u16,
) -> std::result::Result<(), String> {
    match target {
        Ok(guest) => job_status(robospace_core::guest::resize_serial(&guest, rows, cols)),
        Err(error) => Err(error),
    }
}

fn exec_reply(
    target: std::result::Result<robospace_core::model::GuestConfig, String>,
    command: &str,
) -> std::result::Result<(), String> {
    match target {
        Ok(guest) => job_status(robospace_core::guest::ssh_exec(&guest, command)),
        Err(error) => Err(error),
    }
}

fn board_status(
    result: std::result::Result<std::result::Result<(), String>, mpsc::RecvError>,
) -> (StatusCode, String) {
    match result {
        Ok(Ok(())) => (StatusCode::OK, "ok".into()),
        Ok(Err(error)) => (StatusCode::BAD_REQUEST, error),
        Err(_) => (StatusCode::INTERNAL_SERVER_ERROR, "no reply".into()),
    }
}

async fn asset(Path(path): Path<String>) -> impl IntoResponse {
    let Some(file) = robospace_core::assets::resolve(&path) else {
        return (StatusCode::NOT_FOUND, Vec::new()).into_response();
    };
    match std::fs::read(&file) {
        Ok(bytes) => {
            let kind = content_type(&path);
            ([(header::CONTENT_TYPE, kind)], bytes).into_response()
        }
        Err(_) => (StatusCode::NOT_FOUND, Vec::new()).into_response(),
    }
}

fn content_type(path: &str) -> &'static str {
    if path.ends_with(".STL") || path.ends_with(".stl") {
        "model/stl"
    } else if path.ends_with(".stp") || path.ends_with(".step") || path.ends_with(".STEP") {
        "model/step"
    } else if path.ends_with(".xml") || path.ends_with(".urdf") {
        "application/xml"
    } else {
        "application/octet-stream"
    }
}

async fn stream(State(state): State<AppState>, upgrade: WebSocketUpgrade) -> impl IntoResponse {
    let mut rx = state.tx.subscribe();
    upgrade.on_upgrade(move |mut socket| async move {
        while let Ok(text) = rx.recv().await {
            if socket.send(Message::Text(text.into())).await.is_err() {
                break;
            }
            if STREAM_STOP.swap(false, Ordering::Relaxed) {
                break;
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};

    fn config() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../configs/default.yaml")
    }

    fn temp(name: &str) -> PathBuf {
        let path = std::env::temp_dir().join(format!(
            "robospace-http-{name}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&path).unwrap();
        path
    }

    fn hinge_mjcf() -> String {
        let mut bodies = String::new();
        let mut motors = String::new();
        for name in robospace_core::joints::JOINT_NAMES {
            bodies.push_str(&format!(
                "<body name=\"{name}_link\" pos=\"0 0 0.02\"><joint name=\"{name}\" type=\"hinge\" axis=\"0 1 0\"/><geom type=\"sphere\" size=\"0.01\" mass=\"0.1\"/></body>"
            ));
            motors.push_str(&format!("<motor name=\"{name}\" joint=\"{name}\"/>"));
        }
        format!(
            "<mujoco><option timestep=\"0.002\"/><worldbody><body name=\"root\" pos=\"0 0 0.5\">{bodies}</body></worldbody><actuator>{motors}</actuator></mujoco>"
        )
    }

    fn exchange(address: std::net::SocketAddr, request: &str) -> String {
        let mut stream = std::net::TcpStream::connect(address).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_millis(800)))
            .unwrap();
        stream.write_all(request.as_bytes()).unwrap();
        stream.flush().unwrap();
        let mut body = Vec::new();
        let _ = stream.read_to_end(&mut body);
        let text = String::from_utf8_lossy(&body).into_owned();
        assert!(!text.is_empty(), "empty response from {address}");
        text
    }

    #[test]
    fn status_and_content_type_cover_every_arm() {
        assert_eq!(content_type("a.STL"), "model/stl");
        assert_eq!(content_type("a.stl"), "model/stl");
        assert_eq!(content_type("hardware/head_top.STEP"), "model/step");
        assert_eq!(content_type("a.xml"), "application/xml");
        assert_eq!(content_type("a.urdf"), "application/xml");
        assert_eq!(content_type("a.png"), "application/octet-stream");
        assert_eq!(content_type("a.stp"), "model/step");
        assert_eq!(content_type("a.step"), "model/step");
        assert_eq!(board_status(Ok(Ok(()))).1, "ok");
        assert_eq!(board_status(Ok(Err("bad".into()))).1, "bad");
        assert_eq!(board_status(Err(mpsc::RecvError)).1, "no reply");
        assert_eq!(resize_reply(Err("off".into()), 17, 77).unwrap_err(), "off");
        assert_eq!(exec_reply(Err("off".into()), "true").unwrap_err(), "off");
        let guest = robospace_core::model::load_system(&config())
            .unwrap()
            .boards
            .iter()
            .find_map(|board| board.guest.clone())
            .expect("default system has a guest");
        assert!(exec_reply(Ok(guest.clone()), "true").is_err());
        assert!(resize_reply(Ok(guest), 1, 77)
            .unwrap_err()
            .contains("serial size"));
        force_token_fallback_for_test(true);
        assert!(!session_token().is_empty());
        force_token_fallback_for_test(false);
        set_urandom_path_for_test(Some(PathBuf::from("/no/such/robospace-urandom")));
        assert!(!session_token().is_empty());
        let empty = temp("urandom");
        let empty_file = empty.join("empty");
        std::fs::write(&empty_file, b"").unwrap();
        set_urandom_path_for_test(Some(empty_file));
        assert!(!session_token().is_empty());
        set_urandom_path_for_test(None);
        assert_eq!(ServeNet::default().bridge_host, "127.0.0.1");
        assert!(!authorized(&HeaderMap::new(), "abc"));
        assert_eq!(DepthFrame::unavailable("unavailable").status, "unavailable");
    }

    #[tokio::test]
    async fn serve_stop_wait_observes_the_flag() {
        reset_stops_for_test();
        request_serve_stop_for_test();
        wait_until_serve_stop().await;
        reset_stops_for_test();
        tokio::spawn(async {
            tokio::time::sleep(Duration::from_millis(20)).await;
            request_serve_stop_for_test();
        });
        wait_until_serve_stop().await;
        reset_stops_for_test();
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn http_routes_board_commands_assets_and_the_socket() {
        reset_stops_for_test();
        let missing = serve(
            PathBuf::from("/no/such.yaml"),
            "127.0.0.1",
            0,
            PathBuf::from("missing-web"),
        )
        .await;
        assert!(missing.is_err());

        let held = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = held.local_addr().unwrap().port();
        let taken = serve(config(), "127.0.0.1", port, PathBuf::from("missing-web")).await;
        assert!(taken.is_err());
        drop(held);

        reset_stops_for_test();
        tokio::spawn(async {
            tokio::time::sleep(Duration::from_millis(800)).await;
            request_serve_stop_for_test();
        });
        serve(config(), "127.0.0.1", 0, PathBuf::from("missing-web"))
            .await
            .unwrap();
        reset_stops_for_test();

        let root = temp("cache");
        for relative in [
            "meshes/base_link.STL",
            "urdf/rpo.urdf",
            "terrain_assets/terrain_hfield.png",
            "LICENSE",
            "appearance/head_front.STL",
        ] {
            let path = root.join(relative);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(&path, b"asset").unwrap();
        }
        let mjcf = root.join("mjcf/rpo.xml");
        std::fs::create_dir_all(mjcf.parent().unwrap()).unwrap();
        std::fs::write(&mjcf, hinge_mjcf()).unwrap();
        robospace_core::assets::set_cache_root_global_for_test(Some(root));
        let boards = temp("boards");
        std::fs::write(boards.join("rdk_x5.stp"), b"step").unwrap();
        robospace_core::assets::set_board_cache_root_global_for_test(Some(boards));
        let empty_path = temp("no-tools");
        robospace_core::guest::set_path_override_global_for_test(Some(empty_path.into()));

        let web = temp("web");
        std::fs::write(web.join("index.html"), b"<html>robospace</html>").unwrap();
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        let (shutdown_tx, shutdown_rx) = tokio::sync::oneshot::channel::<()>();
        let server = tokio::spawn(serve_listener_with(
            listener,
            config(),
            web,
            wait_shutdown(shutdown_rx),
            ServeNet {
                bridge_host: "127.0.0.1".into(),
                can_port: Some(0),
                imu_port: Some(0),
                joy_port: Some(0),
                depth_port: Some(0),
            },
        ));
        tokio::time::sleep(Duration::from_millis(200)).await;
        assert!(
            !server.is_finished(),
            "server stopped before the first request"
        );

        let health = exchange(
            address,
            "GET /api/health HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(health.contains("200"), "health response: {health:?}");
        let scene = exchange(
            address,
            "GET /api/scene HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(scene.contains("200"), "{scene}");
        let snapshot = exchange(
            address,
            "GET /api/snapshot HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(snapshot.contains("joints"), "{snapshot}");
        assert!(snapshot.contains("\"joy\""), "{snapshot}");
        assert!(snapshot.contains("\"camera\""), "{snapshot}");
        assert!(!snapshot.contains("millimetres"), "{snapshot}");
        let depth = exchange(
            address,
            "GET /api/depth HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(depth.contains("200"), "{depth}");
        assert!(depth.contains("status"), "{depth}");
        assert!(snapshot.contains("serial_tail"), "{snapshot}");
        assert!(snapshot.contains("serial_seq"), "{snapshot}");
        let session = exchange(
            address,
            "GET /api/session HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(session.contains("token"), "{session}");
        let token = session
            .split("\"token\":\"")
            .nth(1)
            .and_then(|rest| rest.split('"').next())
            .unwrap_or("")
            .to_string();
        assert!(!token.is_empty(), "{session}");
        let denied = exchange(
            address,
            "POST /api/joy HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: 66\r\nConnection: close\r\n\r\n{\"buttons\":[0,0,1,0,0,0,0,0,0,0,0],\"axes\":[0,0,-32767,0,0,-32767]}",
        );
        assert!(denied.contains("401"), "{denied}");
        let joy_ok = exchange(
            address,
            &format!(
                "POST /api/joy HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nX-Robospace-Token: {token}\r\nContent-Length: 66\r\nConnection: close\r\n\r\n{{\"buttons\":[0,0,1,0,0,0,0,0,0,0,0],\"axes\":[0,0,-32767,0,0,-32767]}}"
            ),
        );
        assert!(joy_ok.contains("200"), "{joy_ok}");
        let joy_bad = exchange(
            address,
            &format!(
                "POST /api/joy HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nX-Robospace-Token: {token}\r\nContent-Length: 26\r\nConnection: close\r\n\r\n{{\"buttons\":[1],\"axes\":[0]}}"
            ),
        );
        assert!(joy_bad.contains("400"), "{joy_bad}");
        let deck = exchange(
            address,
            "GET /api/deck HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(deck.contains("text/plain"), "{deck}");
        let board_denied = exchange(
            address,
            "POST /api/board HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: 15\r\nConnection: close\r\n\r\n{\"action\":\"up\"}",
        );
        assert!(board_denied.contains("401"), "{board_denied}");
        let up = exchange(
            address,
            &format!(
                "POST /api/board HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nX-Robospace-Token: {token}\r\nContent-Length: 15\r\nConnection: close\r\n\r\n{{\"action\":\"up\"}}"
            ),
        );
        assert!(up.contains("400"), "{up}");
        let down = exchange(
            address,
            &format!(
                "POST /api/board HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nX-Robospace-Token: {token}\r\nContent-Length: 17\r\nConnection: close\r\n\r\n{{\"action\":\"down\"}}"
            ),
        );
        assert!(down.contains("200"), "{down}");
        let pause = exchange(
            address,
            &format!(
                "POST /api/board HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nX-Robospace-Token: {token}\r\nContent-Length: 18\r\nConnection: close\r\n\r\n{{\"action\":\"pause\"}}"
            ),
        );
        assert!(pause.contains("200"), "{pause}");
        let paused = exchange(
            address,
            "GET /api/snapshot HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(paused.contains("\"paused\":true"), "{paused}");
        let paused_depth = exchange(
            address,
            "GET /api/depth HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(paused_depth.contains("200"), "{paused_depth}");
        let resume = exchange(
            address,
            &format!(
                "POST /api/board HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nX-Robospace-Token: {token}\r\nContent-Length: 19\r\nConnection: close\r\n\r\n{{\"action\":\"resume\"}}"
            ),
        );
        assert!(resume.contains("200"), "{resume}");
        let exec = exchange(
            address,
            &format!(
                "POST /api/board HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nX-Robospace-Token: {token}\r\nContent-Length: 34\r\nConnection: close\r\n\r\n{{\"action\":\"exec\",\"command\":\"true\"}}"
            ),
        );
        assert!(exec.contains("400"), "{exec}");
        let serial = exchange(
            address,
            &format!(
                "POST /api/board HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nX-Robospace-Token: {token}\r\nContent-Length: 36\r\nConnection: close\r\n\r\n{{\"action\":\"serial\",\"command\":\"id\\n\"}}"
            ),
        );
        assert!(serial.contains("400"), "{serial}");
        let resize = exchange(
            address,
            &format!(
                "POST /api/board HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nX-Robospace-Token: {token}\r\nContent-Length: 39\r\nConnection: close\r\n\r\n{{\"action\":\"resize\",\"rows\":17,\"cols\":77}}"
            ),
        );
        assert!(resize.contains("400"), "{resize}");
        let other = exchange(
            address,
            &format!(
                "POST /api/board HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nX-Robospace-Token: {token}\r\nContent-Length: 17\r\nConnection: close\r\n\r\n{{\"action\":\"nope\"}}"
            ),
        );
        assert!(other.contains("unknown"));
        let missing_asset = exchange(
            address,
            "GET /api/assets/nope.txt HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(missing_asset.contains("404"));
        let stl = exchange(address, "GET /api/assets/meshes/base_link.STL HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n");
        assert!(stl.contains("model/stl"), "{stl}");
        let head = exchange(
            address,
            "GET /api/assets/appearance/head_front.STL HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(head.contains("model/stl"), "{head}");
        let step = exchange(
            address,
            "GET /api/assets/boards/rdk_x5.stp HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(step.contains("model/step"), "{step}");
        assert!(step.contains("step"));
        let xml = exchange(
            address,
            "GET /api/assets/mjcf/rpo.xml HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(xml.contains("application/xml"), "{xml}");
        let urdf = exchange(address, "GET /api/assets/urdf/rpo.urdf HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n");
        assert!(urdf.contains("xml"), "{urdf}");
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let license = robospace_core::assets::cache_dir().join("LICENSE");
            let mut permissions = std::fs::metadata(&license).unwrap().permissions();
            permissions.set_mode(0o000);
            std::fs::set_permissions(&license, permissions).unwrap();
        }
        let hidden = exchange(
            address,
            "GET /api/assets/LICENSE HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(hidden.contains("404"), "{hidden}");
        let png = exchange(address, "GET /api/assets/terrain_assets/terrain_hfield.png HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n");
        assert!(png.contains("octet-stream"), "{png}");
        let index = exchange(
            address,
            "GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(index.contains("robospace"), "{index}");

        async fn wait_shutdown(rx: tokio::sync::oneshot::Receiver<()>) {
            let _ = rx.await;
        }

        let mut socket = std::net::TcpStream::connect(address).unwrap();
        socket
            .set_read_timeout(Some(Duration::from_millis(500)))
            .unwrap();
        socket
            .write_all(
                b"GET /api/stream HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n",
            )
            .unwrap();
        let mut bytes = [0u8; 256];
        let _ = socket.read(&mut bytes);
        tokio::time::sleep(Duration::from_millis(80)).await;
        let mut dropped = std::net::TcpStream::connect(address).unwrap();
        dropped
            .write_all(
                b"GET /api/stream HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n",
            )
            .unwrap();
        drop(dropped);
        tokio::time::sleep(Duration::from_millis(80)).await;
        release_stream_for_test();
        tokio::time::sleep(Duration::from_millis(80)).await;
        drop(socket);
        tokio::time::sleep(Duration::from_millis(120)).await;

        let _ = shutdown_tx.send(());
        server.await.unwrap().unwrap();

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        let (shutdown_tx, shutdown_rx) = tokio::sync::oneshot::channel::<()>();
        let server = tokio::spawn(serve_listener(
            listener,
            config(),
            temp("not-a-dir").join("file"),
            wait_shutdown(shutdown_rx),
        ));
        tokio::time::sleep(Duration::from_millis(50)).await;
        request_engine_stop_for_test();
        tokio::time::sleep(Duration::from_millis(40)).await;
        let stopped_session = exchange(
            address,
            "GET /api/session HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        let stopped_token = stopped_session
            .split("\"token\":\"")
            .nth(1)
            .and_then(|rest| rest.split('"').next())
            .unwrap_or("");
        let stopped = exchange(
            address,
            &format!(
                "POST /api/board HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nX-Robospace-Token: {stopped_token}\r\nContent-Length: 17\r\nConnection: close\r\n\r\n{{\"action\":\"down\"}}"
            ),
        );
        assert!(stopped.contains("engine stopped"), "{stopped}");
        let stopped_depth = exchange(
            address,
            "GET /api/depth HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(
            stopped_depth.contains("unavailable") || stopped_depth.contains("200"),
            "{stopped_depth}"
        );
        let page = exchange(
            address,
            "GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(page.contains("404"), "{page}");
        let _ = shutdown_tx.send(());
        server.await.unwrap().unwrap();
        robospace_core::assets::set_cache_root_global_for_test(None);
        robospace_core::assets::set_board_cache_root_global_for_test(None);
        robospace_core::guest::set_path_override_global_for_test(None);
        reset_stops_for_test();
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn exec_without_a_guest_board_fails_before_ssh() {
        reset_stops_for_test();
        let root = temp("no-guest");
        let configs = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../configs");
        let yaml = root.join("system.yaml");
        std::fs::write(
            &yaml,
            format!(
                "circuit:\n  modules:\n    - {{ id: battery, file: {} }}\n    - {{ id: tri_one, file: {} }}\n  feeds:\n    - module: battery\n      port: xt60\n      voltage_v: 48.0\n      source: \"ideal pack for the no-guest exec probe\"\n  links:\n    - id: battery_xt60\n      kind: power\n      from: {{ module: battery, port: xt60 }}\n      to: {{ module: tri_one, port: xt60_in }}\n      resistance_ohm: 0.02\n      source: \"lumped XT60 battery lead, 20 mOhm\"\nmotion: {}\n",
                configs.join("boards/battery.yaml").display(),
                configs.join("boards/tri_one.yaml").display(),
                configs.join("robots/roboto_origin.yaml").display()
            ),
        )
        .unwrap();
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        let (shutdown_tx, shutdown_rx) = tokio::sync::oneshot::channel::<()>();
        let server = tokio::spawn(serve_listener(
            listener,
            yaml,
            temp("no-guest-web"),
            wait_shutdown(shutdown_rx),
        ));
        tokio::time::sleep(Duration::from_millis(200)).await;
        assert!(
            !server.is_finished(),
            "server stopped before the no-guest probe"
        );
        let session = exchange(
            address,
            "GET /api/session HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        let token = session
            .split("\"token\":\"")
            .nth(1)
            .and_then(|rest| rest.split('"').next())
            .unwrap_or("")
            .to_string();
        assert!(!token.is_empty(), "{session}");
        let before = exchange(
            address,
            "GET /api/snapshot HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        let exec = exchange(
            address,
            &format!(
                "POST /api/board HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nX-Robospace-Token: {token}\r\nContent-Length: 34\r\nConnection: close\r\n\r\n{{\"action\":\"exec\",\"command\":\"true\"}}"
            ),
        );
        assert!(exec.contains("400"), "{exec}");
        assert!(exec.contains("no board defines a guest Ubuntu"), "{exec}");
        let resize = exchange(
            address,
            &format!(
                "POST /api/board HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nX-Robospace-Token: {token}\r\nContent-Length: 39\r\nConnection: close\r\n\r\n{{\"action\":\"resize\",\"rows\":17,\"cols\":77}}"
            ),
        );
        assert!(resize.contains("400"), "{resize}");
        assert!(resize.contains("guest Ubuntu is off"), "{resize}");
        tokio::time::sleep(Duration::from_millis(80)).await;
        let after = exchange(
            address,
            "GET /api/snapshot HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        );
        assert!(after.contains("\"t\":"), "{after}");
        assert_ne!(
            before.split("\"t\":").nth(1),
            after.split("\"t\":").nth(1),
            "plant clock kept moving during the failed exec: {before} -> {after}"
        );
        let _ = shutdown_tx.send(());
        server.await.unwrap().unwrap();
        reset_stops_for_test();

        async fn wait_shutdown(rx: tokio::sync::oneshot::Receiver<()>) {
            let _ = rx.await;
        }
    }
}
