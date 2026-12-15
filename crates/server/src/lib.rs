//! axum API. The engine lives on its own thread so MuJoCo and ngspice stay off the async runtime.

use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use axum::extract::ws::{Message, WebSocketUpgrade};
use axum::extract::{Path, State};
use axum::http::{header, HeaderValue, StatusCode};
use axum::response::IntoResponse;
use axum::routing::{get, post};
use axum::{Json, Router};
use serde::Deserialize;
use tower_http::cors::CorsLayer;
use tower_http::services::ServeDir;

use robospace_core::model::load_system;
use robospace_core::{Engine, Scene, Snapshot};

enum Job {
    Up(Sender<std::result::Result<(), String>>),
    Down(Sender<std::result::Result<(), String>>),
    Exec(String, Sender<std::result::Result<(), String>>),
}

struct Hub {
    jobs: Sender<Job>,
    snapshot: Arc<Mutex<Snapshot>>,
    scene: Arc<Mutex<Scene>>,
    deck: Arc<String>,
}

pub async fn serve(config: PathBuf, port: u16, web_dir: PathBuf) -> anyhow::Result<()> {
    let system = load_system(&config)?;
    let hub = spawn_engine(system)?;
    let (tx, _) = tokio::sync::broadcast::channel::<String>(32);
    let snapshot = Arc::clone(&hub.snapshot);
    let tx_loop = tx.clone();
    tokio::spawn(async move {
        loop {
            tokio::time::sleep(Duration::from_millis(33)).await;
            let snap = snapshot.lock().expect("snapshot").clone();
            if let Ok(text) = serde_json::to_string(&snap) {
                let _ = tx_loop.send(text);
            }
        }
    });
    let state = AppState { hub, tx };
    let mut router = Router::new()
        .route("/api/health", get(health))
        .route("/api/scene", get(scene))
        .route("/api/snapshot", get(snapshot_route))
        .route("/api/deck", get(deck))
        .route("/api/board", post(board))
        .route("/api/assets/{*path}", get(asset))
        .route("/api/stream", get(stream))
        .layer(CorsLayer::permissive())
        .with_state(state);
    if web_dir.is_dir() {
        router = router.fallback_service(ServeDir::new(web_dir));
    }
    let listener = tokio::net::TcpListener::bind(("127.0.0.1", port)).await?;
    tracing::info!("robospace listening on http://127.0.0.1:{port}");
    axum::serve(listener, router).await?;
    Ok(())
}

#[derive(Clone)]
struct AppState {
    hub: Arc<Hub>,
    tx: tokio::sync::broadcast::Sender<String>,
}

fn spawn_engine(system: robospace_core::LoadedSystem) -> anyhow::Result<Arc<Hub>> {
    let rate = system.motion.rate_hz.max(1);
    let (jobs_tx, jobs_rx) = mpsc::channel::<Job>();
    let engine = Engine::open(system, true)?;
    let snapshot = Arc::new(Mutex::new(engine.snapshot()));
    let scene = Arc::new(Mutex::new(engine.scene()));
    let deck = Arc::new(engine.deck().to_string());
    let snap_thread = Arc::clone(&snapshot);
    let scene_thread = Arc::clone(&scene);
    let period = Duration::from_secs_f64(1.0 / f64::from(rate));
    thread::spawn(move || engine_loop(engine, jobs_rx, snap_thread, scene_thread, period));
    Ok(Arc::new(Hub {
        jobs: jobs_tx,
        snapshot,
        scene,
        deck,
    }))
}

fn engine_loop(
    mut engine: Engine,
    jobs: Receiver<Job>,
    snapshot: Arc<Mutex<Snapshot>>,
    scene: Arc<Mutex<Scene>>,
    period: Duration,
) {
    loop {
        match jobs.recv_timeout(period) {
            Ok(Job::Up(reply)) => {
                let _ = reply.send(engine.board_up().map_err(|error| error.to_string()));
            }
            Ok(Job::Down(reply)) => {
                engine.board_down();
                let _ = reply.send(Ok(()));
            }
            Ok(Job::Exec(command, reply)) => {
                let _ = reply.send(
                    engine
                        .board_exec(&command)
                        .map_err(|error| error.to_string()),
                );
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        }
        engine.tick();
        *snapshot.lock().expect("snapshot") = engine.snapshot();
        *scene.lock().expect("scene") = engine.scene();
    }
}

async fn health(State(state): State<AppState>) -> Json<robospace_core::Health> {
    let snap = state.hub.snapshot.lock().expect("snapshot").clone();
    Json(robospace_core::Health {
        ok: true,
        plant: snap.plant,
        circuit_backend: snap.circuit_backend,
        guest: snap.guest,
        ngspice: robospace_spice_available(),
        message: String::new(),
    })
}

fn robospace_spice_available() -> bool {
    robospace_core::spice_available()
}

async fn scene(State(state): State<AppState>) -> Json<Scene> {
    Json(state.hub.scene.lock().expect("scene").clone())
}

async fn snapshot_route(State(state): State<AppState>) -> Json<Snapshot> {
    Json(state.hub.snapshot.lock().expect("snapshot").clone())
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
}

async fn board(State(state): State<AppState>, Json(body): Json<BoardBody>) -> impl IntoResponse {
    let (tx, rx) = mpsc::channel();
    let job = match body.action.as_str() {
        "up" => Job::Up(tx),
        "down" => Job::Down(tx),
        "exec" => Job::Exec(body.command, tx),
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
    match rx.recv() {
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
            let kind = if path.ends_with(".STL") || path.ends_with(".stl") {
                "model/stl"
            } else if path.ends_with(".xml") || path.ends_with(".urdf") {
                "application/xml"
            } else {
                "application/octet-stream"
            };
            ([(header::CONTENT_TYPE, kind)], bytes).into_response()
        }
        Err(_) => (StatusCode::NOT_FOUND, Vec::new()).into_response(),
    }
}

async fn stream(State(state): State<AppState>, upgrade: WebSocketUpgrade) -> impl IntoResponse {
    let mut rx = state.tx.subscribe();
    upgrade.on_upgrade(move |mut socket| async move {
        while let Ok(text) = rx.recv().await {
            if socket.send(Message::Text(text.into())).await.is_err() {
                break;
            }
        }
    })
}
