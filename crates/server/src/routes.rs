//! HTTP and WebSocket API.
//!
//! Every front end (browser, desktop app, scripts) talks to the same routes, so
//! the routes are the contract: `/api/health` for readiness, `/api/scene` and
//! `/api/terrain` for geometry, `/api/snapshot` for polling, `/api/stream` for
//! the 30 Hz push and `/api/command` for input.

use std::sync::Arc;
use std::time::Instant;

use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::extract::{Path, State};
use axum::http::{Request, StatusCode, header};
use axum::middleware::{self, Next};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use robospace_core::assets::manifest::{self, PinnedFile};
use robospace_core::assets::{AssetLayout, AssetStatus, sha256_hex};
use robospace_core::protocol::{Command, SceneGraph, Snapshot};
use robospace_core::{AppConfig, SCHEMA_VERSION, Terrain};
use serde::Serialize;
use serde_json::{Value, json};
use tokio::sync::broadcast;

use crate::auth::{Auth, query_param};
use crate::error::ApiError;
use crate::host::{SUPPORTED_FAULTS, SimHost};
use crate::terrain::TerrainScene;
use crate::web::{self, WebSource};

/// Lookup from a mesh hash to the pinned bundle entry that produced it.
///
/// The scene URLs carry the hash, so the server never has to trust a path from
/// the client: it resolves the hash first and then insists that the requested
/// file name is the one the manifest pinned.
pub struct AssetIndex {
    by_sha: Vec<(&'static str, &'static PinnedFile)>,
}

impl AssetIndex {
    pub fn new() -> Self {
        Self {
            by_sha: manifest::FILES
                .iter()
                .map(|file| (file.sha256, file))
                .collect(),
        }
    }

    fn entry(&self, sha: &str) -> Option<&'static PinnedFile> {
        self.by_sha
            .iter()
            .find(|(candidate, _)| *candidate == sha)
            .map(|(_, file)| *file)
    }

    /// Read one pinned file, re-checking its hash so a corrupted cache cannot
    /// feed the browser geometry the simulation is not using.
    fn load(
        &self,
        layout: &AssetLayout,
        sha: &str,
        name: &str,
    ) -> Result<(Vec<u8>, &'static str), ApiError> {
        let entry = self
            .entry(sha)
            .ok_or_else(|| ApiError::not_found(format!("no pinned asset with hash {sha}")))?;
        if file_name(entry.bundle_path) != name {
            return Err(ApiError::not_found(format!(
                "hash {sha} is {}, not {name}",
                entry.bundle_path
            )));
        }
        let path = layout.bundle_dir().join(entry.bundle_path);
        let bytes = std::fs::read(&path).map_err(|error| {
            ApiError::not_found(format!(
                "{} is missing from the asset bundle ({error}); run `robospace assets fetch rpo`",
                path.display()
            ))
        })?;
        if sha256_hex(&bytes) != entry.sha256 {
            return Err(ApiError::internal(format!(
                "{} does not match its pinned hash; re-run `robospace assets fetch rpo --force`",
                path.display()
            )));
        }
        Ok((bytes, entry.bundle_path))
    }
}

impl Default for AssetIndex {
    fn default() -> Self {
        Self::new()
    }
}

fn file_name(path: &str) -> &str {
    path.rsplit('/').next().unwrap_or(path)
}

/// Shared state of one running server.
#[derive(Clone)]
pub struct ServerState {
    pub host: Arc<SimHost>,
    pub scene: Arc<SceneGraph>,
    pub terrains: Arc<Vec<(Terrain, TerrainScene)>>,
    pub config: Arc<AppConfig>,
    pub assets: Arc<AssetIndex>,
    pub layout: Arc<AssetLayout>,
    pub asset_status: Arc<AssetStatus>,
    pub auth: Auth,
    pub web: Arc<WebSource>,
    pub backend: Arc<str>,
    pub started: Instant,
}

impl ServerState {
    /// The terrain description the client should be drawing right now.
    fn terrain_scene(&self) -> Option<&TerrainScene> {
        let terrain = self.host.latest().terrain;
        self.terrains
            .iter()
            .find(|(candidate, _)| *candidate == terrain)
            .map(|(_, scene)| scene)
    }
}

/// Build the router.
pub fn router(state: ServerState) -> Router {
    let guard = state.clone();
    Router::new()
        .route("/api/health", get(health))
        .route("/api/scene", get(scene))
        .route("/api/terrain", get(terrain))
        .route("/api/config", get(config))
        .route("/api/snapshot", get(snapshot))
        .route("/api/assets/{sha}/{name}", get(asset))
        .route("/api/command", post(command))
        .route("/api/stream", get(stream))
        .layer(middleware::from_fn_with_state(guard, authorize))
        .fallback(spa)
        .with_state(state)
}

async fn authorize(
    State(state): State<ServerState>,
    request: Request<axum::body::Body>,
    next: Next,
) -> Response {
    if !state.auth.is_required() {
        return next.run(request).await;
    }

    let path = request.uri().path();
    // Static files and the SPA shell are public; they carry no simulation data.
    if !path.starts_with("/api/") {
        return next.run(request).await;
    }

    let bearer = request
        .headers()
        .get(header::AUTHORIZATION)
        .and_then(|value| value.to_str().ok());
    let query = query_param(request.uri().query(), "token");
    // Browsers cannot set headers on a WebSocket handshake, so the stream
    // accepts the token in the query string as well.
    let allowed =
        state.auth.check_bearer(bearer) || (path == "/api/stream" && state.auth.check_query(query));
    if allowed {
        next.run(request).await
    } else {
        ApiError::unauthorized().into_response()
    }
}

async fn health(State(state): State<ServerState>) -> Json<Value> {
    let snapshot = state.host.latest();
    Json(json!({
        "ok": true,
        "version": env!("CARGO_PKG_VERSION"),
        "schema": SCHEMA_VERSION,
        "backend": state.backend.as_ref(),
        "mujoco": state.backend.as_ref() == "mujoco",
        "vcan": vcan_available(),
        "assets": state.asset_status.as_ref(),
        "fallback_ready": state.asset_status.fallback_ready(),
        "policy": snapshot.policy,
        "scenario": snapshot.scenario,
        "terrain": snapshot.terrain,
        "uptime_s": state.started.elapsed().as_secs_f64(),
        "faults": SUPPORTED_FAULTS.map(|fault| fault.as_str()),
        "token_required": state.auth.is_required(),
    }))
}

async fn scene(State(state): State<ServerState>) -> Json<SceneGraph> {
    Json(state.scene.as_ref().clone())
}

async fn terrain(State(state): State<ServerState>) -> Result<Json<TerrainScene>, ApiError> {
    state
        .terrain_scene()
        .cloned()
        .map(Json)
        .ok_or_else(|| ApiError::not_found("no terrain description for the running simulation"))
}

async fn config(State(state): State<ServerState>) -> Json<AppConfig> {
    Json(state.config.as_ref().clone())
}

async fn snapshot(State(state): State<ServerState>) -> Json<Snapshot> {
    Json(state.host.latest())
}

async fn asset(
    State(state): State<ServerState>,
    Path((sha, name)): Path<(String, String)>,
) -> Result<Response, ApiError> {
    let (bytes, bundle_path) = state.assets.load(&state.layout, &sha, &name)?;
    let mime = mime_guess::from_path(bundle_path).first_or_octet_stream();
    Ok((
        StatusCode::OK,
        [
            (header::CONTENT_TYPE, mime.as_ref().to_string()),
            // Hashed content never changes, so it is safe to cache forever.
            (
                header::CACHE_CONTROL,
                "public, max-age=31536000, immutable".to_string(),
            ),
        ],
        bytes,
    )
        .into_response())
}

async fn command(
    State(state): State<ServerState>,
    Json(command): Json<Command>,
) -> Result<Json<Value>, ApiError> {
    state
        .host
        .command(command)
        .await
        .map_err(ApiError::bad_request)?;
    Ok(Json(json!({ "ok": true })))
}

async fn stream(State(state): State<ServerState>, upgrade: WebSocketUpgrade) -> Response {
    upgrade.on_upgrade(move |socket| pump(socket, state))
}

#[derive(Serialize)]
struct StreamMessage<'a> {
    #[serde(rename = "type")]
    kind: &'static str,
    schema: u32,
    data: &'a Snapshot,
}

async fn pump(mut socket: WebSocket, state: ServerState) {
    let mut snapshots = state.host.subscribe();
    if send(&mut socket, &state.host.latest()).await.is_err() {
        return;
    }

    loop {
        tokio::select! {
            received = snapshots.recv() => match received {
                Ok(snapshot) => {
                    if send(&mut socket, &snapshot).await.is_err() {
                        break;
                    }
                }
                Err(broadcast::error::RecvError::Lagged(skipped)) => {
                    tracing::debug!("websocket client lagged {skipped} snapshots");
                }
                Err(broadcast::error::RecvError::Closed) => break,
            },
            incoming = socket.recv() => match incoming {
                None | Some(Err(_)) | Some(Ok(Message::Close(_))) => break,
                _ => {}
            },
        }
    }
}

async fn send(socket: &mut WebSocket, snapshot: &Snapshot) -> Result<(), ()> {
    let message = StreamMessage {
        kind: "snapshot",
        schema: SCHEMA_VERSION,
        data: snapshot,
    };
    let text = serde_json::to_string(&message).map_err(|_| ())?;
    socket
        .send(Message::Text(text.into()))
        .await
        .map_err(|_| ())
}

async fn spa(State(state): State<ServerState>, uri: axum::http::Uri) -> Response {
    web::serve(state.web.clone(), uri).await
}

fn vcan_available() -> bool {
    std::path::Path::new("/sys/module/vcan").exists()
        || std::fs::read_to_string("/proc/modules")
            .is_ok_and(|modules| modules.lines().any(|line| line.starts_with("vcan ")))
}
