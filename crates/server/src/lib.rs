//! HTTP/WebSocket server for robospace.
//!
//! One axum router serves the API and the embedded Vue SPA. The simulation runs
//! on its own thread ([`host::SimHost`]); this crate never steps the engine, it
//! only publishes snapshots and forwards commands.
//!
//! Routes:
//!
//! | method | path | purpose |
//! |---|---|---|
//! | GET | `/api/health` | readiness, asset state, policy source |
//! | GET | `/api/scene` | links, joints and mesh URLs |
//! | GET | `/api/terrain` | drawable ground for the current preset |
//! | GET | `/api/config` | the resolved `robospace.yaml` |
//! | GET | `/api/snapshot` | latest snapshot, for polling clients |
//! | GET | `/api/assets/{sha}/{name}` | pinned STL / height field |
//! | POST | `/api/command` | velocity, terrain, policy, scenario, faults |
//! | GET | `/api/stream` | 30 Hz snapshot stream |
//!
//! Authentication is off on loopback and mandatory everywhere else; see
//! [`auth::validate_listener`].

pub mod auth;
pub mod error;
pub mod host;
#[cfg(feature = "ros")]
pub mod ros;
pub mod routes;
pub mod terrain;
pub mod web;

pub use auth::Auth;
pub use error::ApiError;
pub use host::{EngineBuilder, HostOptions, RunRequest, SUPPORTED_FAULTS, SimHost};
#[cfg(feature = "ros")]
pub use ros::RosBridge;
pub use routes::{AssetIndex, ServerState, router};
pub use terrain::{TerrainBox, TerrainKind, TerrainScene};
pub use web::WebSource;

/// Serve `state` on an already bound listener until Ctrl-C.
pub async fn serve(listener: tokio::net::TcpListener, state: ServerState) -> std::io::Result<()> {
    axum::serve(listener, router(state))
        .with_graceful_shutdown(async {
            let _ = tokio::signal::ctrl_c().await;
        })
        .await
}
