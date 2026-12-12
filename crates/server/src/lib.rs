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

#[cfg(test)]
mod tests {
    use std::sync::Arc;
    use std::time::{Duration, Instant};

    use robospace_core::assets::{AssetLayout, ModelSelection};
    use robospace_core::sim::{self, Engine, EngineConfig, RobotModel};
    use robospace_core::{AppConfig, PdController, PolicySpec, RobotConfig, Terrain};
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio::net::{TcpListener, TcpStream};

    use super::*;

    /// The server test only needs a live host to answer `/api/health`; no
    /// command is sent, so the builder is never asked to rebuild the engine.
    struct UnusedBuilder;

    impl EngineBuilder for UnusedBuilder {
        fn build(&mut self, _: &RunRequest) -> Result<Engine, String> {
            Err("the serve test does not rebuild the engine".into())
        }
    }

    #[tokio::test]
    async fn serve_answers_http_requests_on_a_bound_listener() {
        let layout = AssetLayout::discover();
        let installed = layout
            .verify(ModelSelection::Default, false)
            .map(|report| report.is_ok())
            .unwrap_or(false);
        if !installed {
            eprintln!(
                "skipping serve test: no verified bundle under {}; \
                 run `robospace assets fetch rpo` first",
                layout.root().display()
            );
            return;
        }

        let bundle = layout.bundle_dir();
        let robot_config = RobotConfig::load(bundle.join("robot.yaml")).expect("robot.yaml");
        let robot = RobotModel::load(&bundle.join("description/urdf/rpo.urdf"), &robot_config)
            .expect("rpo.urdf");
        let spec = PolicySpec::load(bundle.join("configs/default.yaml")).expect("spec");
        let controller = PdController::from_spec(&spec, &robot).expect("PD gains");
        let terrain = sim::terrain::resolve(&layout, Terrain::Flat, None, None).expect("terrain");
        let engine = Engine::new(
            robot.clone(),
            controller,
            terrain,
            EngineConfig {
                realtime_factor: 0.0,
                ..EngineConfig::default()
            },
        )
        .expect("kinematic engine");
        let host = Arc::new(SimHost::spawn(
            engine,
            Box::new(UnusedBuilder),
            RunRequest::new("stand"),
            HostOptions::default(),
        ));
        let state = ServerState {
            host,
            scene: Arc::new(robot.scene.clone()),
            terrains: Arc::new(Vec::new()),
            config: Arc::new(AppConfig::default()),
            assets: Arc::new(AssetIndex::new()),
            layout: Arc::new(layout.clone()),
            asset_status: Arc::new(layout.status()),
            auth: Auth::new(None),
            web: Arc::new(WebSource::Embedded),
            backend: Arc::from("kinematic"),
            started: Instant::now(),
        };

        let listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("bind loopback");
        let address = listener.local_addr().expect("local address");
        let server = tokio::spawn(serve(listener, state));

        let mut stream = TcpStream::connect(address).await.expect("connect");
        stream
            .write_all(b"GET /api/health HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
            .await
            .expect("write request");
        let mut response = String::new();
        tokio::time::timeout(Duration::from_secs(5), stream.read_to_string(&mut response))
            .await
            .expect("health response within five seconds")
            .expect("read response");

        server.abort();

        assert!(
            response.starts_with("HTTP/1.1 200 OK"),
            "unexpected status line: {response}"
        );
        assert!(
            response.contains("\"ok\":true"),
            "health payload missing `ok`: {response}"
        );
    }
}
