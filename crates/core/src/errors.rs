use std::path::PathBuf;

/// Errors surfaced by the simulation core.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("configuration error: {0}")]
    Config(String),

    #[error("asset error: {0}")]
    Asset(String),

    #[error("board error: {0}")]
    Board(String),

    #[error("device error: {0}")]
    Device(String),

    #[error("bus error: {0}")]
    Bus(String),

    #[error("physics error: {0}")]
    Physics(String),

    #[error("policy error: {0}")]
    Policy(String),

    #[error("scenario error: {0}")]
    Scenario(String),

    #[error("ros error: {0}")]
    Ros(String),

    #[error("io error at {path}: {source}")]
    Io {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },

    #[error("yaml error: {0}")]
    Yaml(#[from] serde_yaml_ng::Error),

    #[error("json error: {0}")]
    Json(#[from] serde_json::Error),
}

impl Error {
    pub fn io(path: impl Into<PathBuf>, source: std::io::Error) -> Self {
        Self::Io {
            path: path.into(),
            source,
        }
    }
}

pub type Result<T> = std::result::Result<T, Error>;
