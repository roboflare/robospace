use std::path::Path;

use thiserror::Error;

pub type Result<T> = std::result::Result<T, Error>;

#[derive(Debug, Error)]
pub enum Error {
    #[error("{0}")]
    Config(String),
    #[error("{0}")]
    Physics(String),
    #[error("{0}")]
    Spice(String),
    #[error("{0}")]
    Board(String),
    #[error("{path}: {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
}

impl Error {
    pub fn io(path: &Path, source: std::io::Error) -> Self {
        Self::Io {
            path: path.display().to_string(),
            source,
        }
    }
}

pub(crate) fn adapt_io(result: std::io::Result<()>, path: &Path) -> Result<()> {
    adapt_io_value(result, path)
}

pub(crate) fn adapt_io_value<T>(result: std::io::Result<T>, path: &Path) -> Result<T> {
    result.map_err(|error| Error::io(path, error))
}

#[cfg(any(test, feature = "mujoco"))]
pub(crate) fn adapt_display<T, E: std::fmt::Display>(
    result: std::result::Result<T, E>,
    context: &str,
) -> Result<T> {
    result.map_err(|error| Error::Physics(format!("{context}: {error}")))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn errors_include_the_message_and_the_path() {
        let io = Error::io(Path::new("deck.yaml"), std::io::Error::other("missing"));
        assert!(io.to_string().contains("deck.yaml"));
        assert!(Error::Config("cfg".into()).to_string().contains("cfg"));
        assert!(Error::Physics("phy".into()).to_string().contains("phy"));
        assert!(Error::Spice("spice".into()).to_string().contains("spice"));
        assert!(Error::Board("board".into()).to_string().contains("board"));
        assert!(adapt_io(Ok(()), Path::new("p")).is_ok());
        assert!(adapt_io(Err(std::io::Error::other("disk")), Path::new("p")).is_err());
        assert_eq!(adapt_io_value(Ok(7), Path::new("p")).unwrap(), 7);
        assert!(
            adapt_io_value(Err::<u8, _>(std::io::Error::other("disk")), Path::new("p")).is_err()
        );
        assert!(adapt_display(Ok::<_, &str>(1), "allocating MuJoCo data").is_ok());
        assert!(adapt_display::<(), &str>(Err("full"), "allocating MuJoCo data").is_err());
    }
}
