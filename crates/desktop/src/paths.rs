//! Locate the system YAML and the built web UI.
//!
//! A packaged app reads them from the Tauri resource directory. A `cargo run`
//! from the repo falls back to `configs/default.yaml` and `web/dist`, checking
//! the working directory first, the same way the CLI does.

use std::path::{Path, PathBuf};

pub fn resolve_config(resource_dir: Option<&Path>) -> PathBuf {
    if let Some(bundled) = resource_file(resource_dir, "configs/default.yaml") {
        if bundled.is_file() {
            return bundled;
        }
    }
    first_ready(
        "configs/default.yaml",
        repo_path("../../configs/default.yaml"),
        |path| path.is_file(),
    )
}

pub fn resolve_web(resource_dir: Option<&Path>) -> PathBuf {
    if let Some(bundled) = resource_file(resource_dir, "dist") {
        if bundled.join("index.html").is_file() {
            return bundled;
        }
    }
    first_ready("web/dist", repo_path("../../web/dist"), |path| {
        path.join("index.html").is_file()
    })
}

fn resource_file(resource_dir: Option<&Path>, relative: &str) -> Option<PathBuf> {
    resource_dir.map(|dir| dir.join(relative))
}

fn repo_path(relative: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(relative)
}

fn first_ready(local: &str, fallback: PathBuf, ready: impl Fn(&Path) -> bool) -> PathBuf {
    let local = PathBuf::from(local);
    if ready(&local) {
        local
    } else {
        fallback
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    fn temp(name: &str) -> PathBuf {
        let path = std::env::temp_dir().join(format!(
            "robospace-desktop-{name}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .expect("clock")
                .as_nanos()
        ));
        fs::create_dir_all(&path).expect("temp");
        path
    }

    #[test]
    fn bundled_config_and_web_win() {
        let root = temp("bundled");
        let config = root.join("configs/default.yaml");
        fs::create_dir_all(config.parent().expect("parent")).expect("configs");
        fs::write(&config, b"system: bundled\n").expect("config");
        let dist = root.join("dist");
        fs::create_dir_all(&dist).expect("dist");
        fs::write(dist.join("index.html"), b"<html></html>").expect("index");

        assert_eq!(resolve_config(Some(&root)), config);
        assert_eq!(resolve_web(Some(&root)), dist);
    }

    #[test]
    fn missing_bundle_falls_back_to_the_repo() {
        let root = temp("empty");
        let config = resolve_config(Some(&root));
        assert!(config.is_file(), "{}", config.display());
        assert!(
            config.ends_with("configs/default.yaml"),
            "{}",
            config.display()
        );

        let web = resolve_web(Some(&root));
        assert!(web.ends_with("web/dist"), "{}", web.display());
        assert_eq!(resolve_config(None), config);
        assert_eq!(resolve_web(None), web);
    }
}
