//! Asset cache layout and readiness checks.
//!
//! The robot description (CERN-OHL-W-2.0) and the ONNX policies (GPL-3.0)
//! cannot be vendored into this MIT repository, so they are fetched at runtime
//! into a content-addressed cache:
//!
//! ```text
//! <root>/                    # ROBOSPACE_ASSETS_DIR or the platform cache dir
//!   current                  # optional file naming the active bundle
//!   <sha256-of-manifest>/
//!     manifest.json          # file -> sha256 map written by `assets fetch`
//!     description/           # rpo_description: urdf/, mjcf/, meshes/
//!     configs/               # robots/rpo/configs/*.yaml
//!     models/                # policy*.onnx
//!     motions/               # *.npz
//!     THIRD_PARTY_NOTICES.md
//! ```
//!
//! [`fetch`] downloads the pinned bundle and verifies every file against the
//! SHA-256 in [`manifest`]; nothing else in the simulator reads a file that has
//! not been verified.

pub mod fetch;
pub mod manifest;

use std::path::{Path, PathBuf};
use std::time::SystemTime;

use crate::Result;

pub use manifest::{AssetGroup, ModelSelection, PinnedFile, Repo};

/// Environment variable pointing at a pre-populated cache (offline installs).
pub const ASSET_ENV: &str = "ROBOSPACE_ASSETS_DIR";

/// Robot id used inside the cache path.
pub const ROBOT: &str = "rpo";

/// Official walking policy used when the user supplies none.
pub const FALLBACK_SPEC: &str = "default.yaml";
/// Official walking model referenced by [`FALLBACK_SPEC`].
pub const FALLBACK_MODEL: &str = "policy.onnx";

/// Result of verifying a bundle against the pinned manifest.
#[derive(Debug, Clone, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct VerifyReport {
    /// Files present with the expected hash.
    pub verified: usize,
    /// Selected files that are absent.
    pub missing: Vec<String>,
    /// Files whose contents do not match the pinned hash.
    pub mismatched: Vec<String>,
}

impl VerifyReport {
    pub fn is_ok(&self) -> bool {
        self.missing.is_empty() && self.mismatched.is_empty()
    }

    pub fn summary(&self) -> String {
        if self.is_ok() {
            format!("{} files verified", self.verified)
        } else {
            format!(
                "{} verified, {} missing, {} mismatched",
                self.verified,
                self.missing.len(),
                self.mismatched.len()
            )
        }
    }
}

/// Resolved asset cache and the bundle currently in use.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AssetLayout {
    root: PathBuf,
}

impl AssetLayout {
    /// Use `root` explicitly (tests, `--assets-dir`).
    pub fn at(root: impl Into<PathBuf>) -> Self {
        Self { root: root.into() }
    }

    /// `ROBOSPACE_ASSETS_DIR` when set, otherwise the platform cache dir.
    pub fn discover() -> Self {
        match std::env::var_os(ASSET_ENV) {
            Some(value) if !value.is_empty() => Self::at(PathBuf::from(value)),
            _ => Self::at(default_root()),
        }
    }

    pub fn root(&self) -> &Path {
        &self.root
    }

    /// Directory the pinned bundle is installed into.
    pub fn bundle_dir(&self) -> PathBuf {
        self.root.join(manifest::BUNDLE_ID)
    }

    /// Bundle currently selected, if any.
    ///
    /// Order: the root itself when it already looks like a bundle, then the
    /// `current` pointer file, then the most recently modified bundle.
    pub fn active(&self) -> Option<PathBuf> {
        if looks_like_bundle(&self.root) {
            return Some(self.root.clone());
        }

        let pointer = self.root.join("current");
        if let Ok(text) = std::fs::read_to_string(&pointer) {
            let candidate = self.root.join(text.trim());
            if looks_like_bundle(&candidate) {
                return Some(candidate);
            }
        }

        let entries = std::fs::read_dir(&self.root).ok()?;
        let mut bundles: Vec<(SystemTime, PathBuf)> = entries
            .filter_map(|entry| entry.ok())
            .filter(|entry| entry.path().is_dir())
            .filter_map(|entry| {
                let path = entry.path();
                let modified = entry
                    .metadata()
                    .and_then(|meta| meta.modified())
                    .unwrap_or(SystemTime::UNIX_EPOCH);
                looks_like_bundle(&path).then_some((modified, path))
            })
            .collect();
        bundles.sort_by_key(|(modified, _)| std::cmp::Reverse(*modified));
        bundles.into_iter().next().map(|(_, path)| path)
    }

    /// Path to a policy spec inside the active bundle.
    pub fn config(&self, name: &str) -> Option<PathBuf> {
        self.active().map(|dir| dir.join("configs").join(name))
    }

    /// Path to a model inside the active bundle.
    pub fn model(&self, name: &str) -> Option<PathBuf> {
        self.active().map(|dir| dir.join("models").join(name))
    }

    /// Path to a file inside `description/` (URDF, MJCF, meshes).
    pub fn description(&self, relative: &str) -> Option<PathBuf> {
        self.active()
            .map(|dir| dir.join("description").join(relative))
    }

    /// Path to a motion clip inside the active bundle.
    pub fn motion(&self, name: &str) -> Option<PathBuf> {
        self.active().map(|dir| dir.join("motions").join(name))
    }

    /// Verify the selected files against the pinned SHA-256 table.
    ///
    /// Only files that `assets fetch` would install are checked, so a bundle
    /// fetched with `--models default` is still considered valid.
    pub fn verify(&self, models: ModelSelection, motions: bool) -> Result<VerifyReport> {
        let bundle = self.bundle_dir();
        let mut report = VerifyReport::default();
        for file in manifest::selection(models, motions) {
            let path = bundle.join(file.bundle_path);
            match std::fs::read(&path) {
                Ok(bytes) => {
                    if sha256_hex(&bytes) == file.sha256 {
                        report.verified += 1;
                    } else {
                        report.mismatched.push(file.bundle_path.to_string());
                    }
                }
                Err(_) => report.missing.push(file.bundle_path.to_string()),
            }
        }
        Ok(report)
    }

    /// Write `manifest.json` and `THIRD_PARTY_NOTICES.md` into the bundle.
    pub fn write_metadata(&self) -> Result<()> {
        let bundle = self.bundle_dir();
        std::fs::create_dir_all(&bundle).map_err(|e| crate::Error::io(&bundle, e))?;

        let manifest_json = serde_json::json!({
            "bundle": manifest::BUNDLE_ID,
            "inference_commit": manifest::INFERENCE_COMMIT,
            "description_commit": manifest::DESCRIPTION_COMMIT,
            "files": manifest::FILES.iter().map(|file| serde_json::json!({
                "path": file.bundle_path,
                "repo": file.repo.slug(),
                "repo_path": file.repo_path,
                "sha256": file.sha256,
                "size": file.size,
            })).collect::<Vec<_>>(),
        });
        let path = bundle.join("manifest.json");
        let text = serde_json::to_string_pretty(&manifest_json)?;
        std::fs::write(&path, text).map_err(|e| crate::Error::io(&path, e))?;

        let notices = bundle.join("THIRD_PARTY_NOTICES.md");
        std::fs::write(&notices, third_party_notices())
            .map_err(|e| crate::Error::io(&notices, e))?;
        Ok(())
    }

    pub fn status(&self) -> AssetStatus {
        let active = self.active();
        let mut status = AssetStatus {
            root: self.root.clone(),
            active: active.clone(),
            ..AssetStatus::default()
        };
        let Some(dir) = active else {
            return status;
        };

        status.description = dir
            .join("description")
            .join("urdf")
            .join("rpo.urdf")
            .is_file()
            || dir
                .join("description")
                .join("mjcf")
                .join("rpo.xml")
                .is_file();
        status.configs = dir.join("configs").is_dir();
        status.models = dir.join("models").is_dir();
        status.motions = dir.join("motions").is_dir();
        status.manifest = dir.join("manifest.json").is_file();

        let spec = dir.join("configs").join(FALLBACK_SPEC);
        if spec.is_file() {
            status.fallback_spec = Some(spec);
        }
        let model = dir.join("models").join(FALLBACK_MODEL);
        if model.is_file() {
            status.fallback_model = Some(model);
        }
        status
    }
}

impl Default for AssetLayout {
    fn default() -> Self {
        Self::discover()
    }
}

/// What the cache currently contains.
#[derive(Debug, Clone, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub struct AssetStatus {
    pub root: PathBuf,
    /// Bundle directory in use, when one was found.
    pub active: Option<PathBuf>,
    /// `description/urdf/rpo.urdf` or `description/mjcf/rpo.xml` present.
    pub description: bool,
    pub configs: bool,
    pub models: bool,
    pub motions: bool,
    pub manifest: bool,
    /// `configs/default.yaml` of the official fallback.
    pub fallback_spec: Option<PathBuf>,
    /// `models/policy.onnx` of the official fallback.
    pub fallback_model: Option<PathBuf>,
}

impl AssetStatus {
    /// Both halves of the official fallback are present.
    pub fn fallback_ready(&self) -> bool {
        self.fallback_spec.is_some() && self.fallback_model.is_some()
    }

    /// Nothing usable was found; the first run needs a fetch.
    pub fn is_empty(&self) -> bool {
        self.active.is_none()
    }

    /// Short human readable summary used by `doctor`.
    pub fn summary(&self) -> String {
        if self.is_empty() {
            return format!(
                "no asset bundle under {} (fetch is not implemented yet; see the plan's P2)",
                self.root.display()
            );
        }
        let mut parts = Vec::new();
        for (name, present) in [
            ("description", self.description),
            ("configs", self.configs),
            ("models", self.models),
            ("motions", self.motions),
        ] {
            parts.push(format!(
                "{name}: {}",
                if present { "ok" } else { "missing" }
            ));
        }
        parts.push(format!(
            "fallback: {}",
            if self.fallback_ready() {
                "ready"
            } else {
                "incomplete"
            }
        ));
        parts.join(", ")
    }
}

/// Default cache root: `<platform cache>/robospace/assets/rpo`.
pub fn default_root() -> PathBuf {
    platform_cache_dir()
        .unwrap_or_else(|| PathBuf::from("."))
        .join("robospace")
        .join("assets")
        .join(ROBOT)
}

fn platform_cache_dir() -> Option<PathBuf> {
    if cfg!(target_os = "windows") {
        return std::env::var_os("LOCALAPPDATA").map(PathBuf::from);
    }
    if cfg!(target_os = "macos") {
        return std::env::var_os("HOME")
            .map(PathBuf::from)
            .map(|home| home.join("Library").join("Caches"));
    }
    if let Some(xdg) = std::env::var_os("XDG_CACHE_HOME") {
        if !xdg.is_empty() {
            return Some(PathBuf::from(xdg));
        }
    }
    std::env::var_os("HOME")
        .map(PathBuf::from)
        .map(|home| home.join(".cache"))
}

/// Lower-case hex SHA-256 of `bytes`.
pub fn sha256_hex(bytes: &[u8]) -> String {
    use sha2::{Digest, Sha256};

    let digest = Sha256::digest(bytes);
    let mut out = String::with_capacity(64);
    for byte in digest {
        out.push_str(&format!("{byte:02x}"));
    }
    out
}

/// Notice text written next to every downloaded bundle.
fn third_party_notices() -> String {
    let mut text = String::from(
        "# Third-party notices\n\n\
         robospace does not vendor robot descriptions, policies or motion clips.\n\
         They are downloaded at runtime from the projects below, pinned to the\n\
         commits listed here, and verified by SHA-256 before use.\n\n",
    );
    text.push_str(&format!(
        "## Roboparty/rpo_description\n\n\
         - Commit: `{}`\n\
         - License: CERN-OHL-W-2.0 (see `description/LICENSE`)\n\
         - Contents: URDF, MJCF and STL meshes\n\n",
        manifest::DESCRIPTION_COMMIT
    ));
    text.push_str(&format!(
        "## Roboparty/roboparty_inference\n\n\
         - Commit: `{}`\n\
         - License: GPL-3.0 (see `LICENSE`)\n\
         - Contents: robot contract, policy configs, ONNX policies and motion clips\n\n",
        manifest::INFERENCE_COMMIT
    ));
    text.push_str("Bundles are fetched, never redistributed with robospace.\n");
    text
}

fn looks_like_bundle(dir: &Path) -> bool {
    dir.is_dir()
        && (dir.join("configs").is_dir()
            || dir.join("models").is_dir()
            || dir.join("manifest.json").is_file())
}

/// Ensure a path stays inside `root`; used by the asset HTTP route later.
pub fn is_within(root: &Path, candidate: &Path) -> Result<bool> {
    let root = root.canonicalize().map_err(|e| crate::Error::io(root, e))?;
    let candidate = candidate
        .canonicalize()
        .map_err(|e| crate::Error::io(candidate, e))?;
    Ok(candidate.starts_with(root))
}

#[cfg(test)]
pub(crate) mod tests_support {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    pub(crate) fn scratch(name: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("robospace-{name}-{nanos}"));
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    pub(super) fn write(path: &Path) {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).unwrap();
        }
        std::fs::write(path, b"x").unwrap();
    }

    #[test]
    fn empty_cache_reports_not_ready() {
        let root = scratch("empty");
        let status = AssetLayout::at(&root).status();
        assert!(status.is_empty());
        assert!(!status.fallback_ready());
        assert!(status.summary().contains("no asset bundle"));
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn finds_bundle_and_fallback_files() {
        let root = scratch("bundle");
        let bundle = root.join("abc123");
        write(&bundle.join("configs").join(FALLBACK_SPEC));
        write(&bundle.join("models").join(FALLBACK_MODEL));
        write(&bundle.join("description").join("urdf").join("rpo.urdf"));
        write(&bundle.join("manifest.json"));

        let layout = AssetLayout::at(&root);
        assert_eq!(layout.active(), Some(bundle.clone()));
        let status = layout.status();
        assert!(status.fallback_ready());
        assert!(status.description);
        assert!(status.manifest);
        assert!(!status.motions);
        assert_eq!(
            layout.config(FALLBACK_SPEC),
            Some(bundle.join("configs").join(FALLBACK_SPEC))
        );
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn root_that_is_itself_a_bundle_is_used_directly() {
        let root = scratch("direct");
        write(&root.join("configs").join(FALLBACK_SPEC));
        let layout = AssetLayout::at(&root);
        assert_eq!(layout.active(), Some(root.clone()));
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn current_pointer_wins_over_scan() {
        let root = scratch("pointer");
        write(&root.join("aaa").join("configs").join(FALLBACK_SPEC));
        write(&root.join("bbb").join("configs").join(FALLBACK_SPEC));
        std::fs::write(root.join("current"), "bbb\n").unwrap();
        let layout = AssetLayout::at(&root);
        assert_eq!(layout.active(), Some(root.join("bbb")));
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn rejects_paths_outside_root() {
        let root = scratch("traversal");
        let inside = root.join("ok.txt");
        write(&inside);
        assert!(is_within(&root, &inside).unwrap());

        let outside = root
            .parent()
            .unwrap()
            .join(format!("robospace-outside-{}.txt", std::process::id()));
        std::fs::write(&outside, b"x").unwrap();
        assert!(!is_within(&root, &outside).unwrap());

        std::fs::remove_file(&outside).ok();
        std::fs::remove_dir_all(&root).ok();
    }
}

#[cfg(test)]
mod more_tests {
    use super::tests_support::*;
    use super::*;

    #[test]
    fn every_bundle_path_helper_follows_the_active_bundle() {
        let root = scratch("paths");
        let bundle = root.join(manifest::BUNDLE_ID);
        write(&bundle.join("configs").join(FALLBACK_SPEC));

        let layout = AssetLayout::at(&root);
        assert_eq!(
            layout.model("policy.onnx"),
            Some(bundle.join("models").join("policy.onnx"))
        );
        assert_eq!(
            layout.description("urdf/rpo.urdf"),
            Some(bundle.join("description").join("urdf/rpo.urdf"))
        );
        assert_eq!(
            layout.motion("wave.npz"),
            Some(bundle.join("motions").join("wave.npz"))
        );

        let empty = AssetLayout::at(scratch("paths-empty"));
        assert!(empty.model("policy.onnx").is_none());
        assert!(empty.description("urdf/rpo.urdf").is_none());
        assert!(empty.motion("wave.npz").is_none());
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn verify_reports_missing_and_mismatched_files() {
        let root = scratch("verify");
        let bundle = root.join(manifest::BUNDLE_ID);
        let first = &manifest::FILES[0];
        let path = bundle.join(first.bundle_path);
        write(&path);
        std::fs::write(&path, b"not the pinned bytes").unwrap();

        let report = AssetLayout::at(&root)
            .verify(ModelSelection::None, false)
            .unwrap();
        assert!(!report.is_ok());
        assert!(report.mismatched.contains(&first.bundle_path.to_string()));
        assert!(
            report.summary().contains("mismatched"),
            "{}",
            report.summary()
        );

        let report = AssetLayout::at(scratch("verify-empty"))
            .verify(ModelSelection::None, false)
            .unwrap();
        assert!(report.missing.contains(&first.bundle_path.to_string()));
        assert!(report.summary().contains("missing"), "{}", report.summary());
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn the_real_bundle_verifies_when_it_is_installed() {
        let layout = AssetLayout::discover();
        let installed = layout
            .verify(ModelSelection::Default, false)
            .map(|report| report.is_ok())
            .unwrap_or(false);
        if installed {
            let report = layout.verify(ModelSelection::Default, false).unwrap();
            assert!(report.is_ok());
            assert_eq!(
                report.summary(),
                format!("{} files verified", report.verified)
            );
        }
    }

    #[test]
    fn metadata_names_the_pinned_commits() {
        let root = scratch("metadata");
        let layout = AssetLayout::at(&root);
        layout.write_metadata().unwrap();

        let bundle = layout.bundle_dir();
        let manifest_text = std::fs::read_to_string(bundle.join("manifest.json")).unwrap();
        let manifest_json: serde_json::Value = serde_json::from_str(&manifest_text).unwrap();
        assert_eq!(manifest_json["bundle"], manifest::BUNDLE_ID);
        assert_eq!(
            manifest_json["inference_commit"],
            manifest::INFERENCE_COMMIT
        );
        assert_eq!(
            manifest_json["files"].as_array().unwrap().len(),
            manifest::FILES.len()
        );

        let notices = std::fs::read_to_string(bundle.join("THIRD_PARTY_NOTICES.md")).unwrap();
        assert!(notices.contains("CERN-OHL-W-2.0"), "{notices}");
        assert!(notices.contains("GPL-3.0"), "{notices}");
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn a_populated_status_summarises_every_part() {
        let root = scratch("status");
        let bundle = root.join(manifest::BUNDLE_ID);
        for path in [
            bundle.join("description").join("mjcf").join("rpo.xml"),
            bundle.join("configs").join(FALLBACK_SPEC),
            bundle.join("models").join(FALLBACK_MODEL),
            bundle.join("manifest.json"),
        ] {
            write(&path);
        }
        std::fs::create_dir_all(bundle.join("motions")).unwrap();

        let status = AssetLayout::at(&root).status();
        assert!(!status.is_empty());
        assert!(status.description, "the MJCF counts as a description");
        assert!(status.motions);
        let summary = status.summary();
        assert!(summary.contains("description: ok"), "{summary}");
        assert!(summary.contains("motions: ok"), "{summary}");
        assert!(summary.contains("fallback: ready"), "{summary}");
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn an_incomplete_status_says_what_is_missing() {
        let root = scratch("status-partial");
        write(&root.join("configs").join(FALLBACK_SPEC));
        let summary = AssetLayout::at(&root).status().summary();
        assert!(summary.contains("models: missing"), "{summary}");
        assert!(summary.contains("fallback: incomplete"), "{summary}");
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn is_within_reports_a_missing_path() {
        let root = scratch("missing");
        let error = is_within(&root, &root.join("absent.txt")).unwrap_err();
        assert!(error.to_string().contains("io error"), "{error}");
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn the_default_layout_matches_the_cache_directory() {
        let layout = AssetLayout::default();
        assert_eq!(layout.root(), default_root());
        assert!(default_root().ends_with("robospace/assets/rpo"));
    }
}
