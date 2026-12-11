//! Downloading and verifying the pinned asset bundle.
//!
//! Every file is written to a `.part` sibling, checked against the size and
//! SHA-256 from [`super::manifest`], and only then renamed into place. A
//! partially downloaded bundle therefore never looks complete, and a policy
//! that changed upstream is rejected instead of being silently benchmarked.

use crate::{Error, Result};

use super::AssetLayout;
use super::manifest::ModelSelection;

#[cfg(feature = "fetch")]
use super::manifest::{self, PinnedFile};
#[cfg(feature = "fetch")]
use super::sha256_hex;
#[cfg(feature = "fetch")]
use std::io::Read;
#[cfg(feature = "fetch")]
use std::path::Path;

/// Outcome of one `assets fetch`.
#[derive(Debug, Clone, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct FetchReport {
    /// Files downloaded and verified in this run.
    pub downloaded: usize,
    /// Files already present and still matching their hash.
    pub skipped: usize,
    /// Bytes downloaded in this run.
    pub bytes: u64,
    /// Bundle directory that was populated.
    pub bundle: String,
}

impl FetchReport {
    pub fn summary(&self) -> String {
        format!(
            "{} downloaded ({} MiB), {} already up to date -> {}",
            self.downloaded,
            self.bytes / (1024 * 1024),
            self.skipped,
            self.bundle
        )
    }
}

/// Fetch the selected files of the pinned bundle.
pub fn fetch(
    layout: &AssetLayout,
    models: ModelSelection,
    motions: bool,
    force: bool,
) -> Result<FetchReport> {
    #[cfg(not(feature = "fetch"))]
    {
        let _ = (layout, models, motions, force);
        Err(Error::Asset(
            "this build has no network support; rebuild with the `fetch` feature".into(),
        ))
    }

    #[cfg(feature = "fetch")]
    {
        fetch_impl(layout, models, motions, force)
    }
}

#[cfg(feature = "fetch")]
fn fetch_impl(
    layout: &AssetLayout,
    models: ModelSelection,
    motions: bool,
    force: bool,
) -> Result<FetchReport> {
    let bundle = layout.bundle_dir();
    std::fs::create_dir_all(&bundle).map_err(|error| Error::io(&bundle, error))?;

    let mut report = FetchReport {
        bundle: bundle.display().to_string(),
        ..FetchReport::default()
    };

    for file in manifest::selection(models, motions) {
        let target = bundle.join(file.bundle_path);
        if !force && matches_existing(&target, file) {
            report.skipped += 1;
            continue;
        }

        let bytes = download(file)?;
        if bytes.len() as u64 != file.size {
            return Err(Error::Asset(format!(
                "{}: expected {} bytes, received {}",
                file.bundle_path,
                file.size,
                bytes.len()
            )));
        }
        let digest = sha256_hex(&bytes);
        if digest != file.sha256 {
            return Err(Error::Asset(format!(
                "{}: sha256 mismatch (pinned {}, received {digest}); the pinned commit may have \
                 been rewritten, re-pin the manifest",
                file.bundle_path, file.sha256
            )));
        }

        if let Some(parent) = target.parent() {
            std::fs::create_dir_all(parent).map_err(|error| Error::io(parent, error))?;
        }
        let temporary = target.with_extension("part");
        std::fs::write(&temporary, &bytes).map_err(|error| Error::io(&temporary, error))?;
        std::fs::rename(&temporary, &target).map_err(|error| Error::io(&target, error))?;

        report.downloaded += 1;
        report.bytes += bytes.len() as u64;
    }

    layout.write_metadata()?;
    Ok(report)
}

#[cfg(feature = "fetch")]
fn matches_existing(path: &Path, file: &PinnedFile) -> bool {
    match std::fs::metadata(path) {
        Ok(metadata) if metadata.len() == file.size => match std::fs::read(path) {
            Ok(bytes) => sha256_hex(&bytes) == file.sha256,
            Err(_) => false,
        },
        _ => false,
    }
}

#[cfg(feature = "fetch")]
fn download(file: &PinnedFile) -> Result<Vec<u8>> {
    let url = file.url();
    let response = ureq::get(&url)
        .call()
        .map_err(|error| Error::Asset(format!("GET {url}: {error}")))?;
    let mut bytes = Vec::with_capacity(file.size as usize);
    response
        .into_reader()
        .read_to_end(&mut bytes)
        .map_err(|error| Error::Asset(format!("GET {url}: {error}")))?;
    Ok(bytes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assets::manifest;

    #[test]
    fn report_summary_mentions_counts_and_target() {
        let report = FetchReport {
            downloaded: 2,
            skipped: 3,
            bytes: 5 * 1024 * 1024,
            bundle: "/tmp/bundle".to_string(),
        };
        let text = report.summary();
        assert!(text.contains("2 downloaded"));
        assert!(text.contains("5 MiB"));
        assert!(text.contains("3 already up to date"));
        assert!(text.contains("/tmp/bundle"));
    }

    #[test]
    fn selection_respects_the_model_flag() {
        let count = |models, motions| manifest::selection(models, motions).count();
        let all = count(ModelSelection::All, true);
        let default = count(ModelSelection::Default, false);
        let none = count(ModelSelection::None, false);
        assert!(all > default);
        assert!(default > none);
        // Without motions, no motion clips are selected.
        assert_eq!(count(ModelSelection::Default, true) - default, 5);
    }

    #[test]
    fn manifest_entries_are_unique_and_well_formed() {
        let mut seen = std::collections::HashSet::new();
        for file in manifest::FILES {
            assert!(
                seen.insert(file.bundle_path),
                "duplicate {}",
                file.bundle_path
            );
            assert_eq!(file.sha256.len(), 64, "{}", file.bundle_path);
            assert!(file.sha256.chars().all(|c| c.is_ascii_hexdigit()));
            assert!(file.size > 0, "{}", file.bundle_path);
            assert!(
                file.url().contains(manifest::INFERENCE_COMMIT)
                    || file.url().contains(manifest::DESCRIPTION_COMMIT)
            );
        }
    }
}
