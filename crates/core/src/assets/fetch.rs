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
        fetch_with(
            layout,
            manifest::selection(models, motions),
            force,
            download,
        )
    }
}

/// The body of [`fetch`], with the file list and the transfer injected so the
/// verification and the atomic rename can be tested without a network.
#[cfg(feature = "fetch")]
fn fetch_with<'a>(
    layout: &AssetLayout,
    files: impl IntoIterator<Item = &'a PinnedFile>,
    force: bool,
    transfer: impl Fn(&PinnedFile) -> Result<Vec<u8>>,
) -> Result<FetchReport> {
    let bundle = layout.bundle_dir();
    std::fs::create_dir_all(&bundle).map_err(|error| Error::io(&bundle, error))?;

    let mut report = FetchReport {
        bundle: bundle.display().to_string(),
        ..FetchReport::default()
    };

    for file in files {
        let target = bundle.join(file.bundle_path);
        if !force && matches_existing(&target, file) {
            report.skipped += 1;
            continue;
        }

        let bytes = transfer(file)?;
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

#[cfg(all(test, not(feature = "fetch")))]
mod without_network {
    use super::*;
    use crate::assets::manifest::ModelSelection;

    #[test]
    fn fetch_explains_that_this_build_cannot_download() {
        let layout = AssetLayout::at(std::env::temp_dir().join("robospace-no-fetch"));
        let error = fetch(&layout, ModelSelection::Default, false, false).unwrap_err();
        let text = error.to_string();
        assert!(text.contains("no network support"), "{text}");
        assert!(text.contains("`fetch` feature"), "{text}");
    }
}

#[cfg(all(test, feature = "fetch"))]
mod with_network {
    use super::*;
    use crate::assets::manifest::{AssetGroup, Repo};
    use crate::assets::tests_support::scratch;

    /// A synthetic pinned file: sha256 of `b"hello"`.
    static TINY: PinnedFile = PinnedFile {
        bundle_path: "models/tiny.bin",
        repo: Repo::Inference,
        repo_path: "models/tiny.bin",
        sha256: "2cf24dba5fb0a30e26e83b2ac5b9e29e1b161e5c1fa7425e73043362938b9824",
        size: 5,
        group: AssetGroup::Model,
    };

    fn transfer_ok(file: &PinnedFile) -> Result<Vec<u8>> {
        assert_eq!(file.bundle_path, TINY.bundle_path);
        Ok(b"hello".to_vec())
    }

    #[test]
    fn a_verified_file_is_renamed_into_place() {
        let root = scratch("fetch-ok");
        let layout = AssetLayout::at(&root);
        let report = fetch_with(&layout, [&TINY], false, transfer_ok).unwrap();

        assert_eq!(report.downloaded, 1);
        assert_eq!(report.skipped, 0);
        assert_eq!(report.bytes, 5);
        assert_eq!(report.bundle, layout.bundle_dir().display().to_string());

        let target = layout.bundle_dir().join(TINY.bundle_path);
        assert_eq!(std::fs::read(&target).unwrap(), b"hello");
        assert!(
            !target.with_extension("part").exists(),
            "the temporary file must be renamed away"
        );
        assert!(layout.bundle_dir().join("manifest.json").is_file());
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn a_matching_file_is_skipped_unless_forced() {
        let root = scratch("fetch-skip");
        let layout = AssetLayout::at(&root);
        fetch_with(&layout, [&TINY], false, transfer_ok).unwrap();

        let again = fetch_with(&layout, [&TINY], false, |_| {
            panic!("an up-to-date file must not be transferred again")
        })
        .unwrap();
        assert_eq!(again.downloaded, 0);
        assert_eq!(again.skipped, 1);
        assert_eq!(again.bytes, 0);

        let forced = fetch_with(&layout, [&TINY], true, transfer_ok).unwrap();
        assert_eq!(forced.downloaded, 1);
        assert_eq!(forced.skipped, 0);
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn a_stale_file_is_replaced() {
        let root = scratch("fetch-stale");
        let layout = AssetLayout::at(&root);
        let target = layout.bundle_dir().join(TINY.bundle_path);
        std::fs::create_dir_all(target.parent().unwrap()).unwrap();
        std::fs::write(&target, b"stale").unwrap();

        let report = fetch_with(&layout, [&TINY], false, transfer_ok).unwrap();
        assert_eq!(report.downloaded, 1);
        assert_eq!(std::fs::read(&target).unwrap(), b"hello");
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn a_wrong_length_is_rejected_before_writing() {
        let root = scratch("fetch-short");
        let layout = AssetLayout::at(&root);
        let error = fetch_with(&layout, [&TINY], false, |_| Ok(b"hi".to_vec())).unwrap_err();
        let text = error.to_string();
        assert!(text.contains("expected 5 bytes, received 2"), "{text}");
        assert!(!layout.bundle_dir().join(TINY.bundle_path).exists());
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn a_wrong_hash_is_rejected_before_writing() {
        let root = scratch("fetch-hash");
        let layout = AssetLayout::at(&root);
        let error = fetch_with(&layout, [&TINY], false, |_| Ok(b"world".to_vec())).unwrap_err();
        let text = error.to_string();
        assert!(text.contains("sha256 mismatch"), "{text}");
        assert!(text.contains(TINY.sha256), "{text}");
        assert!(!layout.bundle_dir().join(TINY.bundle_path).exists());
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn a_transfer_failure_is_propagated() {
        let root = scratch("fetch-error");
        let layout = AssetLayout::at(&root);
        let error = fetch_with(&layout, [&TINY], false, |_| {
            Err(Error::Asset("connection reset".into()))
        })
        .unwrap_err();
        assert!(error.to_string().contains("connection reset"), "{error}");
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn an_empty_selection_still_writes_the_metadata() {
        let root = scratch("fetch-empty");
        let layout = AssetLayout::at(&root);
        let report = fetch_with(&layout, [], false, |_| {
            panic!("nothing was selected, so nothing should be transferred")
        })
        .unwrap();
        assert_eq!(report.downloaded, 0);
        assert!(layout.bundle_dir().join("manifest.json").is_file());
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn a_failed_transfer_leaves_no_partial_bundle() {
        let root = scratch("fetch-partial");
        let layout = AssetLayout::at(&root);
        let error = fetch_with(&layout, [&TINY], false, |_| Ok(b"hell".to_vec())).unwrap_err();
        assert!(error.to_string().contains("expected 5 bytes"), "{error}");
        assert!(!layout.bundle_dir().join("manifest.json").exists());
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn existing_files_are_accepted_only_when_size_and_hash_match() {
        let root = scratch("fetch-existing");
        let layout = AssetLayout::at(&root);
        let target = layout.bundle_dir().join(TINY.bundle_path);
        std::fs::create_dir_all(target.parent().unwrap()).unwrap();

        std::fs::write(&target, b"hello").unwrap();
        assert!(matches_existing(&target, &TINY));

        std::fs::write(&target, b"hell").unwrap();
        assert!(!matches_existing(&target, &TINY));

        std::fs::write(&target, b"world").unwrap();
        assert!(!matches_existing(&target, &TINY));

        std::fs::remove_file(&target).unwrap();
        assert!(!matches_existing(&target, &TINY));
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn an_unwritable_bundle_root_is_reported() {
        let root = scratch("fetch-root-file");
        let file = root.join("not-a-directory");
        std::fs::write(&file, b"x").unwrap();
        let layout = AssetLayout::at(&file);

        let error = fetch_with(&layout, [], false, |_| panic!("nothing should transfer"))
            .expect_err("a file cannot contain the bundle directory");
        assert!(error.to_string().contains("io error at"), "{error}");
        std::fs::remove_dir_all(&root).ok();
    }
}
