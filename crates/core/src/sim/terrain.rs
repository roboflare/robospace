//! Terrain presets resolved against the pinned description.

use std::path::PathBuf;

use crate::assets::{self, AssetLayout, sha256_hex};
use crate::protocol::Terrain;
use crate::{Error, Result};

/// A terrain preset that has been checked against the asset bundle.
#[derive(Debug, Clone, PartialEq)]
pub struct TerrainSpec {
    pub terrain: Terrain,
    /// Bundle-relative MJCF path.
    pub bundle_path: String,
    /// Absolute path on disk.
    pub path: PathBuf,
    /// Coulomb friction override.
    pub friction: Option<f32>,
    /// Ground slope in degrees, positive nose-up.
    pub slope_deg: Option<f32>,
}

/// Resolve a terrain preset and verify its MJCF against the pinned hash.
pub fn resolve(
    layout: &AssetLayout,
    terrain: Terrain,
    friction: Option<f32>,
    slope_deg: Option<f32>,
) -> Result<TerrainSpec> {
    validate_options(friction, slope_deg)?;

    let bundle_path = format!("description/mjcf/{}", terrain.mjcf());
    let entry = assets::manifest::file(&bundle_path).ok_or_else(|| {
        Error::Asset(format!(
            "terrain `{terrain}` is not part of the pinned bundle"
        ))
    })?;
    let path = layout.bundle_dir().join(&bundle_path);
    let bytes = std::fs::read(&path).map_err(|error| Error::io(&path, error))?;
    if sha256_hex(&bytes) != entry.sha256 {
        return Err(Error::Asset(format!(
            "{} does not match the pinned sha256; re-run `robospace assets fetch rpo --force`",
            path.display()
        )));
    }

    Ok(TerrainSpec {
        terrain,
        bundle_path,
        path,
        friction,
        slope_deg,
    })
}

/// Check the physical overrides before they reach the physics backend.
pub fn validate_options(friction: Option<f32>, slope_deg: Option<f32>) -> Result<()> {
    if let Some(friction) = friction {
        if !friction.is_finite() || friction <= 0.0 {
            return Err(Error::Scenario(
                "friction must be finite and positive".into(),
            ));
        }
    }
    if let Some(slope) = slope_deg {
        if !slope.is_finite() || !(-45.0..=45.0).contains(&slope) {
            return Err(Error::Scenario(
                "slope must be within -45..45 degrees".into(),
            ));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accepts_reasonable_overrides() {
        validate_options(None, None).unwrap();
        validate_options(Some(0.8), Some(-10.0)).unwrap();
    }

    #[test]
    fn rejects_bad_overrides() {
        assert!(validate_options(Some(0.0), None).is_err());
        assert!(validate_options(Some(f32::NAN), None).is_err());
        assert!(validate_options(None, Some(60.0)).is_err());
        assert!(validate_options(None, Some(f32::INFINITY)).is_err());
    }

    #[test]
    fn maps_presets_to_mjcf_files() {
        assert_eq!(Terrain::Flat.mjcf(), "rpo.xml");
        assert_eq!(Terrain::Rough.mjcf(), "rpo_terrain.xml");
        assert_eq!(Terrain::Stairs.mjcf(), "rpo_stairs.xml");
    }

    fn bundle_with(terrain: Terrain, bytes: &[u8]) -> AssetLayout {
        let root = crate::assets::tests_support::scratch("terrain");
        let path = root
            .join(assets::manifest::BUNDLE_ID)
            .join("description/mjcf")
            .join(terrain.mjcf());
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, bytes).unwrap();
        AssetLayout::at(root)
    }

    #[test]
    fn resolve_checks_the_pinned_hash() {
        let layout = bundle_with(Terrain::Rough, b"not the pinned bytes");
        let error = resolve(&layout, Terrain::Rough, None, None).unwrap_err();
        let text = error.to_string();
        assert!(text.contains("does not match the pinned sha256"), "{text}");
        assert!(text.contains("assets fetch"), "{text}");
        std::fs::remove_dir_all(layout.root()).ok();
    }

    #[test]
    fn resolve_reports_a_missing_file() {
        let root = crate::assets::tests_support::scratch("terrain-missing");
        let error = resolve(&AssetLayout::at(&root), Terrain::Flat, None, None).unwrap_err();
        assert!(error.to_string().contains("io error"), "{error}");
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn resolve_rejects_bad_overrides_before_touching_the_bundle() {
        let root = crate::assets::tests_support::scratch("terrain-override");
        let error = resolve(&AssetLayout::at(&root), Terrain::Flat, Some(-1.0), None).unwrap_err();
        assert!(error.to_string().contains("friction"), "{error}");
        assert!(!root.join("description").exists());
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn resolve_accepts_the_pinned_bundle_when_it_is_installed() {
        let layout = AssetLayout::discover();
        for terrain in Terrain::ALL {
            let path = layout
                .bundle_dir()
                .join(format!("description/mjcf/{}", terrain.mjcf()));
            if !path.is_file() {
                eprintln!(
                    "skipping resolve_accepts_the_pinned_bundle_when_it_is_installed: \
                     {} is not installed",
                    path.display()
                );
                return;
            }
            let spec = resolve(&layout, terrain, Some(0.9), Some(2.0)).unwrap();
            assert_eq!(spec.terrain, terrain);
            assert_eq!(spec.path, path);
            assert_eq!(spec.friction, Some(0.9));
            assert_eq!(spec.slope_deg, Some(2.0));
            assert!(spec.bundle_path.starts_with("description/mjcf/"));
        }
    }
}
