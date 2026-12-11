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
}
