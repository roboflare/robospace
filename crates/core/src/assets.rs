//! Pinned `rpo_description` files. Meshes stay out of the repository.

use std::fs::{self, File};
use std::io::Write;
use std::path::PathBuf;

use sha2::{Digest, Sha256};

use crate::error::{Error, Result};

pub const DESCRIPTION_COMMIT: &str = "9634c8b357255fac0e9f9ba5f0486ccb04cc7019";
pub const DESCRIPTION_REPO: &str = "Roboparty/rpo_description";

struct Pin {
    path: &'static str,
    sha256: &'static str,
}

const FILES: &[Pin] = &[
    Pin {
        path: "LICENSE",
        sha256: "c1432111d0aeefc9d1ced8105d2d4ed07d5dcb1fd43abb5d4616c4f9ef96e08f",
    },
    Pin {
        path: "README.md",
        sha256: "e73a38a2dccbe9ccdda926cd83acf83b69d0421d7b1398f19572baf4b8d70119",
    },
    Pin {
        path: "meshes/base_link.STL",
        sha256: "cc5f70d409f54e134654f22328861765151edd7938d5c7ed37055f94d30cd7e4",
    },
    Pin {
        path: "meshes/left_ankle_pitch_link.STL",
        sha256: "d27fa7d24ca84b1e77f78ba5bd51641873765be1c5f312388c8261300206c581",
    },
    Pin {
        path: "meshes/left_ankle_roll_link.STL",
        sha256: "eeab108db067b4a011cf0840883bb4a42c2c4ec5e44ba9ec1fcfc3236bfe8369",
    },
    Pin {
        path: "meshes/left_arm_pitch_link.STL",
        sha256: "dc50e2485bfba1badcb5982df4de4eef522334b3d75f96251e0e2442a1552365",
    },
    Pin {
        path: "meshes/left_arm_roll_link.STL",
        sha256: "1ad23c026e600e585ca0cdd2ad321b182145e00878611ae51b7abfb599eefc36",
    },
    Pin {
        path: "meshes/left_arm_yaw_link.STL",
        sha256: "c63d60e71f2ea97b81a1791877e7ac41062775126f00bef0cd288829fe75f8d0",
    },
    Pin {
        path: "meshes/left_elbow_pitch_link.STL",
        sha256: "9802c158f64c830183aef2b13a9ebbb7885b206ee3c6f7221b91954087482c53",
    },
    Pin {
        path: "meshes/left_elbow_yaw_link.STL",
        sha256: "e966e368c0ba1f8c6045e83adc65125810ce643fbe0c19471f7c9ea1f883f234",
    },
    Pin {
        path: "meshes/left_knee_link.STL",
        sha256: "5d336bad6ae8c6ddd1796e50022beadce2752c6583ed2fddd677ba30045364c9",
    },
    Pin {
        path: "meshes/left_thigh_pitch_link.STL",
        sha256: "e4a4f3c36fa56f6fbc0795bbfa3cbba3aa0ea90cdc88eb2289fd705dc3cfc3a1",
    },
    Pin {
        path: "meshes/left_thigh_roll_link.STL",
        sha256: "a6cca26d25cd9366e7867e9f345ccae4a7e116419c1600421495510d15ff5b69",
    },
    Pin {
        path: "meshes/left_thigh_yaw_link.STL",
        sha256: "e34b246a220b3ecf7c3f368516babe9aeca72834afde04cec2d852110d1d2035",
    },
    Pin {
        path: "meshes/right_ankle_pitch_link.STL",
        sha256: "eb810162d459db1d37875f975be0571e6899eedcde2411a93ef2778d1212f33e",
    },
    Pin {
        path: "meshes/right_ankle_roll_link.STL",
        sha256: "4f1dea6037fede1ca1e58e192438758783c756d138613137ba27060045aecd87",
    },
    Pin {
        path: "meshes/right_arm_pitch_link.STL",
        sha256: "4e2e6173f8b649476db097463ea8800abf8a8af221bf75f16349193d7b50f340",
    },
    Pin {
        path: "meshes/right_arm_roll_link.STL",
        sha256: "4969065336a5b7307769785c677723a490008ffb3df6862918a73edaaaf3e477",
    },
    Pin {
        path: "meshes/right_arm_yaw_link.STL",
        sha256: "5091d0158ea772f4ec86fbca5e02837bd54b2cad9632826b71222ae31b9a43fc",
    },
    Pin {
        path: "meshes/right_elbow_pitch_link.STL",
        sha256: "7fdf46bad0aeac7cc6aa21e91644c93d0126bf6cb4f70eeb79aae261144d9964",
    },
    Pin {
        path: "meshes/right_elbow_yaw_link.STL",
        sha256: "77d18cf35afc3cefcade2aabc1f25ba20df4811c119126afd4a6165602ef1e92",
    },
    Pin {
        path: "meshes/right_knee_link.STL",
        sha256: "398b1e8817caa088589807e3856a4e0fc8714d7664917a87a145c52f6b12e5ed",
    },
    Pin {
        path: "meshes/right_thigh_pitch_link.STL",
        sha256: "825716854217570b62af687d0d24b4058b3c41dd59f95e376589ea91b40640de",
    },
    Pin {
        path: "meshes/right_thigh_roll_link.STL",
        sha256: "b71a0b718a22f9fbe0c12bf28c7209b3a5490e486c42d6b94189ccab1746cd75",
    },
    Pin {
        path: "meshes/right_thigh_yaw_link.STL",
        sha256: "741027c38006c319ca7682e6e28f6b13d903aca6e7bc7e7f00769571f93d740a",
    },
    Pin {
        path: "meshes/torso_link.STL",
        sha256: "c0aef7f4c5eff6c469f868764dd5c0f5e037e3c44c86bffae7acf76cf6183d19",
    },
    Pin {
        path: "mjcf/rpo.xml",
        sha256: "cece992a887087ff94399392b3357d8a6429f64d48bb766e7aa4a601d7fe508f",
    },
    Pin {
        path: "mjcf/rpo_stairs.xml",
        sha256: "6642488793b7b9a2adc28be5b362a32aa1c23876462119922b70ac869749c4f2",
    },
    Pin {
        path: "mjcf/rpo_terrain.xml",
        sha256: "9927e51f07fe699e3dfa60698c4bf1bb73db8c929370f84a5f93f5f9eae57067",
    },
    Pin {
        path: "terrain_assets/terrain_hfield.png",
        sha256: "67d4f056dc7122c12c766606b625ad44a14dc5e8c3dc6a436a8e40e73ea31dfa",
    },
    Pin {
        path: "urdf/rpo.urdf",
        sha256: "ead5d22eb85e4d0a9738171eeb7f8e7c020494eb9dac4c33d1b259dc37f9fa42",
    },
];

pub fn cache_dir() -> PathBuf {
    let home = std::env::var_os("HOME")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("."));
    home.join(".cache/robospace/assets/roboto-origin")
        .join(&DESCRIPTION_COMMIT[..12])
}

pub fn mjcf_path() -> PathBuf {
    cache_dir().join("mjcf/rpo.xml")
}

pub fn resolve(relative: &str) -> Option<PathBuf> {
    if !FILES.iter().any(|pin| pin.path == relative) {
        return None;
    }
    let path = cache_dir().join(relative);
    path.is_file().then_some(path)
}

pub fn missing() -> Vec<&'static str> {
    FILES
        .iter()
        .filter(|pin| !cache_dir().join(pin.path).is_file())
        .map(|pin| pin.path)
        .collect()
}

pub fn verify_present() -> Result<()> {
    for pin in FILES {
        let path = cache_dir().join(pin.path);
        if !path.is_file() {
            continue;
        }
        let bytes = fs::read(&path).map_err(|error| Error::io(&path, error))?;
        let digest = hex_sha256(&bytes);
        if digest != pin.sha256 {
            return Err(Error::Config(format!(
                "{} sha256 is {digest}, expected {}",
                path.display(),
                pin.sha256
            )));
        }
    }
    Ok(())
}

pub fn fetch() -> Result<()> {
    let root = cache_dir();
    fs::create_dir_all(&root).map_err(|error| Error::io(&root, error))?;
    let base = format!("https://raw.githubusercontent.com/{DESCRIPTION_REPO}/{DESCRIPTION_COMMIT}");
    for pin in FILES {
        let destination = root.join(pin.path);
        if destination.is_file() {
            let bytes = fs::read(&destination).map_err(|error| Error::io(&destination, error))?;
            if hex_sha256(&bytes) == pin.sha256 {
                continue;
            }
        }
        if let Some(parent) = destination.parent() {
            fs::create_dir_all(parent).map_err(|error| Error::io(parent, error))?;
        }
        let url = format!("{base}/{}", pin.path);
        let response = ureq::get(&url)
            .call()
            .map_err(|error| Error::Config(format!("fetch {url}: {error}")))?;
        let mut file =
            File::create(&destination).map_err(|error| Error::io(&destination, error))?;
        let mut reader = response.into_reader();
        std::io::copy(&mut reader, &mut file).map_err(|error| Error::io(&destination, error))?;
        file.flush()
            .map_err(|error| Error::io(&destination, error))?;
        let bytes = fs::read(&destination).map_err(|error| Error::io(&destination, error))?;
        let digest = hex_sha256(&bytes);
        if digest != pin.sha256 {
            let _ = fs::remove_file(&destination);
            return Err(Error::Config(format!(
                "{url} sha256 is {digest}, expected {}",
                pin.sha256
            )));
        }
    }
    Ok(())
}

fn hex_sha256(bytes: &[u8]) -> String {
    let digest = Sha256::digest(bytes);
    digest.iter().map(|byte| format!("{byte:02x}")).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rpo_xml_is_pinned() {
        assert!(FILES
            .iter()
            .any(|pin| pin.path == "mjcf/rpo.xml" && pin.sha256.len() == 64));
        assert_eq!(&DESCRIPTION_COMMIT[..7], "9634c8b");
    }
}
