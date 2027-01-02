//! Pinned `rpo_description` files. Meshes stay out of the repository.

use std::cell::RefCell;
use std::ffi::OsString;
use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::Mutex;

use sha2::{Digest, Sha256};

use crate::error::{Error, Result};

pub const DESCRIPTION_COMMIT: &str = "9634c8b357255fac0e9f9ba5f0486ccb04cc7019";
pub const DESCRIPTION_REPO: &str = "Roboparty/rpo_description";
pub const APPEARANCE_COMMIT: &str = "4bf61434f4925fbd9076a82d3639b0d6e7133f60";
pub const APPEARANCE_REPO: &str = "Roboparty/rpo_appearance";
pub const HARDWARE_COMMIT: &str = "e60f6745b27b2331dff28c01284c1fe6cee74d42";
pub const HARDWARE_REPO: &str = "Roboparty/rpo_hardware";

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

struct BoardFile {
    name: &'static str,
    url: &'static str,
    sha256: &'static str,
}

struct OverlayFile {
    path: &'static str,
    url: &'static str,
    sha256: &'static str,
}

const OVERLAY_FILES: &[OverlayFile] = &[
    OverlayFile {
        path: "appearance/head_front.STL",
        url: "https://raw.githubusercontent.com/Roboparty/rpo_appearance/4bf61434f4925fbd9076a82d3639b0d6e7133f60/V1.0/1-%E5%A4%B4%E5%89%8D.stl",
        sha256: "67502e23410660f0ac89ec5032512639cfe7c847f962750289ca98c605f6532e",
    },
    OverlayFile {
        path: "appearance/head_back.STL",
        url: "https://raw.githubusercontent.com/Roboparty/rpo_appearance/4bf61434f4925fbd9076a82d3639b0d6e7133f60/V1.0/2-%E5%A4%B4%E5%90%8E.stl",
        sha256: "2f1179fd2187a36db4434b30c2dcfe99fccbcd88cba9dab7b5ff01984e436c39",
    },
    OverlayFile {
        path: "appearance/neck.STL",
        url: "https://raw.githubusercontent.com/Roboparty/rpo_appearance/4bf61434f4925fbd9076a82d3639b0d6e7133f60/V1.0/3-%E8%84%96%E5%AD%90%20%E9%BB%91.stl",
        sha256: "eba4327e2bc3f05f16c42ce004565c78d433fed6324e2aa775a9d95d35cda23a",
    },
    OverlayFile {
        path: "hardware/head_top.STEP",
        url: "https://raw.githubusercontent.com/Roboparty/rpo_hardware/e60f6745b27b2331dff28c01284c1fe6cee74d42/V2.0/roboto_origin_mechanic/02_Manufacturing/3D_Printing/A2_3D_print/%E5%A4%B4%E4%B8%8A.STEP",
        sha256: "d6fe0adb2a82fced69b106a911e33af4c609d595ff9a1932b4e693b1608621d4",
    },
    OverlayFile {
        path: "hardware/head_bottom.STEP",
        url: "https://raw.githubusercontent.com/Roboparty/rpo_hardware/e60f6745b27b2331dff28c01284c1fe6cee74d42/V2.0/roboto_origin_mechanic/02_Manufacturing/3D_Printing/A2_3D_print/%E5%A4%B4%E4%B8%8B%E4%BB%85%E6%9D%BF%E6%9D%90%E5%A2%9E%E9%AB%98.STEP",
        sha256: "e1adb06a160131b9c25012d63c8eb2484ec23fe44b480cafe173d010099cd217",
    },
];

const BOARD_FILES: &[BoardFile] = &[
    BoardFile {
        name: "rdk_x5.stp",
        url: "https://archive.d-robotics.cc/downloads/hardware/rdk_x5/RDK_X5_LPDDR4_4266MHz_V1P0_pcb.stp",
        sha256: "88d273085e4b41c68cb871427a92f86703971ea9b0d4dd7f108dd7aacb4f2558",
    },
    BoardFile {
        name: "tri_one.step",
        url: "https://assets.roboparty.com/web/docs/feishu/roboto-origin/attachments/tri-in-one-circuit/3D_PCB5_11_2026-2-1.step",
        sha256: "893d325dcbb8c0fa465789430b67dd3119a6253fcf869c4c5f142e3b507c8596",
    },
];

thread_local! {
    static CACHE_ROOT: RefCell<Option<PathBuf>> = const { RefCell::new(None) };
    static ASSET_BASE: RefCell<Option<String>> = const { RefCell::new(None) };
    static PIN_OVERRIDE: RefCell<Option<Vec<(String, String)>>> = const { RefCell::new(None) };
    static BOARD_CACHE: RefCell<Option<PathBuf>> = const { RefCell::new(None) };
    static BOARD_PINS: RefCell<Option<Vec<(String, String, String)>>> = const { RefCell::new(None) };
    static OVERLAY_PINS: RefCell<Option<Vec<(String, String, String)>>> = const { RefCell::new(None) };
}

static CACHE_GLOBAL: Mutex<Option<PathBuf>> = Mutex::new(None);
static BOARD_CACHE_GLOBAL: Mutex<Option<PathBuf>> = Mutex::new(None);

pub fn set_cache_root_for_test(path: Option<PathBuf>) {
    CACHE_ROOT.with(|slot| *slot.borrow_mut() = path);
}

/// Visible to every thread. HTTP handlers do not run on the test thread.
pub fn set_cache_root_global_for_test(path: Option<PathBuf>) {
    *CACHE_GLOBAL.lock().expect("cache root") = path;
}

pub fn set_asset_base_for_test(url: Option<String>) {
    ASSET_BASE.with(|slot| *slot.borrow_mut() = url);
}

pub fn set_pins_for_test(pins: Option<Vec<(String, String)>>) {
    PIN_OVERRIDE.with(|slot| *slot.borrow_mut() = pins);
}

pub fn set_board_cache_root_for_test(path: Option<PathBuf>) {
    BOARD_CACHE.with(|slot| *slot.borrow_mut() = path);
}

pub fn set_board_cache_root_global_for_test(path: Option<PathBuf>) {
    *BOARD_CACHE_GLOBAL.lock().expect("board cache") = path;
}

pub fn set_board_pins_for_test(pins: Option<Vec<(String, String, String)>>) {
    BOARD_PINS.with(|slot| *slot.borrow_mut() = pins);
}

pub fn set_overlay_pins_for_test(pins: Option<Vec<(String, String, String)>>) {
    OVERLAY_PINS.with(|slot| *slot.borrow_mut() = pins);
}

fn home_from(home: Option<OsString>) -> PathBuf {
    home.map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("."))
}

fn pins() -> Vec<(String, String)> {
    PIN_OVERRIDE
        .with(|slot| slot.borrow().clone())
        .unwrap_or_else(|| {
            FILES
                .iter()
                .map(|pin| (pin.path.to_string(), pin.sha256.to_string()))
                .collect()
        })
}

fn asset_base() -> String {
    ASSET_BASE
        .with(|slot| slot.borrow().clone())
        .unwrap_or_else(|| {
            format!("https://raw.githubusercontent.com/{DESCRIPTION_REPO}/{DESCRIPTION_COMMIT}")
        })
}

pub fn cache_dir() -> PathBuf {
    if let Some(root) = CACHE_ROOT.with(|slot| slot.borrow().clone()) {
        return root;
    }
    if let Some(root) = CACHE_GLOBAL.lock().expect("cache root").clone() {
        return root;
    }
    home_from(std::env::var_os("HOME"))
        .join(".cache/robospace/assets/roboto-origin")
        .join(&DESCRIPTION_COMMIT[..12])
}

fn cache_overridden() -> bool {
    CACHE_ROOT.with(|slot| slot.borrow().is_some())
        || CACHE_GLOBAL.lock().expect("cache root").is_some()
}

/// Appearance STLs and V2.0 head STEP files. Tests keep them inside the
/// overridden description cache so a temp root stays self-contained.
pub fn overlay_dir() -> PathBuf {
    if cache_overridden() {
        return cache_dir();
    }
    home_from(std::env::var_os("HOME")).join(".cache/robospace/assets/roboto-origin")
}

pub fn mjcf_path() -> PathBuf {
    cache_dir().join("mjcf/rpo.xml")
}

pub fn board_cache_dir() -> PathBuf {
    if let Some(root) = BOARD_CACHE.with(|slot| slot.borrow().clone()) {
        return root;
    }
    if let Some(root) = BOARD_CACHE_GLOBAL.lock().expect("board cache").clone() {
        return root;
    }
    home_from(std::env::var_os("HOME")).join(".cache/robospace/assets/boards")
}

pub fn resolve(relative: &str) -> Option<PathBuf> {
    if relative.contains("..") || relative.contains('\\') {
        return None;
    }
    if FILES.iter().any(|pin| pin.path == relative) {
        let path = cache_dir().join(relative);
        return path.is_file().then_some(path);
    }
    if overlay_pins().iter().any(|pin| pin.0 == relative) {
        let path = overlay_dir().join(relative);
        return path.is_file().then_some(path);
    }
    let name = relative.strip_prefix("boards/")?;
    if name.contains('/') {
        return None;
    }
    board_file(name)
}

fn board_file(name: &str) -> Option<PathBuf> {
    if !board_pins().iter().any(|pin| pin.0 == name) {
        return None;
    }
    let path = board_cache_dir().join(name);
    path.is_file().then_some(path)
}

pub fn board_model_name(module: &str) -> Option<&'static str> {
    match module {
        "rdk_x5" => Some("rdk_x5.stp"),
        "tri_one" => Some("tri_one.step"),
        _ => None,
    }
}

pub fn missing_boards() -> Vec<String> {
    board_pins()
        .into_iter()
        .filter(|pin| !board_cache_dir().join(&pin.0).is_file())
        .map(|pin| pin.0)
        .collect()
}

pub fn missing() -> Vec<&'static str> {
    let mut missing: Vec<&'static str> = FILES
        .iter()
        .filter(|pin| !cache_dir().join(pin.path).is_file())
        .map(|pin| pin.path)
        .collect();
    missing.extend(
        OVERLAY_FILES
            .iter()
            .filter(|pin| !overlay_dir().join(pin.path).is_file())
            .map(|pin| pin.path),
    );
    missing
}

thread_local! {
    static FAIL_VERIFY: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

pub fn fail_verify_once_for_test() {
    FAIL_VERIFY.with(|slot| slot.set(true));
}

pub fn verify_present() -> Result<()> {
    if FAIL_VERIFY.with(|slot| slot.replace(false)) {
        return Err(Error::Config("cached asset hash changed".into()));
    }
    verify_files(&cache_dir(), &pins())?;
    if PIN_OVERRIDE.with(|slot| slot.borrow().is_none()) {
        let overlay: Vec<(String, String)> = overlay_pins()
            .into_iter()
            .map(|pin| (pin.0, pin.2))
            .collect();
        verify_files(&overlay_dir(), &overlay)?;
    }
    Ok(())
}

pub fn verify_files(root: &Path, pins: &[(String, String)]) -> Result<()> {
    for (relative, sha256) in pins {
        let path = root.join(relative);
        if !path.is_file() {
            continue;
        }
        let bytes = fs::read(&path).map_err(|error| Error::io(&path, error))?;
        let digest = hex_sha256(&bytes);
        if digest != *sha256 {
            return Err(Error::Config(format!(
                "{} sha256 is {digest}, expected {sha256}",
                path.display()
            )));
        }
    }
    Ok(())
}

pub fn fetch() -> Result<()> {
    fetch_into(&cache_dir(), &pins(), &asset_base())?;
    fetch_overlay()
}

pub fn fetch_overlay() -> Result<()> {
    let root = overlay_dir();
    fs::create_dir_all(&root).map_err(|error| Error::io(&root, error))?;
    for (relative, url, sha256) in overlay_pins() {
        download_verified(&url, &root.join(&relative), &sha256)?;
    }
    Ok(())
}

fn overlay_pins() -> Vec<(String, String, String)> {
    OVERLAY_PINS
        .with(|slot| slot.borrow().clone())
        .unwrap_or_else(|| {
            OVERLAY_FILES
                .iter()
                .map(|pin| {
                    (
                        pin.path.to_string(),
                        pin.url.to_string(),
                        pin.sha256.to_string(),
                    )
                })
                .collect()
        })
}

pub fn fetch_boards() -> Result<()> {
    let root = board_cache_dir();
    fs::create_dir_all(&root).map_err(|error| Error::io(&root, error))?;
    for (name, url, sha256) in board_pins() {
        download_verified(&url, &root.join(&name), &sha256)?;
    }
    Ok(())
}

fn board_pins() -> Vec<(String, String, String)> {
    BOARD_PINS
        .with(|slot| slot.borrow().clone())
        .unwrap_or_else(|| {
            BOARD_FILES
                .iter()
                .map(|pin| {
                    (
                        pin.name.to_string(),
                        pin.url.to_string(),
                        pin.sha256.to_string(),
                    )
                })
                .collect()
        })
}

pub fn fetch_into(root: &Path, pins: &[(String, String)], base: &str) -> Result<()> {
    fs::create_dir_all(root).map_err(|error| Error::io(root, error))?;
    for (relative, sha256) in pins {
        let destination = root.join(relative);
        if destination.is_file() {
            let bytes = crate::error::adapt_io_value(fs::read(&destination), &destination)?;
            if hex_sha256(&bytes) == *sha256 {
                continue;
            }
        }
        let url = format!("{base}/{relative}");
        download_verified(&url, &destination, sha256)?;
    }
    Ok(())
}

fn download_verified(url: &str, destination: &Path, sha256: &str) -> Result<()> {
    if destination.is_file() {
        let bytes = crate::error::adapt_io_value(fs::read(destination), destination)?;
        if hex_sha256(&bytes) == sha256 {
            return Ok(());
        }
    }
    let parent = destination.parent().unwrap_or(Path::new("."));
    crate::error::adapt_io(fs::create_dir_all(parent), parent)?;
    let response = crate::http::get(url)
        .call()
        .map_err(|error| Error::Config(format!("fetch {url}: {error}")))?;
    let mut file = File::create(destination).map_err(|error| Error::io(destination, error))?;
    let mut reader = response.into_reader();
    crate::error::adapt_io(
        std::io::copy(&mut reader, &mut file).map(|_| ()),
        destination,
    )?;
    crate::error::adapt_io(file.flush(), destination)?;
    let bytes = crate::error::adapt_io_value(fs::read(destination), destination)?;
    let digest = hex_sha256(&bytes);
    if digest != sha256 {
        let _ = fs::remove_file(destination);
        return Err(Error::Config(format!(
            "{url} sha256 is {digest}, expected {sha256}"
        )));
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

    struct Reset;
    impl Drop for Reset {
        fn drop(&mut self) {
            set_cache_root_for_test(None);
            set_cache_root_global_for_test(None);
            set_asset_base_for_test(None);
            set_pins_for_test(None);
            set_board_cache_root_for_test(None);
            set_board_cache_root_global_for_test(None);
            set_board_pins_for_test(None);
            set_overlay_pins_for_test(None);
        }
    }

    fn temp(name: &str) -> PathBuf {
        let path = std::env::temp_dir().join(format!(
            "robospace-assets-{name}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir_all(&path).unwrap();
        path
    }

    fn serve(body: &'static [u8]) -> std::net::SocketAddr {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        std::thread::spawn(move || {
            for _ in 0..8 {
                let Ok((mut stream, _)) = listener.accept() else {
                    break;
                };
                let mut buffer = [0u8; 1024];
                let _ = std::io::Read::read(&mut stream, &mut buffer);
                let header = format!(
                    "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                    body.len()
                );
                use std::io::Write;
                let _ = stream.write_all(header.as_bytes());
                let _ = stream.write_all(body);
            }
        });
        address
    }

    #[test]
    fn rpo_xml_is_pinned() {
        assert!(FILES
            .iter()
            .any(|pin| pin.path == "mjcf/rpo.xml" && pin.sha256.len() == 64));
        assert_eq!(&DESCRIPTION_COMMIT[..7], "9634c8b");
        assert_eq!(home_from(None), PathBuf::from("."));
        assert_eq!(home_from(Some("house".into())), PathBuf::from("house"));
        let pinned = home_from(std::env::var_os("HOME"))
            .join(".cache/robospace/assets/roboto-origin")
            .join(&DESCRIPTION_COMMIT[..12]);
        assert!(pinned.ends_with(&DESCRIPTION_COMMIT[..12]));
        assert!(asset_base().contains(DESCRIPTION_REPO));
        assert_eq!(&APPEARANCE_COMMIT[..7], "4bf6143");
        assert_eq!(&HARDWARE_COMMIT[..7], "e60f674");
        assert!(OVERLAY_FILES.iter().all(|pin| pin.sha256.len() == 64));
        assert!(OVERLAY_FILES
            .iter()
            .any(|pin| pin.path == "appearance/head_front.STL"));
        assert!(overlay_dir().ends_with("assets/roboto-origin") || cache_overridden());
    }

    #[test]
    fn resolve_missing_and_verify_use_the_cache() {
        let _reset = Reset;
        let root = temp("resolve");
        set_cache_root_for_test(Some(root.clone()));
        assert!(resolve("../secret").is_none());
        assert!(resolve("appearance/../secret").is_none());
        assert!(resolve("mjcf/rpo.xml").is_none());
        assert!(resolve("appearance/head_front.STL").is_none());
        let xml = root.join("mjcf/rpo.xml");
        fs::create_dir_all(xml.parent().unwrap()).unwrap();
        fs::write(&xml, b"hi").unwrap();
        assert_eq!(resolve("mjcf/rpo.xml"), Some(xml.clone()));
        assert!(missing().contains(&"LICENSE"));
        assert!(missing().contains(&"appearance/head_front.STL"));
        assert!(!missing().contains(&"mjcf/rpo.xml"));
        let overlay = root.join("appearance/head_front.STL");
        fs::create_dir_all(overlay.parent().unwrap()).unwrap();
        fs::write(&overlay, b"stl").unwrap();
        assert_eq!(resolve("appearance/head_front.STL"), Some(overlay));
        assert!(!missing().contains(&"appearance/head_front.STL"));

        let pins = vec![("a.txt".into(), hex_sha256(b"hi"))];
        fs::write(root.join("a.txt"), b"hi").unwrap();
        verify_files(&root, &pins).unwrap();
        fs::write(root.join("a.txt"), b"no").unwrap();
        assert!(verify_files(&root, &pins).is_err());
        set_pins_for_test(Some(pins));
        assert!(verify_present().is_err());
        set_pins_for_test(None);
        fs::remove_file(&xml).unwrap();
        fs::remove_file(root.join("appearance/head_front.STL")).unwrap();
        assert!(verify_present().is_ok());

        let hidden = root.join("hidden.txt");
        fs::write(&hidden, b"hi").unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mut permissions = fs::metadata(&hidden).unwrap().permissions();
            permissions.set_mode(0o000);
            fs::set_permissions(&hidden, permissions.clone()).unwrap();
            let pins = vec![("hidden.txt".into(), hex_sha256(b"hi"))];
            let _ = verify_files(&root, &pins);
            permissions.set_mode(0o644);
            fs::set_permissions(&hidden, permissions).unwrap();
        }
    }

    #[test]
    fn fetch_downloads_matches_and_rejects_a_bad_hash() {
        let _reset = Reset;
        let root = temp("fetch");
        let good = hex_sha256(b"hi");
        let address = serve(b"hi");
        let base = format!("http://{address}");
        fs::write(root.join("kept.txt"), b"hi").unwrap();
        fs::write(root.join("stale.txt"), b"no").unwrap();
        let pins = vec![
            ("kept.txt".into(), good.clone()),
            ("stale.txt".into(), good.clone()),
            ("sub/a.txt".into(), good.clone()),
            ("bad.txt".into(), hex_sha256(b"hello")),
        ];
        let error = fetch_into(&root, &pins, &base).unwrap_err();
        assert!(error.to_string().contains("sha256"));
        assert!(!root.join("bad.txt").exists());
        assert_eq!(fs::read(root.join("sub/a.txt")).unwrap(), b"hi");

        let blocked = temp("blocked");
        let file = blocked.join("file");
        fs::write(&file, b"x").unwrap();
        assert!(fetch_into(&file, &pins, &base).is_err());

        let nested = temp("create");
        fs::create_dir_all(nested.join("dir.txt")).unwrap();
        let pins = vec![("dir.txt".into(), good.clone())];
        assert!(fetch_into(&nested, &pins, &base).is_err());

        set_cache_root_for_test(Some(temp("wrapper")));
        set_asset_base_for_test(Some("http://127.0.0.1:9".into()));
        set_pins_for_test(Some(vec![("a.txt".into(), good)]));
        assert!(fetch().is_err());

        let root = temp("wrapper-ok");
        set_cache_root_for_test(Some(root));
        set_asset_base_for_test(Some(base.clone()));
        set_pins_for_test(Some(vec![("a.txt".into(), hex_sha256(b"hi"))]));
        set_overlay_pins_for_test(Some(vec![(
            "appearance/head_front.STL".into(),
            format!("{base}/head_front.STL"),
            hex_sha256(b"hi"),
        )]));
        fetch().unwrap();
        verify_present().unwrap();
        assert_eq!(
            fs::read(overlay_dir().join("appearance/head_front.STL")).unwrap(),
            b"hi"
        );
    }

    #[test]
    fn board_models_resolve_from_their_own_cache() {
        let _reset = Reset;
        assert_eq!(board_model_name("rdk_x5"), Some("rdk_x5.stp"));
        assert_eq!(board_model_name("tri_one"), Some("tri_one.step"));
        assert_eq!(board_model_name("battery"), None);
        assert!(BOARD_FILES.iter().all(|pin| pin.sha256.len() == 64));
        assert!(board_cache_dir().ends_with("assets/boards"));

        let root = temp("boards");
        set_board_cache_root_for_test(Some(root.clone()));
        assert!(resolve("boards/rdk_x5.stp").is_none());
        assert!(resolve("boards/../secret").is_none());
        assert!(resolve("boards/rdk_x5/extra.stp").is_none());
        assert_eq!(missing_boards().len(), 2);
        fs::write(root.join("rdk_x5.stp"), b"step").unwrap();
        assert_eq!(resolve("boards/rdk_x5.stp"), Some(root.join("rdk_x5.stp")));
        assert_eq!(missing_boards(), vec!["tri_one.step".to_string()]);

        let address = serve(b"step");
        let fresh = temp("boards-fetch");
        set_board_cache_root_for_test(Some(fresh.clone()));
        set_board_pins_for_test(Some(vec![(
            "rdk_x5.stp".into(),
            format!("http://{address}/rdk_x5.stp"),
            hex_sha256(b"step"),
        )]));
        fetch_boards().unwrap();
        assert_eq!(fs::read(fresh.join("rdk_x5.stp")).unwrap(), b"step");
        fetch_boards().unwrap();
        assert!(resolve("boards/not-a-board.stp").is_none());

        let kept = temp("boards-kept");
        fs::write(kept.join("rdk_x5.stp"), b"step").unwrap();
        download_verified(
            "http://127.0.0.1:9/missing",
            &kept.join("rdk_x5.stp"),
            &hex_sha256(b"step"),
        )
        .unwrap();

        let address = serve(b"step");
        let full = PathBuf::from("/dev/full");
        assert!(
            full.exists(),
            "/dev/full is required to fail a verified copy"
        );
        let error = download_verified(
            &format!("http://{address}/rdk_x5.stp"),
            &full,
            &hex_sha256(b"step"),
        )
        .unwrap_err();
        assert!(!error.to_string().is_empty());
    }

    #[test]
    fn overlay_models_fetch_and_resolve_beside_the_description() {
        let _reset = Reset;
        let root = temp("overlay");
        set_cache_root_for_test(Some(root.clone()));
        assert_eq!(overlay_dir(), root);
        assert!(resolve("hardware/head_top.STEP").is_none());
        let address = serve(b"head");
        set_overlay_pins_for_test(Some(vec![
            (
                "appearance/head_front.STL".into(),
                format!("http://{address}/head_front.STL"),
                hex_sha256(b"head"),
            ),
            (
                "hardware/head_top.STEP".into(),
                format!("http://{address}/head_top.STEP"),
                hex_sha256(b"head"),
            ),
        ]));
        fetch_overlay().unwrap();
        assert_eq!(
            fs::read(root.join("appearance/head_front.STL")).unwrap(),
            b"head"
        );
        assert_eq!(
            resolve("hardware/head_top.STEP"),
            Some(root.join("hardware/head_top.STEP"))
        );
        fetch_overlay().unwrap();
        let blocked = temp("overlay-blocked");
        let file = blocked.join("file");
        fs::write(&file, b"x").unwrap();
        set_cache_root_for_test(Some(file));
        assert!(fetch_overlay().is_err());
        set_cache_root_for_test(None);
        set_cache_root_global_for_test(None);
        let production = overlay_dir();
        assert!(production.ends_with("assets/roboto-origin"));
        let _ = APPEARANCE_REPO;
        let _ = HARDWARE_REPO;
    }

    #[test]
    fn global_cache_roots_and_a_forced_verify_failure_are_visible() {
        let _reset = Reset;
        let root = temp("global-cache");
        set_cache_root_for_test(None);
        set_cache_root_global_for_test(Some(root.clone()));
        assert_eq!(cache_dir(), root);
        let boards = temp("global-boards");
        set_board_cache_root_for_test(None);
        set_board_cache_root_global_for_test(Some(boards.clone()));
        assert_eq!(board_cache_dir(), boards);
        fail_verify_once_for_test();
        let error = verify_present().unwrap_err();
        assert!(error.to_string().contains("hash changed"));
    }

    #[test]
    fn fetch_reports_unreadable_files_and_blocked_directories() {
        let _reset = Reset;
        let blocked = temp("blocked-root");
        let file = blocked.join("not-a-dir");
        fs::write(&file, b"x").unwrap();
        set_board_cache_root_for_test(Some(file.clone()));
        assert!(fetch_boards().is_err());

        let root = temp("unreadable");
        let kept = root.join("kept.txt");
        fs::write(&kept, b"hi").unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mut permissions = fs::metadata(&kept).unwrap().permissions();
            permissions.set_mode(0o000);
            fs::set_permissions(&kept, permissions.clone()).unwrap();
            let pins = vec![("kept.txt".into(), hex_sha256(b"hi"))];
            assert!(fetch_into(&root, &pins, "http://127.0.0.1:9").is_err());
            assert!(download_verified("http://127.0.0.1:9", &kept, &hex_sha256(b"nope")).is_err());
            permissions.set_mode(0o644);
            fs::set_permissions(&kept, permissions).unwrap();
        }

        let parent_file = root.join("parent-file");
        fs::write(&parent_file, b"x").unwrap();
        assert!(download_verified(
            "http://127.0.0.1:9",
            &parent_file.join("child.txt"),
            &hex_sha256(b"hi")
        )
        .is_err());

        let address = serve(b"step");
        let nested = root.join("nested");
        fs::create_dir_all(&nested).unwrap();
        let dest = nested.join("rdk_x5.stp");
        download_verified(
            &format!("http://{address}/rdk_x5.stp"),
            &dest,
            &hex_sha256(b"step"),
        )
        .unwrap();
        assert_eq!(fs::read(&dest).unwrap(), b"step");
    }
}
