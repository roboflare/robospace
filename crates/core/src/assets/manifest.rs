//! Pinned upstream assets.
//!
//! Generated from the two commits below; regenerate with `tools/gen_manifest.py`
//! after bumping them. Every file is verified against its SHA-256 before it is
//! used, so a policy that silently changed upstream is rejected instead of
//! producing numbers nobody can reproduce.

/// `roboparty_inference` commit the policies, configs and motions are pinned to.
pub const INFERENCE_COMMIT: &str = "49c7872c9dbb61de4b54799569d3e91d5022f4a4";
/// `rpo_description` commit the URDF, MJCF and meshes are pinned to.
pub const DESCRIPTION_COMMIT: &str = "9634c8b357255fac0e9f9ba5f0486ccb04cc7019";

/// Short, stable identifier of this pin set; also the bundle directory name.
pub const BUNDLE_ID: &str = "55551badd6a9";

/// Which upstream repository a file comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Repo {
    Description,
    Inference,
}

impl Repo {
    pub const fn slug(self) -> &'static str {
        match self {
            Repo::Description => "Roboparty/rpo_description",
            Repo::Inference => "Roboparty/roboparty_inference",
        }
    }

    pub const fn commit(self) -> &'static str {
        match self {
            Repo::Description => DESCRIPTION_COMMIT,
            Repo::Inference => INFERENCE_COMMIT,
        }
    }
}

/// Why a file is in the bundle, used by `assets fetch` selection flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AssetGroup {
    /// URDF, MJCF, meshes and terrain.
    Description,
    /// `robot.yaml`, the hardware contract.
    Contract,
    /// Policy specs.
    Config,
    /// ONNX policies.
    Model,
    /// `.npz` motion clips.
    Motion,
}

/// One file of the pinned bundle.
#[derive(Debug, Clone, Copy)]
pub struct PinnedFile {
    /// Path inside the bundle, e.g. `models/policy.onnx`.
    pub bundle_path: &'static str,
    pub repo: Repo,
    /// Path inside the upstream repository.
    pub repo_path: &'static str,
    /// Lower-case hex SHA-256 of the file contents.
    pub sha256: &'static str,
    pub size: u64,
    pub group: AssetGroup,
}

impl PinnedFile {
    /// Download URL for the pinned commit.
    pub fn url(self) -> String {
        format!(
            "https://raw.githubusercontent.com/{}/{}/{}",
            self.repo.slug(),
            self.repo.commit(),
            self.repo_path
        )
    }
}

/// Every file of the pinned bundle, sorted by bundle path.
pub const FILES: &[PinnedFile] = &[
    PinnedFile {
        bundle_path: "LICENSE",
        repo: Repo::Inference,
        repo_path: "LICENSE",
        sha256: "3972dc9744f6499f0f9b2dbf76696f2ae7ad8af9b23dde66d6af86c9dfb36986",
        size: 35149,
        group: AssetGroup::Contract,
    },
    PinnedFile {
        bundle_path: "configs/amp.yaml",
        repo: Repo::Inference,
        repo_path: "robots/rpo/configs/amp.yaml",
        sha256: "0f8069280bf72560cf3b02d4e5988b19c4748fe4b38dac07adef74a22e913b4e",
        size: 1997,
        group: AssetGroup::Config,
    },
    PinnedFile {
        bundle_path: "configs/beyondmimic.yaml",
        repo: Repo::Inference,
        repo_path: "robots/rpo/configs/beyondmimic.yaml",
        sha256: "6f95115e27efa0333f68bb9958daa2726510b5990975197c52bfc0e4ce647071",
        size: 2614,
        group: AssetGroup::Config,
    },
    PinnedFile {
        bundle_path: "configs/default.yaml",
        repo: Repo::Inference,
        repo_path: "robots/rpo/configs/default.yaml",
        sha256: "7c045e861ff1384ee8fe9212f3164dd38b7581ecd195ef817b808e48acdeae83",
        size: 1972,
        group: AssetGroup::Config,
    },
    PinnedFile {
        bundle_path: "configs/getup.yaml",
        repo: Repo::Inference,
        repo_path: "robots/rpo/configs/getup.yaml",
        sha256: "95a3382510c00f019caef652ae0488b9d9084f4a3f5553b7f3fb56ad8a7dae45",
        size: 2168,
        group: AssetGroup::Config,
    },
    PinnedFile {
        bundle_path: "configs/interrupt.yaml",
        repo: Repo::Inference,
        repo_path: "robots/rpo/configs/interrupt.yaml",
        sha256: "c7b1c00852c0be8377e0ae01d56c682a757abe24e248a097cc5ed1d20a5af79d",
        size: 1995,
        group: AssetGroup::Config,
    },
    PinnedFile {
        bundle_path: "configs/parkour.yaml",
        repo: Repo::Inference,
        repo_path: "robots/rpo/configs/parkour.yaml",
        sha256: "ddb2553826d2ca789ead9a2bf1ab852f1cf984c189fb9a6ed64023fb710b5dbf",
        size: 2110,
        group: AssetGroup::Config,
    },
    PinnedFile {
        bundle_path: "configs/ufo.yaml",
        repo: Repo::Inference,
        repo_path: "robots/rpo/configs/ufo.yaml",
        sha256: "a26fe3a1821ad0eed0f06711368e54f9effd392c638bbfd79544491afc9bb8e0",
        size: 2396,
        group: AssetGroup::Config,
    },
    PinnedFile {
        bundle_path: "description/LICENSE",
        repo: Repo::Description,
        repo_path: "LICENSE",
        sha256: "c1432111d0aeefc9d1ced8105d2d4ed07d5dcb1fd43abb5d4616c4f9ef96e08f",
        size: 14529,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/README.md",
        repo: Repo::Description,
        repo_path: "README.md",
        sha256: "e73a38a2dccbe9ccdda926cd83acf83b69d0421d7b1398f19572baf4b8d70119",
        size: 246,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/base_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/base_link.STL",
        sha256: "cc5f70d409f54e134654f22328861765151edd7938d5c7ed37055f94d30cd7e4",
        size: 2500034,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/left_ankle_pitch_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/left_ankle_pitch_link.STL",
        sha256: "d27fa7d24ca84b1e77f78ba5bd51641873765be1c5f312388c8261300206c581",
        size: 66884,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/left_ankle_roll_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/left_ankle_roll_link.STL",
        sha256: "eeab108db067b4a011cf0840883bb4a42c2c4ec5e44ba9ec1fcfc3236bfe8369",
        size: 1151984,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/left_arm_pitch_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/left_arm_pitch_link.STL",
        sha256: "dc50e2485bfba1badcb5982df4de4eef522334b3d75f96251e0e2442a1552365",
        size: 371684,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/left_arm_roll_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/left_arm_roll_link.STL",
        sha256: "1ad23c026e600e585ca0cdd2ad321b182145e00878611ae51b7abfb599eefc36",
        size: 201084,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/left_arm_yaw_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/left_arm_yaw_link.STL",
        sha256: "c63d60e71f2ea97b81a1791877e7ac41062775126f00bef0cd288829fe75f8d0",
        size: 1012684,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/left_elbow_pitch_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/left_elbow_pitch_link.STL",
        sha256: "9802c158f64c830183aef2b13a9ebbb7885b206ee3c6f7221b91954087482c53",
        size: 201084,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/left_elbow_yaw_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/left_elbow_yaw_link.STL",
        sha256: "e966e368c0ba1f8c6045e83adc65125810ce643fbe0c19471f7c9ea1f883f234",
        size: 641084,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/left_knee_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/left_knee_link.STL",
        sha256: "5d336bad6ae8c6ddd1796e50022beadce2752c6583ed2fddd677ba30045364c9",
        size: 2348784,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/left_thigh_pitch_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/left_thigh_pitch_link.STL",
        sha256: "e4a4f3c36fa56f6fbc0795bbfa3cbba3aa0ea90cdc88eb2289fd705dc3cfc3a1",
        size: 2500084,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/left_thigh_roll_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/left_thigh_roll_link.STL",
        sha256: "a6cca26d25cd9366e7867e9f345ccae4a7e116419c1600421495510d15ff5b69",
        size: 2500084,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/left_thigh_yaw_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/left_thigh_yaw_link.STL",
        sha256: "e34b246a220b3ecf7c3f368516babe9aeca72834afde04cec2d852110d1d2035",
        size: 2500084,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/right_ankle_pitch_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/right_ankle_pitch_link.STL",
        sha256: "eb810162d459db1d37875f975be0571e6899eedcde2411a93ef2778d1212f33e",
        size: 66884,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/right_ankle_roll_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/right_ankle_roll_link.STL",
        sha256: "4f1dea6037fede1ca1e58e192438758783c756d138613137ba27060045aecd87",
        size: 1044784,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/right_arm_pitch_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/right_arm_pitch_link.STL",
        sha256: "4e2e6173f8b649476db097463ea8800abf8a8af221bf75f16349193d7b50f340",
        size: 371684,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/right_arm_roll_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/right_arm_roll_link.STL",
        sha256: "4969065336a5b7307769785c677723a490008ffb3df6862918a73edaaaf3e477",
        size: 201084,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/right_arm_yaw_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/right_arm_yaw_link.STL",
        sha256: "5091d0158ea772f4ec86fbca5e02837bd54b2cad9632826b71222ae31b9a43fc",
        size: 1012684,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/right_elbow_pitch_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/right_elbow_pitch_link.STL",
        sha256: "7fdf46bad0aeac7cc6aa21e91644c93d0126bf6cb4f70eeb79aae261144d9964",
        size: 201084,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/right_elbow_yaw_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/right_elbow_yaw_link.STL",
        sha256: "77d18cf35afc3cefcade2aabc1f25ba20df4811c119126afd4a6165602ef1e92",
        size: 641084,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/right_knee_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/right_knee_link.STL",
        sha256: "398b1e8817caa088589807e3856a4e0fc8714d7664917a87a145c52f6b12e5ed",
        size: 2232384,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/right_thigh_pitch_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/right_thigh_pitch_link.STL",
        sha256: "825716854217570b62af687d0d24b4058b3c41dd59f95e376589ea91b40640de",
        size: 2500084,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/right_thigh_roll_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/right_thigh_roll_link.STL",
        sha256: "b71a0b718a22f9fbe0c12bf28c7209b3a5490e486c42d6b94189ccab1746cd75",
        size: 2500084,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/right_thigh_yaw_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/right_thigh_yaw_link.STL",
        sha256: "741027c38006c319ca7682e6e28f6b13d903aca6e7bc7e7f00769571f93d740a",
        size: 2500084,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/meshes/torso_link.STL",
        repo: Repo::Description,
        repo_path: "meshes/torso_link.STL",
        sha256: "c0aef7f4c5eff6c469f868764dd5c0f5e037e3c44c86bffae7acf76cf6183d19",
        size: 2500084,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/mjcf/rpo.xml",
        repo: Repo::Description,
        repo_path: "mjcf/rpo.xml",
        sha256: "cece992a887087ff94399392b3357d8a6429f64d48bb766e7aa4a601d7fe508f",
        size: 24496,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/mjcf/rpo_stairs.xml",
        repo: Repo::Description,
        repo_path: "mjcf/rpo_stairs.xml",
        sha256: "6642488793b7b9a2adc28be5b362a32aa1c23876462119922b70ac869749c4f2",
        size: 41160,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/mjcf/rpo_terrain.xml",
        repo: Repo::Description,
        repo_path: "mjcf/rpo_terrain.xml",
        sha256: "9927e51f07fe699e3dfa60698c4bf1bb73db8c929370f84a5f93f5f9eae57067",
        size: 24528,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/terrain_assets/terrain_hfield.png",
        repo: Repo::Description,
        repo_path: "terrain_assets/terrain_hfield.png",
        sha256: "67d4f056dc7122c12c766606b625ad44a14dc5e8c3dc6a436a8e40e73ea31dfa",
        size: 7514,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "description/urdf/rpo.urdf",
        repo: Repo::Description,
        repo_path: "urdf/rpo.urdf",
        sha256: "ead5d22eb85e4d0a9738171eeb7f8e7c020494eb9dac4c33d1b259dc37f9fa42",
        size: 23433,
        group: AssetGroup::Description,
    },
    PinnedFile {
        bundle_path: "models/policy.onnx",
        repo: Repo::Inference,
        repo_path: "robots/rpo/models/policy.onnx",
        sha256: "6983bc76d4b6dd2f9d773f7543fb26aec26abacde1da11157da8f50b951a7653",
        size: 2269508,
        group: AssetGroup::Model,
    },
    PinnedFile {
        bundle_path: "models/policy_amp.onnx",
        repo: Repo::Inference,
        repo_path: "robots/rpo/models/policy_amp.onnx",
        sha256: "bcded9c9b87aea055326c72b51060770f37af23aaa6b4fdeaff34db5ffa9bd2d",
        size: 1153413,
        group: AssetGroup::Model,
    },
    PinnedFile {
        bundle_path: "models/policy_dance0.onnx",
        repo: Repo::Inference,
        repo_path: "robots/rpo/models/policy_dance0.onnx",
        sha256: "db868af6f187af5b80c398c21b30fae386a5add7a9d32fea758090dda37071e3",
        size: 919766,
        group: AssetGroup::Model,
    },
    PinnedFile {
        bundle_path: "models/policy_dance1.onnx",
        repo: Repo::Inference,
        repo_path: "robots/rpo/models/policy_dance1.onnx",
        sha256: "20f1ecd0bf6fcf71c3610ceedb4f4936971b4618fde347cbf87b9f571dd37fff",
        size: 919766,
        group: AssetGroup::Model,
    },
    PinnedFile {
        bundle_path: "models/policy_getup.onnx",
        repo: Repo::Inference,
        repo_path: "robots/rpo/models/policy_getup.onnx",
        sha256: "4327d9400e38952e31b62df4db241bbe16bc3cfc36832998aae631d15375dfcd",
        size: 919873,
        group: AssetGroup::Model,
    },
    PinnedFile {
        bundle_path: "models/policy_interrupt.onnx",
        repo: Repo::Inference,
        repo_path: "robots/rpo/models/policy_interrupt.onnx",
        sha256: "357293a8ec940a818e205544d339c862f0e9fbd1d7a9f8bbdb3ad57c7a40d158",
        size: 2289988,
        group: AssetGroup::Model,
    },
    PinnedFile {
        bundle_path: "models/policy_parkour.onnx",
        repo: Repo::Inference,
        repo_path: "robots/rpo/models/policy_parkour.onnx",
        sha256: "cb562c4407fb38b4aaed48afcf2ba1cc23ab20e1861feb36bbca79c8a7427370",
        size: 5677662,
        group: AssetGroup::Model,
    },
    PinnedFile {
        bundle_path: "models/policy_reach.onnx",
        repo: Repo::Inference,
        repo_path: "robots/rpo/models/policy_reach.onnx",
        sha256: "f0ba422e5f8f258789970785aab41981314b8687e18d1a90755d8ff27193966c",
        size: 919766,
        group: AssetGroup::Model,
    },
    PinnedFile {
        bundle_path: "models/policy_ufo.onnx",
        repo: Repo::Inference,
        repo_path: "robots/rpo/models/policy_ufo.onnx",
        sha256: "e4205b65f9f66655a86de362281bdb2876ebc5d8de68345bcfce352709c8f4c1",
        size: 33737722,
        group: AssetGroup::Model,
    },
    PinnedFile {
        bundle_path: "models/policy_wave.onnx",
        repo: Repo::Inference,
        repo_path: "robots/rpo/models/policy_wave.onnx",
        sha256: "b6e6f199092b9e2f97130ec3db0a3db0680d85c0bb73611207477bc0b8c2d577",
        size: 919766,
        group: AssetGroup::Model,
    },
    PinnedFile {
        bundle_path: "motions/dance0.npz",
        repo: Repo::Inference,
        repo_path: "robots/rpo/motions/dance0.npz",
        sha256: "b1a96c4f71a4e1991818e1c0d6787a15c8bb27f0906f1ba9e2b19dbb4045ed43",
        size: 163507,
        group: AssetGroup::Motion,
    },
    PinnedFile {
        bundle_path: "motions/dance1.npz",
        repo: Repo::Inference,
        repo_path: "robots/rpo/motions/dance1.npz",
        sha256: "dced24e849c2cd82a6db7f4649faaaec713a5f5a63b682ea4d0909b190cfdcb4",
        size: 159608,
        group: AssetGroup::Motion,
    },
    PinnedFile {
        bundle_path: "motions/getup.npz",
        repo: Repo::Inference,
        repo_path: "robots/rpo/motions/getup.npz",
        sha256: "6aebf40fe2435a7d921485858309b3ade9e80c639d67aa4bc99b3f8da850d6ec",
        size: 323994,
        group: AssetGroup::Motion,
    },
    PinnedFile {
        bundle_path: "motions/reach.npz",
        repo: Repo::Inference,
        repo_path: "robots/rpo/motions/reach.npz",
        sha256: "b71899da919c188a7560c9c4420ce67d40de266a7609f8ee968370b8d02b6782",
        size: 69447,
        group: AssetGroup::Motion,
    },
    PinnedFile {
        bundle_path: "motions/wave.npz",
        repo: Repo::Inference,
        repo_path: "robots/rpo/motions/wave.npz",
        sha256: "2afacad9e0ef91408ee2a1d532b7927ea6280fe652b3a413795af367d789eda0",
        size: 37968,
        group: AssetGroup::Motion,
    },
    PinnedFile {
        bundle_path: "robot.yaml",
        repo: Repo::Inference,
        repo_path: "robots/rpo/robot.yaml",
        sha256: "b6c0cb0a0baf37bb850f9ba7b416bded948f9dc3debf44a12c18106bd2a30298",
        size: 1170,
        group: AssetGroup::Contract,
    },
];

/// Look a file up by its bundle path.
pub fn file(bundle_path: &str) -> Option<&'static PinnedFile> {
    FILES.iter().find(|file| file.bundle_path == bundle_path)
}

/// Files selected by `assets fetch`.
pub fn selection(
    models: ModelSelection,
    motions: bool,
) -> impl Iterator<Item = &'static PinnedFile> {
    FILES.iter().filter(move |file| match file.group {
        AssetGroup::Description | AssetGroup::Contract | AssetGroup::Config => true,
        AssetGroup::Model => match models {
            ModelSelection::None => false,
            ModelSelection::Default => file.bundle_path == "models/policy.onnx",
            ModelSelection::All => true,
        },
        AssetGroup::Motion => motions,
    })
}

/// `--models` flag.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ModelSelection {
    None,
    /// Only the official walking policy used as the fallback.
    #[default]
    Default,
    All,
}

impl ModelSelection {
    pub fn parse(value: &str) -> crate::Result<Self> {
        match value {
            "none" => Ok(Self::None),
            "default" => Ok(Self::Default),
            "all" => Ok(Self::All),
            other => Err(crate::Error::Asset(format!(
                "unknown model selection `{other}` (expected none, default or all)"
            ))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::ModelSelection;

    #[test]
    fn a_selection_parses_from_its_flag_value() {
        assert_eq!(ModelSelection::parse("none").unwrap(), ModelSelection::None);
        assert_eq!(
            ModelSelection::parse("default").unwrap(),
            ModelSelection::Default
        );
        assert_eq!(ModelSelection::parse("all").unwrap(), ModelSelection::All);
    }

    #[test]
    fn an_unknown_selection_names_the_three_accepted_values() {
        let error = ModelSelection::parse("everything").unwrap_err().to_string();
        assert!(error.contains("unknown model selection"), "{error}");
        assert!(error.contains("none, default or all"), "{error}");
    }
}
