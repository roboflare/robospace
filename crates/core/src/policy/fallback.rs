//! Policy resolution: user request, official fallback, standing controller.
//!
//! A run must never silently execute something other than what was asked for,
//! and it must never feed a model the wrong observation size. So resolution is
//! an explicit chain, every step is validated before it is accepted, and the
//! outcome carries both its provenance ([`PolicySource`]) and, when a candidate
//! was skipped, the reason.
//!
//! ```text
//! --policy / config policy.model
//!        └─ unusable ─→ configs/default.yaml + models/policy.onnx
//!                            └─ unusable ─→ StandController
//! ```
//!
//! `--no-fallback` turns every degradation into an error with a command that
//! fixes it, which is what CI and reproducibility runs need.

use std::path::{Path, PathBuf};

use crate::assets::{AssetLayout, FALLBACK_MODEL, FALLBACK_SPEC, sha256_hex};
use crate::config::PolicySpec;
use crate::protocol::{PolicySource, PolicyState};
use crate::{Error, JOINT_COUNT, Result};

use super::runner::PolicyRunner;

/// What the user asked for.
#[derive(Debug, Clone, PartialEq)]
pub struct PolicyRequest {
    /// `--policy`: a spec YAML or an `.onnx` model.
    pub policy: Option<PathBuf>,
    /// `--spec`: a spec name inside the asset cache.
    pub spec: Option<String>,
    /// `policy.model` from the configuration file.
    pub model: Option<String>,
    /// Model index inside a multi-model spec.
    pub index: usize,
    /// `--no-fallback`: fail instead of degrading.
    pub no_fallback: bool,
    /// `policy.fallback.enabled` from the configuration file.
    pub fallback_enabled: bool,
}

impl Default for PolicyRequest {
    fn default() -> Self {
        Self {
            policy: None,
            spec: None,
            model: None,
            index: 0,
            no_fallback: false,
            fallback_enabled: true,
        }
    }
}

/// A policy that passed every check and is ready to run.
#[derive(Debug)]
pub struct ResolvedPolicy {
    pub source: PolicySource,
    pub spec: PolicySpec,
    /// File stem of the spec, e.g. `default`.
    pub spec_name: String,
    pub spec_path: PathBuf,
    /// File name of the model, e.g. `policy.onnx`.
    pub model_name: String,
    pub model_path: PathBuf,
    /// Lower-case hex SHA-256 of the model file.
    pub sha256: String,
    /// Why a higher candidate was skipped, when this is a degraded choice.
    pub reason: Option<String>,
    pub runner: PolicyRunner,
}

/// The standing controller, with the spec that supplies its gains.
#[derive(Debug)]
pub struct StandFallback {
    pub spec: PolicySpec,
    pub spec_name: String,
    pub spec_path: PathBuf,
    pub reason: String,
}

/// Outcome of [`resolve`].
#[derive(Debug)]
pub enum Resolution {
    Policy(Box<ResolvedPolicy>),
    Stand(Box<StandFallback>),
}

impl Resolution {
    pub fn source(&self) -> PolicySource {
        match self {
            Resolution::Policy(policy) => policy.source,
            Resolution::Stand(_) => PolicySource::Stand,
        }
    }

    /// The spec that supplies gains, limits and the default pose.
    pub fn spec(&self) -> &PolicySpec {
        match self {
            Resolution::Policy(policy) => &policy.spec,
            Resolution::Stand(fallback) => &fallback.spec,
        }
    }

    pub fn spec_path(&self) -> &Path {
        match self {
            Resolution::Policy(policy) => &policy.spec_path,
            Resolution::Stand(fallback) => &fallback.spec_path,
        }
    }

    /// The runner, when a neural policy is actually running.
    pub fn into_runner(self) -> Option<PolicyRunner> {
        match self {
            Resolution::Policy(policy) => Some(policy.runner),
            Resolution::Stand(_) => None,
        }
    }

    /// Provenance for the snapshot and the run report.
    pub fn state(&self) -> PolicyState {
        match self {
            Resolution::Policy(policy) => PolicyState {
                source: policy.source,
                spec: policy.spec_name.clone(),
                model: policy.model_name.clone(),
                sha256: Some(policy.sha256.clone()),
                fallback_reason: policy.reason.clone(),
                inference_hz: 1.0 / policy.runner.period(),
                obs_dim: policy.runner.obs_dim(),
                action_dim: policy.runner.action_dim(),
            },
            Resolution::Stand(fallback) => PolicyState {
                source: PolicySource::Stand,
                spec: fallback.spec_name.clone(),
                model: String::new(),
                sha256: None,
                fallback_reason: Some(fallback.reason.clone()),
                inference_hz: 0.0,
                obs_dim: 0,
                action_dim: JOINT_COUNT,
            },
        }
    }
}

/// Builds a runner for `(spec, index, model path)`.
type BackendLoader<'a> = dyn Fn(&PolicySpec, usize, &Path) -> Result<PolicyRunner> + 'a;

/// Why a candidate could not be used.
enum Failure {
    /// A usage error (bad index): report it instead of degrading.
    Fatal(Error),
    /// The candidate is unusable: try the next one.
    Unusable(Error),
}

impl Failure {
    fn error(self) -> Error {
        match self {
            Failure::Fatal(error) | Failure::Unusable(error) => error,
        }
    }

    fn is_fatal(&self) -> bool {
        matches!(self, Failure::Fatal(_))
    }
}

/// Resolve the policy chain against the asset cache.
pub fn resolve(request: &PolicyRequest, layout: &AssetLayout) -> Result<Resolution> {
    resolve_with(request, layout, &bind_tract)
}

/// [`resolve`] with an injectable backend, so the chain is testable without a
/// real ONNX file.
pub fn resolve_with(
    request: &PolicyRequest,
    layout: &AssetLayout,
    loader: &BackendLoader<'_>,
) -> Result<Resolution> {
    let allow_fallback = request.fallback_enabled && !request.no_fallback;

    let mut reason = None;
    if let Some(candidate) = user_candidate(request, layout)? {
        match load_candidate(&candidate, request.index, layout, loader) {
            Ok(policy) => return Ok(Resolution::Policy(Box::new(policy))),
            Err(failure) if failure.is_fatal() || !allow_fallback => {
                return Err(with_fix(failure.error()));
            }
            Err(failure) => {
                reason = Some(format!(
                    "the requested policy is unusable: {}",
                    failure.error()
                ));
            }
        }
    }

    match load_candidate(&official_candidate(layout)?, request.index, layout, loader) {
        Ok(mut policy) => {
            policy.source = PolicySource::OfficialFallback;
            policy.reason = reason;
            Ok(Resolution::Policy(Box::new(policy)))
        }
        Err(failure) if failure.is_fatal() || !allow_fallback => Err(with_fix(failure.error())),
        Err(failure) => {
            let error = failure.error();
            let reason = match reason {
                Some(reason) => format!("{reason}; {error}"),
                None => format!("the official policy is unusable: {error}"),
            };
            stand(layout, reason)
        }
    }
}

/// One policy under consideration.
struct Candidate {
    spec_path: PathBuf,
    /// Model file or name; `None` means the spec's own `model_names[index]`.
    model: Option<PathBuf>,
}

fn user_candidate(request: &PolicyRequest, layout: &AssetLayout) -> Result<Option<Candidate>> {
    if let Some(path) = &request.policy {
        if looks_like_model(path) {
            let name = file_name(path);
            let spec_path = spec_for_model(&name, layout);
            return Ok(Some(Candidate {
                spec_path,
                model: Some(path.clone()),
            }));
        }
        return Ok(Some(Candidate {
            spec_path: path.clone(),
            model: request.model.as_ref().map(PathBuf::from),
        }));
    }

    if let Some(name) = &request.spec {
        let spec_path = spec_in_bundle(name, layout)?;
        return Ok(Some(Candidate {
            spec_path,
            model: request.model.as_ref().map(PathBuf::from),
        }));
    }

    if let Some(model) = &request.model {
        let spec_path = spec_for_model(model, layout);
        return Ok(Some(Candidate {
            spec_path,
            model: Some(PathBuf::from(model)),
        }));
    }

    Ok(None)
}

fn official_candidate(layout: &AssetLayout) -> Result<Candidate> {
    let spec_path = layout.config(FALLBACK_SPEC).ok_or_else(|| {
        Error::Asset(format!(
            "no asset bundle under {}; run `robospace assets fetch rpo`",
            layout.root().display()
        ))
    })?;
    Ok(Candidate {
        spec_path,
        model: Some(PathBuf::from(FALLBACK_MODEL)),
    })
}

fn load_candidate(
    candidate: &Candidate,
    index: usize,
    layout: &AssetLayout,
    loader: &BackendLoader<'_>,
) -> std::result::Result<ResolvedPolicy, Failure> {
    let spec = PolicySpec::load(&candidate.spec_path).map_err(Failure::Unusable)?;
    if spec.requires_depth() {
        return Err(Failure::Unusable(Error::Policy(format!(
            "{} needs a depth stream, which this simulator does not provide",
            candidate.spec_path.display()
        ))));
    }

    let declared = spec.params().model_names.get(index).ok_or_else(|| {
        Failure::Fatal(Error::Policy(format!(
            "{} declares {} model(s), index {index} is out of range",
            candidate.spec_path.display(),
            spec.params().model_names.len()
        )))
    })?;
    let requested = candidate
        .model
        .clone()
        .unwrap_or_else(|| PathBuf::from(declared));
    let model_path =
        resolve_model(&candidate.spec_path, &requested, layout).map_err(Failure::Unusable)?;

    let bytes = std::fs::read(&model_path)
        .map_err(|error| Failure::Unusable(Error::io(&model_path, error)))?;
    let sha256 = sha256_hex(&bytes);
    let runner = loader(&spec, index, &model_path).map_err(Failure::Unusable)?;

    Ok(ResolvedPolicy {
        source: PolicySource::User,
        spec,
        spec_name: file_stem(&candidate.spec_path),
        spec_path: candidate.spec_path.clone(),
        model_name: file_name(&model_path),
        model_path,
        sha256,
        reason: None,
        runner,
    })
}

/// Find the model file: absolute and relative paths win, then the `models/`
/// directory beside the spec, then the active bundle.
fn resolve_model(spec_path: &Path, requested: &Path, layout: &AssetLayout) -> Result<PathBuf> {
    if requested.is_absolute() {
        return Ok(requested.to_path_buf());
    }
    if requested.components().count() > 1 {
        return Ok(requested.to_path_buf());
    }

    if let Some(root) = spec_path.parent().and_then(Path::parent) {
        let path = root.join("models").join(requested);
        if path.is_file() {
            return Ok(path);
        }
    }
    if let Some(path) = layout.model(&file_name(requested)) {
        if path.is_file() {
            return Ok(path);
        }
    }
    Err(Error::Asset(format!(
        "model `{}` is missing (looked next to {} and in the asset cache); run `robospace assets \
         fetch rpo`",
        requested.display(),
        spec_path.display()
    )))
}

/// Spec name inside the bundle: `amp` and `amp.yaml` both mean `amp`.
fn spec_in_bundle(name: &str, layout: &AssetLayout) -> Result<PathBuf> {
    let file = if name.ends_with(".yaml") || name.ends_with(".yml") {
        name.to_string()
    } else {
        format!("{name}.yaml")
    };
    layout.config(&file).ok_or_else(|| {
        Error::Asset(format!(
            "no asset bundle under {}; run `robospace assets fetch rpo`",
            layout.root().display()
        ))
    })
}

/// The spec that names `model`, so `--policy policy_amp.onnx` finds `amp.yaml`.
///
/// `policy.onnx` is listed by several configs (`default`, `getup`,
/// `beyondmimic`), so the default spec is checked first: a bare model name
/// means the default policy, not whichever config sorts first.
fn spec_for_model(model: &str, layout: &AssetLayout) -> PathBuf {
    if let Some(active) = layout.active() {
        let configs = active.join("configs");
        if let Some(default) = layout.config(FALLBACK_SPEC) {
            if PolicySpec::load(&default)
                .is_ok_and(|spec| spec.params().model_names.iter().any(|name| name == model))
            {
                return default;
            }
        }
        if let Ok(entries) = std::fs::read_dir(&configs) {
            let mut names: Vec<PathBuf> = entries
                .filter_map(|entry| entry.ok())
                .map(|entry| entry.path())
                .filter(|path| path.extension().is_some_and(|ext| ext == "yaml"))
                .collect();
            names.sort();
            for path in names {
                let Ok(spec) = PolicySpec::load(&path) else {
                    continue;
                };
                if spec.params().model_names.iter().any(|name| name == model) {
                    return path;
                }
            }
        }
    }
    layout
        .config(FALLBACK_SPEC)
        .unwrap_or_else(|| PathBuf::from(FALLBACK_SPEC))
}

fn stand(layout: &AssetLayout, reason: String) -> Result<Resolution> {
    let spec_path = layout.config(FALLBACK_SPEC).ok_or_else(|| {
        Error::Asset(format!(
            "no asset bundle under {}; run `robospace assets fetch rpo`",
            layout.root().display()
        ))
    })?;
    let spec = PolicySpec::load(&spec_path)?;
    Ok(Resolution::Stand(Box::new(StandFallback {
        spec,
        spec_name: "stand".to_string(),
        spec_path,
        reason,
    })))
}

/// Attach the deploy stack's remediation hint to a fatal resolution error.
fn with_fix(error: Error) -> Error {
    Error::Policy(format!(
        "{error}\nfix: run `robospace assets fetch rpo` to restore the official policy, or pass \
         `--policy <spec.yaml>` / `--policy <model.onnx>`"
    ))
}

fn looks_like_model(path: &Path) -> bool {
    path.extension()
        .and_then(|extension| extension.to_str())
        .is_some_and(|extension| extension.eq_ignore_ascii_case("onnx"))
}

fn file_name(path: &Path) -> String {
    path.file_name()
        .map(|name| name.to_string_lossy().into_owned())
        .unwrap_or_else(|| path.to_string_lossy().into_owned())
}

fn file_stem(path: &Path) -> String {
    path.file_stem()
        .map(|name| name.to_string_lossy().into_owned())
        .unwrap_or_else(|| file_name(path))
}

/// Bind a real ONNX graph through tract.
fn bind_tract(spec: &PolicySpec, index: usize, path: &Path) -> Result<PolicyRunner> {
    #[cfg(feature = "policy")]
    {
        let backend = super::tract_backend::TractBackend::load(path)?;
        PolicyRunner::load(spec, index, Box::new(backend))
    }
    #[cfg(not(feature = "policy"))]
    {
        let _ = (spec, index, path);
        Err(Error::Policy(
            "this build has no ONNX runtime; rebuild with `--features policy`".into(),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assets::manifest;
    use crate::policy::runner::ModelBackend;

    /// A backend that accepts anything and returns zeros.
    struct ZeroBackend {
        input_dim: usize,
    }

    impl ModelBackend for ZeroBackend {
        fn name(&self) -> &'static str {
            "zero"
        }
        fn input_dim(&self) -> usize {
            self.input_dim
        }
        fn output_dim(&self) -> usize {
            JOINT_COUNT
        }
        fn run(&mut self, _: &[f32], output: &mut [f32]) -> Result<()> {
            output.fill(0.0);
            Ok(())
        }
    }

    fn loader(spec: &PolicySpec, index: usize, _path: &Path) -> Result<PolicyRunner> {
        let dim = spec.params().obs_dim(index)?;
        PolicyRunner::load(spec, index, Box::new(ZeroBackend { input_dim: dim }))
    }

    fn scratch(name: &str) -> PathBuf {
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let root = std::env::temp_dir().join(format!("robospace-fallback-{name}-{nanos}"));
        std::fs::create_dir_all(root.join(manifest::BUNDLE_ID)).unwrap();
        root
    }

    fn spec_yaml() -> String {
        let zeros = vec!["0.0".to_string(); JOINT_COUNT].join(", ");
        let ones = vec!["100.0".to_string(); JOINT_COUNT].join(", ");
        let permutation = (0..JOINT_COUNT)
            .map(|index| index.to_string())
            .collect::<Vec<_>>()
            .join(", ");
        let limits = (0..JOINT_COUNT)
            .flat_map(|_| ["-3.14".to_string(), "3.14".to_string()])
            .collect::<Vec<_>>()
            .join(", ");
        format!(
            r#"
inference_node:
  ros__parameters:
    model_names: ["policy.onnx"]
    obs_layouts: ["ang_vel:3, gravity_b:3, cmd_vel:3, dof_pos:23, dof_vel:23, last_action:23"]
    frame_stacks: [10]
    obs_stack_orders: ["frame_major"]
    dt: 0.004
    decimation: 5
    action_scale: [0.25]
    usd2urdf: [{permutation}]
    clip_cmd: [-0.4, 0.6, -0.4, 0.4, -0.8, 0.8]
    joint_default_angle: [{zeros}]
    kp: [{ones}]
    kd: [{zeros}]
    joint_limits: [{limits}]
"#
        )
    }

    /// A bundle with the official spec and model; `model` controls the latter.
    fn bundle(name: &str, model: bool) -> (PathBuf, AssetLayout) {
        let root = scratch(name);
        let bundle = root.join(manifest::BUNDLE_ID);
        std::fs::create_dir_all(bundle.join("configs")).unwrap();
        std::fs::create_dir_all(bundle.join("models")).unwrap();
        std::fs::write(bundle.join("configs").join(FALLBACK_SPEC), spec_yaml()).unwrap();
        if model {
            std::fs::write(bundle.join("models").join(FALLBACK_MODEL), b"onnx").unwrap();
        }
        (root.clone(), AssetLayout::at(&root))
    }

    #[test]
    fn no_request_runs_the_official_fallback() {
        let (root, layout) = bundle("official", true);
        let resolution = resolve_with(&PolicyRequest::default(), &layout, &loader).unwrap();
        assert_eq!(resolution.source(), PolicySource::OfficialFallback);
        let state = resolution.state();
        assert_eq!(state.spec, "default");
        assert_eq!(state.model, FALLBACK_MODEL);
        assert!(state.sha256.is_some());
        assert!(state.fallback_reason.is_none());
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn an_explicit_spec_is_labelled_as_the_user_policy() {
        let (root, layout) = bundle("user", true);
        let request = PolicyRequest {
            spec: Some("default".to_string()),
            ..PolicyRequest::default()
        };
        let resolution = resolve_with(&request, &layout, &loader).unwrap();
        assert_eq!(resolution.source(), PolicySource::User);
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn a_missing_model_degrades_to_standing() {
        let (root, layout) = bundle("missing-model", false);
        let resolution = resolve_with(&PolicyRequest::default(), &layout, &loader).unwrap();
        assert_eq!(resolution.source(), PolicySource::Stand);
        let state = resolution.state();
        assert_eq!(state.spec, "stand");
        assert!(state.sha256.is_none());
        let reason = state.fallback_reason.expect("reason");
        assert!(reason.contains(FALLBACK_MODEL), "{reason}");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn no_fallback_turns_the_degradation_into_an_error() {
        let (root, layout) = bundle("no-fallback", false);
        let request = PolicyRequest {
            no_fallback: true,
            ..PolicyRequest::default()
        };
        let error = resolve_with(&request, &layout, &loader)
            .expect_err("must fail")
            .to_string();
        assert!(error.contains("fix:"), "{error}");
        assert!(error.contains("assets fetch"), "{error}");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn a_broken_user_policy_still_uses_the_official_model() {
        let (root, layout) = bundle("broken-user", true);
        let request = PolicyRequest {
            policy: Some(root.join("nope.yaml")),
            ..PolicyRequest::default()
        };
        let resolution = resolve_with(&request, &layout, &loader).unwrap();
        assert_eq!(resolution.source(), PolicySource::OfficialFallback);
        let reason = resolution.state().fallback_reason.expect("reason");
        assert!(reason.contains("nope.yaml"), "{reason}");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn a_broken_user_policy_fails_when_fallback_is_off() {
        let (root, layout) = bundle("broken-strict", true);
        let request = PolicyRequest {
            policy: Some(root.join("nope.yaml")),
            no_fallback: true,
            ..PolicyRequest::default()
        };
        assert!(resolve_with(&request, &layout, &loader).is_err());
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn a_model_path_selects_the_spec_that_declares_it() {
        let (root, layout) = bundle("model-first", true);
        // Several configs list `policy.onnx`; one that sorts before `default`
        // must not steal it.
        std::fs::write(
            root.join(manifest::BUNDLE_ID)
                .join("configs")
                .join("aaa.yaml"),
            spec_yaml(),
        )
        .unwrap();
        let request = PolicyRequest {
            policy: Some(PathBuf::from("policy.onnx")),
            ..PolicyRequest::default()
        };
        let resolution = resolve_with(&request, &layout, &loader).unwrap();
        assert_eq!(resolution.source(), PolicySource::User);
        assert_eq!(resolution.state().spec, "default");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn an_out_of_range_model_index_is_reported() {
        let (root, layout) = bundle("index", true);
        let request = PolicyRequest {
            index: 3,
            ..PolicyRequest::default()
        };
        let error = resolve_with(&request, &layout, &loader)
            .expect_err("index must be checked")
            .to_string();
        assert!(error.contains("index 3"), "{error}");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn without_a_bundle_there_is_nothing_to_stand_with() {
        let root = std::env::temp_dir().join(format!("robospace-empty-{}", std::process::id()));
        let layout = AssetLayout::at(&root);
        let error = resolve_with(&PolicyRequest::default(), &layout, &loader)
            .expect_err("no bundle")
            .to_string();
        assert!(error.contains("assets fetch"), "{error}");
    }

    #[test]
    fn a_resolved_policy_exposes_its_runner() {
        let (root, layout) = bundle("runner", true);
        let resolution = resolve_with(&PolicyRequest::default(), &layout, &loader).unwrap();
        assert!(resolution.spec_path().ends_with("default.yaml"));
        let runner = resolution.into_runner().expect("a policy has a runner");
        assert!(format!("{runner:?}").contains("zero"));
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn the_standing_fallback_has_no_runner() {
        let (root, layout) = bundle("stand-runner", false);
        let resolution = resolve_with(&PolicyRequest::default(), &layout, &loader).unwrap();
        assert!(resolution.into_runner().is_none());
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn a_spec_name_with_an_extension_is_accepted() {
        let (root, layout) = bundle("spec-ext", true);
        let request = PolicyRequest {
            spec: Some("default.yaml".to_string()),
            ..PolicyRequest::default()
        };
        let resolution = resolve_with(&request, &layout, &loader).unwrap();
        assert_eq!(resolution.source(), PolicySource::User);
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn a_bare_model_name_selects_the_spec_that_declares_it() {
        let (root, layout) = bundle("model-name", true);
        let request = PolicyRequest {
            model: Some("policy.onnx".to_string()),
            ..PolicyRequest::default()
        };
        let resolution = resolve_with(&request, &layout, &loader).unwrap();
        assert_eq!(resolution.source(), PolicySource::User);
        assert_eq!(resolution.state().spec, "default");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn a_model_listed_by_a_secondary_spec_is_found() {
        let (root, layout) = bundle("secondary", true);
        let bundle_dir = root.join(manifest::BUNDLE_ID);
        std::fs::write(
            bundle_dir.join("configs").join("bbb.yaml"),
            spec_yaml().replace("policy.onnx", "extra.onnx"),
        )
        .unwrap();
        std::fs::write(bundle_dir.join("models").join("extra.onnx"), b"onnx").unwrap();

        let request = PolicyRequest {
            policy: Some(PathBuf::from("extra.onnx")),
            ..PolicyRequest::default()
        };
        let resolution = resolve_with(&request, &layout, &loader).unwrap();
        assert_eq!(resolution.state().spec, "bbb");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn a_broken_config_is_skipped_while_looking_for_a_model() {
        let (root, layout) = bundle("broken-config", true);
        let bundle_dir = root.join(manifest::BUNDLE_ID);
        std::fs::write(bundle_dir.join("configs").join("aaa.yaml"), "not: [a spec").unwrap();

        let request = PolicyRequest {
            model: Some("policy.onnx".to_string()),
            ..PolicyRequest::default()
        };
        let resolution = resolve_with(&request, &layout, &loader).unwrap();
        assert_eq!(resolution.state().spec, "default");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn an_unknown_model_degrades_through_the_default_spec() {
        let (root, layout) = bundle("unknown-model", true);
        let request = PolicyRequest {
            model: Some("nope.onnx".to_string()),
            ..PolicyRequest::default()
        };
        let resolution = resolve_with(&request, &layout, &loader).unwrap();
        assert_eq!(resolution.source(), PolicySource::OfficialFallback);
        let reason = resolution.state().fallback_reason.expect("reason");
        assert!(reason.contains("nope.onnx"), "{reason}");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn a_depth_spec_is_refused_and_explained() {
        let (root, layout) = bundle("depth", true);
        let bundle_dir = root.join(manifest::BUNDLE_ID);
        let yaml = spec_yaml().replace(
            "model_names: [\"policy.onnx\"]",
            "model_names: [\"policy.onnx\"]\n    use_depth: true\n    perception_obs_topic: \"/depth\"",
        );
        std::fs::write(bundle_dir.join("configs").join("depth.yaml"), yaml).unwrap();

        let request = PolicyRequest {
            spec: Some("depth".to_string()),
            ..PolicyRequest::default()
        };
        let resolution = resolve_with(&request, &layout, &loader).unwrap();
        assert_eq!(resolution.source(), PolicySource::OfficialFallback);
        let reason = resolution.state().fallback_reason.expect("reason");
        assert!(reason.contains("depth"), "{reason}");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn a_model_path_outside_the_bundle_is_read_directly() {
        let (root, layout) = bundle("outside", true);
        let dir = root.join("elsewhere");
        std::fs::create_dir_all(&dir).unwrap();
        let model = dir.join("policy.onnx");
        std::fs::write(&model, b"onnx").unwrap();

        let request = PolicyRequest {
            policy: Some(model),
            ..PolicyRequest::default()
        };
        let resolution = resolve_with(&request, &layout, &loader).unwrap();
        assert_eq!(resolution.source(), PolicySource::User);
        assert_eq!(resolution.state().model, "policy.onnx");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn a_multi_component_model_path_is_used_as_given() {
        let (root, layout) = bundle("relative-model", true);
        let request = PolicyRequest {
            policy: Some(PathBuf::from("models/policy.onnx")),
            ..PolicyRequest::default()
        };
        let resolution = resolve_with(&request, &layout, &loader).unwrap();
        // The path is relative to the process, not the bundle, so it is missing
        // and the official model takes over.
        assert_eq!(resolution.source(), PolicySource::OfficialFallback);
        let reason = resolution.state().fallback_reason.expect("reason");
        assert!(reason.contains("models/policy.onnx"), "{reason}");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn a_model_is_found_in_the_active_bundle_when_the_spec_has_none() {
        let (root, layout) = bundle("cache-model", true);
        let elsewhere = root.join("outside");
        std::fs::create_dir_all(&elsewhere).unwrap();
        let spec = elsewhere.join("custom.yaml");
        std::fs::write(&spec, spec_yaml()).unwrap();

        let request = PolicyRequest {
            policy: Some(spec),
            ..PolicyRequest::default()
        };
        let resolution = resolve_with(&request, &layout, &loader).unwrap();
        assert_eq!(resolution.source(), PolicySource::User);
        assert_eq!(resolution.state().spec, "custom");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn both_broken_candidates_appear_in_the_reason() {
        let (root, layout) = bundle("double-broken", false);
        let request = PolicyRequest {
            policy: Some(root.join("nope.yaml")),
            ..PolicyRequest::default()
        };
        let resolution = resolve_with(&request, &layout, &loader).unwrap();
        assert_eq!(resolution.source(), PolicySource::Stand);
        let reason = resolution.state().fallback_reason.expect("reason");
        assert!(reason.contains("nope.yaml"), "{reason}");
        assert!(reason.contains(FALLBACK_MODEL), "{reason}");
        std::fs::remove_dir_all(root).ok();
    }

    #[test]
    fn a_spec_name_without_a_bundle_is_reported() {
        let root = crate::assets::tests_support::scratch("fallback-empty");
        let layout = AssetLayout::at(&root);
        let request = PolicyRequest {
            spec: Some("default".to_string()),
            ..PolicyRequest::default()
        };
        let error = resolve_with(&request, &layout, &loader)
            .unwrap_err()
            .to_string();
        assert!(error.contains("assets fetch"), "{error}");
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn a_path_without_a_file_name_falls_back_to_the_whole_path() {
        assert_eq!(file_name(Path::new("/")), "/");
        assert_eq!(file_stem(Path::new("/")), "/");
        assert_eq!(file_name(Path::new("/tmp/x.onnx")), "x.onnx");
        assert_eq!(file_stem(Path::new("/tmp/x.onnx")), "x");
    }
}
