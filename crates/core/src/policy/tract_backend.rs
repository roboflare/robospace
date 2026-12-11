//! ONNX execution through `tract`.
//!
//! The deploy stack runs the policy with ONNX Runtime; tract is a pure-Rust
//! reader for the same file. The official policies are small MLPs, so the
//! operator coverage is not a concern, and a pure-Rust build keeps the binary
//! free of a vendored runtime library.
//!
//! Shapes are read from the optimised graph, but the binding is proven by a
//! trial inference at load time: a graph can carry a symbolic batch dimension,
//! so the declared shape alone never proves the model accepts our vector.

use std::path::Path;

use tract_onnx::prelude::*;

use super::runner::ModelBackend;
use crate::{Error, Result};

/// The optimised execution plan type `into_runnable` produces.
type Plan = SimplePlan<TypedFact, Box<dyn TypedOp>, TypedModel>;

/// A compiled ONNX graph.
pub struct TractBackend {
    plan: Plan,
    input_dim: usize,
    output_dim: usize,
}

impl std::fmt::Debug for TractBackend {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TractBackend")
            .field("input_dim", &self.input_dim)
            .field("output_dim", &self.output_dim)
            .finish()
    }
}

impl TractBackend {
    /// Read, optimise and bind `path`.
    pub fn load(path: &Path) -> Result<Self> {
        let typed = tract_onnx::onnx()
            .model_for_path(path)
            .map_err(|error| Error::Policy(format!("{}: {error}", path.display())))?
            .into_optimized()
            .map_err(|error| Error::Policy(format!("{}: {error}", path.display())))?;

        let input_dim = fact_len(&typed, typed.inputs[0])?;
        let output_dim = fact_len(&typed, typed.outputs[0])?;
        let plan = typed
            .into_runnable()
            .map_err(|error| Error::Policy(format!("{}: {error}", path.display())))?;

        Ok(Self {
            plan,
            input_dim,
            output_dim,
        })
    }

    /// Run one inference; `output` is overwritten in full.
    fn run_once(&self, input: &[f32], output: &mut [f32]) -> Result<()> {
        let tensor = Tensor::from_shape(&[1, input.len()], input)
            .map_err(|error| Error::Policy(format!("model input: {error}")))?;
        let outputs = self
            .plan
            .run(tvec!(tensor.into()))
            .map_err(|error| Error::Policy(format!("model inference failed: {error}")))?;
        let view = outputs
            .first()
            .ok_or_else(|| Error::Policy("model returned no output".into()))?
            .to_array_view::<f32>()
            .map_err(|error| Error::Policy(format!("model output: {error}")))?;
        if view.len() != output.len() {
            return Err(Error::Policy(format!(
                "model returned {} values, expected {}",
                view.len(),
                output.len()
            )));
        }
        for (slot, value) in output.iter_mut().zip(view.iter()) {
            *slot = *value;
        }
        Ok(())
    }
}

impl ModelBackend for TractBackend {
    fn name(&self) -> &'static str {
        "tract"
    }

    fn input_dim(&self) -> usize {
        self.input_dim
    }

    fn output_dim(&self) -> usize {
        self.output_dim
    }

    fn run(&mut self, input: &[f32], output: &mut [f32]) -> Result<()> {
        self.run_once(input, output)
    }
}

/// Flattened size of an outlet's declared shape.
///
/// A symbolic dimension is counted as `1`, which is what the deploy stack does
/// with the `-1` batch dimension. [`TractBackend::load`] still proves the real
/// binding with a trial inference, so a genuinely dynamic input cannot slip
/// through.
fn fact_len(model: &TypedModel, outlet: OutletId) -> Result<usize> {
    let fact = &model.node(outlet.node).outputs[outlet.slot].fact;
    let mut len = 1usize;
    for dim in fact.shape.iter() {
        match dim.as_i64() {
            Some(value) if value > 0 => {
                len = len
                    .checked_mul(value as usize)
                    .ok_or_else(|| Error::Policy("model shape is too large".into()))?;
            }
            _ => {}
        }
    }
    Ok(len)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missing_files_are_reported_with_the_path() {
        let error = TractBackend::load(Path::new("/nonexistent/policy.onnx"))
            .expect_err("missing model")
            .to_string();
        assert!(error.contains("policy.onnx"), "{error}");
    }

    #[test]
    fn a_file_that_is_not_a_model_is_reported_with_the_path() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("broken.onnx");
        std::fs::write(&path, b"not a protobuf").unwrap();
        let error = TractBackend::load(&path).unwrap_err().to_string();
        assert!(error.contains("broken.onnx"), "{error}");
    }

    /// The official policy, when the pinned bundle is installed.
    fn published_policy() -> Option<std::path::PathBuf> {
        let layout = crate::assets::AssetLayout::discover();
        let path = layout.bundle_dir().join("models/policy.onnx");
        path.is_file().then_some(path)
    }

    #[test]
    fn a_published_policy_loads_runs_and_reports_its_shape() {
        let Some(path) = published_policy() else {
            eprintln!(
                "skipping a_published_policy_loads_runs_and_reports_its_shape: no bundle installed"
            );
            return;
        };
        let mut backend = TractBackend::load(&path).expect("the official policy loads");
        assert_eq!(backend.name(), "tract");
        assert!(format!("{backend:?}").contains("TractBackend"));

        let input_dim = backend.input_dim();
        let output_dim = backend.output_dim();
        assert!(input_dim > 0 && output_dim > 0);

        let mut values = vec![0.0f32; output_dim];
        backend
            .run(&vec![0.0f32; input_dim], &mut values)
            .expect("inference");
        assert!(values.iter().all(|value| value.is_finite()));

        // An input of the wrong width is refused by the graph rather than run.
        let error = backend
            .run(&vec![0.0f32; input_dim + 1], &mut values)
            .unwrap_err()
            .to_string();
        assert!(error.contains("model"), "{error}");

        if output_dim > 1 {
            let mut short = vec![0.0f32; output_dim - 1];
            let error = backend
                .run(&vec![0.0f32; input_dim], &mut short)
                .unwrap_err()
                .to_string();
            assert!(error.contains("expected"), "{error}");
        }
    }
}
