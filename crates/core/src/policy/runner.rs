//! Policy execution: observation assembly, inference and action shaping.
//!
//! The arithmetic here mirrors `inference_node.cpp` exactly, because a policy
//! that is fed a slightly different vector still produces plausible motion:
//!
//! 1. assemble the observation and run the network;
//! 2. `out = action_rescale · clamp(raw, ±clip_actions)`, kept in model order —
//!    this is also the `last_action` observation of the next tick;
//! 3. `act[usd2urdf[i]] = out[i] · action_scale + joint_default_angle`;
//! 4. `last_act = α · act + (1 − α) · last_act`, with α ramped over 0.25 s with
//!    a smoothstep when a policy starts or is switched.

use crate::config::PolicySpec;
use crate::protocol::{JointState, Pose};
use crate::{Error, JOINT_COUNT, Result};

use super::motion::MotionClip;
use super::obs::{ObsAssembler, ObsInputs};

/// Duration of the smoothstep ramp applied when a policy starts or is switched.
pub const TRANSITION_SECONDS: f32 = 0.25;

/// One ONNX runtime.
///
/// `tract` is the default; the trait exists so an ONNX Runtime backend can be
/// dropped in without touching the action shaping.
///
/// `Send` is part of the contract: the engine owns the runner and the web
/// server steps it on its own thread, so a backend that cannot move between
/// threads would pin the whole simulator to one.
pub trait ModelBackend: Send {
    fn name(&self) -> &'static str;
    /// Flattened input size the graph declares.
    fn input_dim(&self) -> usize;
    /// Flattened output size the graph declares.
    fn output_dim(&self) -> usize;
    /// Run one inference; `output` is overwritten in full.
    fn run(&mut self, input: &[f32], output: &mut [f32]) -> Result<()>;
}

/// A bound policy: one model of a spec plus its action state.
pub struct PolicyRunner {
    backend: Box<dyn ModelBackend>,
    assembler: ObsAssembler,
    usd2urdf: [usize; JOINT_COUNT],
    action_scale: [f32; JOINT_COUNT],
    default_angle: [f32; JOINT_COUNT],
    clip_actions: f32,
    action_rescale: f32,
    act_alpha: f32,
    gravity_z_upper: f32,
    period: f32,
    /// Raw network output, model order.
    raw: [f32; JOINT_COUNT],
    /// Rescaled and clipped output, model order; the next `last_action`.
    last_action: [f32; JOINT_COUNT],
    /// Unsmoothed targets, joint order.
    act: [f32; JOINT_COUNT],
    /// Smoothed targets, joint order; what the PD loop receives.
    last_act: [f32; JOINT_COUNT],
    transition_elapsed: f32,
    motion: Option<MotionClip>,
    motion_frame: usize,
    /// Clip time consumed so far, seconds.
    motion_clock: f32,
}

impl std::fmt::Debug for PolicyRunner {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PolicyRunner")
            .field("backend", &self.backend.name())
            .field("obs_dim", &self.assembler.input_dim())
            .field("period", &self.period)
            .finish()
    }
}

impl PolicyRunner {
    /// Bind `backend` to model `index` of `spec`.    ///
    /// The observation size and the action size are checked before the run
    /// starts: a model that expects 780 values must never be fed 234.
    pub fn load(
        spec: &PolicySpec,
        index: usize,
        mut backend: Box<dyn ModelBackend>,
    ) -> Result<Self> {
        let params = spec.params();
        let assembler = ObsAssembler::new(spec, index)?;
        let expected = assembler.input_dim();
        let frame_dim = assembler.frame_dim();
        let frames = params.frame_stack_for(index)?;

        if backend.input_dim() != expected {
            return Err(Error::Policy(format!(
                "model expects {} observation values, but the spec stacks {frame_dim} × {frames} = \
                 {expected}",
                backend.input_dim()
            )));
        }
        if backend.output_dim() != JOINT_COUNT {
            return Err(Error::Policy(format!(
                "model produces {} action values, expected {JOINT_COUNT}",
                backend.output_dim()
            )));
        }

        // A declared shape can carry a symbolic batch dimension, so prove the
        // binding with a real inference before the run depends on it.
        let mut probe = [0.0f32; JOINT_COUNT];
        backend.run(&vec![0.0; expected], &mut probe)?;

        let default_angle = params.default_angle()?;
        Ok(Self {
            backend,
            assembler,
            usd2urdf: params
                .usd2urdf
                .as_slice()
                .try_into()
                .map_err(|_| Error::Config("usd2urdf must have 23 entries".into()))?,
            action_scale: params.action_scale()?,
            default_angle,
            clip_actions: params.clip_actions,
            action_rescale: params.action_rescale,
            act_alpha: params.act_alpha,
            gravity_z_upper: params.gravity_z_upper,
            period: params.inference_period() as f32,
            raw: [0.0; JOINT_COUNT],
            last_action: [0.0; JOINT_COUNT],
            act: default_angle,
            last_act: default_angle,
            transition_elapsed: 0.0,
            motion: None,
            motion_frame: 0,
            motion_clock: 0.0,
        })
    }

    /// Attach a motion clip for `motion_command` layouts.
    pub fn set_motion(&mut self, clip: MotionClip) {
        self.motion = Some(clip);
        self.motion_frame = 0;
        self.motion_clock = 0.0;
    }

    /// True when a motion clip is driving the policy.
    pub fn has_motion(&self) -> bool {
        self.motion.is_some()
    }

    /// World pose the clip starts from, when it records one.
    pub fn motion_start_base(&self) -> Option<Pose> {
        self.motion.as_ref().and_then(|clip| clip.start_base())
    }

    /// Move the clip clock on by one inference period.
    ///
    /// The clip has its own frame rate, so a 30 fps clip advances 0.6 frames
    /// per 50 Hz inference; stepping one frame per inference would play it
    /// 1.7× too fast and the policy would chase a reference it can never meet.
    /// A clip without an `fps` entry falls back to one frame per inference.
    fn advance_motion(&mut self) {
        let Some(clip) = self.motion.as_ref() else {
            return;
        };
        let last = clip.len().saturating_sub(1);
        let step = if clip.fps() > 0 {
            self.period * clip.fps() as f32
        } else {
            1.0
        };
        self.motion_clock += step;
        self.motion_frame = (self.motion_clock as usize).min(last);
    }

    /// Reference joint positions of the motion frame the policy is following.
    ///
    /// The first [`JOINT_COUNT`] values of a clip frame are positions, the
    /// second half velocities. Clip frames are stored in the model's own joint
    /// order, so they are mapped through `usd2urdf` to reach the canonical URDF
    /// order the engine and the metrics use. `None` when no clip is attached.
    pub fn motion_reference(&self) -> Option<[f32; JOINT_COUNT]> {
        let clip = self.motion.as_ref()?;
        let frame = clip.frame(self.motion_frame);
        let mut reference = [0.0; JOINT_COUNT];
        for (slot, value) in frame.iter().take(JOINT_COUNT).enumerate() {
            reference[self.usd2urdf[slot]] = *value;
        }
        Some(reference)
    }

    pub fn backend_name(&self) -> &'static str {
        self.backend.name()
    }

    /// Observation values the model consumes.
    pub fn obs_dim(&self) -> usize {
        self.assembler.input_dim()
    }

    pub fn action_dim(&self) -> usize {
        JOINT_COUNT
    }

    /// Seconds between two inferences (`dt × decimation`).
    pub fn period(&self) -> f32 {
        self.period
    }

    /// `gravity_b.z` above which the spec declares a fall.
    pub fn gravity_z_upper(&self) -> f32 {
        self.gravity_z_upper
    }

    /// Smoothed joint targets in canonical joint order.
    pub fn targets(&self) -> [f32; JOINT_COUNT] {
        self.last_act
    }

    /// Forget the observation history and start the ramp from the current pose.
    pub fn reset(&mut self) {
        self.assembler.reset();
        self.last_action = [0.0; JOINT_COUNT];
        self.raw = [0.0; JOINT_COUNT];
        self.act = self.default_angle;
        self.last_act = self.default_angle;
        self.transition_elapsed = 0.0;
        self.motion_frame = 0;
        self.motion_clock = 0.0;
    }

    /// Run one inference tick and update [`Self::targets`]'s source `act`.
    ///
    /// Returns `true` when `gravity_b` crossed the fall threshold.
    pub fn infer(
        &mut self,
        joints: &JointState,
        quat: [f32; 4],
        ang_vel: [f32; 3],
        cmd: [f32; 3],
        interrupt: bool,
    ) -> Result<bool> {
        self.advance_motion();
        let motion = self
            .motion
            .as_ref()
            .map(|clip| clip.frame(self.motion_frame));
        let inputs = ObsInputs {
            joints,
            quat,
            ang_vel,
            cmd,
            last_action: &self.last_action,
            interrupt,
            motion,
        };

        let fell = {
            let frame = self.assembler.assemble(&inputs)?;
            self.backend.run(frame.input, &mut self.raw)?;
            frame.fell
        };

        for index in 0..JOINT_COUNT {
            let value =
                self.action_rescale * self.raw[index].clamp(-self.clip_actions, self.clip_actions);
            self.last_action[index] = value;
            let joint = self.usd2urdf[index];
            self.act[joint] = value * self.action_scale[joint] + self.default_angle[joint];
        }

        Ok(fell)
    }

    /// Blend `act` into `last_act`; call once per control tick.
    pub fn ramp(&mut self, dt: f32) {
        let alpha = if self.transition_elapsed < TRANSITION_SECONDS {
            let progress = (self.transition_elapsed / TRANSITION_SECONDS).clamp(0.0, 1.0);
            let weight = progress * progress * (3.0 - 2.0 * progress);
            let initial = self.act_alpha.min(0.02);
            self.transition_elapsed = (self.transition_elapsed + dt).min(TRANSITION_SECONDS);
            initial + weight * (self.act_alpha - initial)
        } else {
            self.act_alpha
        };
        for index in 0..JOINT_COUNT {
            self.last_act[index] = alpha * self.act[index] + (1.0 - alpha) * self.last_act[index];
        }
    }

    /// Move to another model of the same spec, inheriting the action state.
    ///
    /// `switch_policy` in the deploy stack copies the previous `output_buffer`
    /// into the new model, seeds its observation history from the previous
    /// frames and restarts the ramp from the current pose.
    pub fn switch(
        &mut self,
        spec: &PolicySpec,
        index: usize,
        backend: Box<dyn ModelBackend>,
    ) -> Result<()> {
        let replacement = Self::load(spec, index, backend)?;
        let previous = std::mem::replace(self, replacement);
        self.last_action = previous.last_action;
        self.act = previous.last_act;
        self.last_act = previous.last_act;
        self.transition_elapsed = 0.0;
        self.motion = previous.motion;
        self.motion_frame = previous.motion_frame;
        self.motion_clock = previous.motion_clock;
        self.assembler.inherit_history(&previous.assembler);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::policy::motion::FRAME_LEN;

    /// A backend that returns a fixed action, so the shaping is observable.
    struct FixedBackend {
        action: [f32; JOINT_COUNT],
        input_dim: usize,
        calls: usize,
    }

    impl FixedBackend {
        fn new(action: [f32; JOINT_COUNT], input_dim: usize) -> Self {
            Self {
                action,
                input_dim,
                calls: 0,
            }
        }
    }

    impl ModelBackend for FixedBackend {
        fn name(&self) -> &'static str {
            "fixed"
        }

        fn input_dim(&self) -> usize {
            self.input_dim
        }

        fn output_dim(&self) -> usize {
            JOINT_COUNT
        }

        fn run(&mut self, input: &[f32], output: &mut [f32]) -> Result<()> {
            if input.len() != self.input_dim {
                return Err(Error::Policy("bad input length".into()));
            }
            self.calls += 1;
            output.copy_from_slice(&self.action);
            Ok(())
        }
    }

    const LAYOUT: &str = "ang_vel:3, dof_pos:23, last_action:23";

    fn spec(frames: usize, extra: &str) -> PolicySpec {
        let zeros = vec!["0.0".to_string(); JOINT_COUNT].join(", ");
        let permutation = (0..JOINT_COUNT)
            .map(|index| (JOINT_COUNT - 1 - index).to_string())
            .collect::<Vec<_>>()
            .join(", ");
        let limits = (0..JOINT_COUNT)
            .flat_map(|_| ["-3.14".to_string(), "3.14".to_string()])
            .collect::<Vec<_>>()
            .join(", ");
        let yaml = format!(
            r#"
inference_node:
  ros__parameters:
    model_names: ["policy.onnx"]
    obs_layouts: ["{LAYOUT}"]
    frame_stacks: [{frames}]
    obs_stack_orders: ["frame_major"]
    dt: 0.004
    decimation: 5
    action_scale: [0.25]
    usd2urdf: [{permutation}]
    clip_cmd: [-0.4, 0.6, -0.4, 0.4, -0.8, 0.8]
    joint_default_angle: [{zeros}]
    kp: [100.0]
    kd: [1.0]
    joint_limits: [{limits}]
{extra}
"#
        );
        PolicySpec::from_yaml_str(&yaml).expect("spec")
    }

    fn joints() -> JointState {
        JointState::default()
    }

    fn runner(spec: &PolicySpec, action: [f32; JOINT_COUNT]) -> PolicyRunner {
        let dim = ObsAssembler::new(spec, 0).unwrap().input_dim();
        PolicyRunner::load(spec, 0, Box::new(FixedBackend::new(action, dim))).unwrap()
    }

    #[test]
    fn actions_are_scaled_permuted_and_ramped() {
        let spec = spec(1, "");
        let mut action = [0.0f32; JOINT_COUNT];
        action[0] = 0.4;
        let mut runner = runner(&spec, action);

        assert!(
            !runner
                .infer(&joints(), [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], false)
                .unwrap()
        );
        // Model joint 0 maps to joint 22; default angle 0, scale 0.25.
        assert!((runner.act[JOINT_COUNT - 1] - 0.1).abs() < 1e-6);
        assert!(runner.act[0].abs() < 1e-6);

        // A fresh policy ramps in: the first tick uses the smallest alpha, so
        // the target barely leaves the default pose.
        runner.ramp(0.004);
        assert!((runner.targets()[JOINT_COUNT - 1] - 0.002).abs() < 1e-6);

        // Repeated ticks converge on the action.
        for _ in 0..100 {
            runner.ramp(0.004);
        }
        assert!((runner.targets()[JOINT_COUNT - 1] - 0.1).abs() < 1e-6);
    }

    #[test]
    fn last_action_observation_is_the_clipped_output() {
        let spec = spec(1, "    clip_actions: 0.5\n    action_rescale: 2.0");
        let mut action = [0.0f32; JOINT_COUNT];
        action[0] = 0.8;
        let mut runner = runner(&spec, action);
        runner
            .infer(&joints(), [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], false)
            .unwrap();
        // clamp(0.8, ±0.5) = 0.5, rescaled by 2 → 1.0, then scaled by 0.25.
        assert!((runner.last_action[0] - 1.0).abs() < 1e-6);
        assert!((runner.act[JOINT_COUNT - 1] - 0.25).abs() < 1e-6);
    }

    #[test]
    fn a_wrong_input_dimension_is_rejected() {
        let spec = spec(10, "");
        let error = PolicyRunner::load(
            &spec,
            0,
            Box::new(FixedBackend::new([0.0; JOINT_COUNT], 42)),
        )
        .expect_err("dimension mismatch")
        .to_string();
        assert!(error.contains("490"), "{error}");
        assert!(error.contains("42"), "{error}");
    }

    #[test]
    fn a_wrong_output_dimension_is_rejected() {
        struct TwoOutputs;
        impl ModelBackend for TwoOutputs {
            fn name(&self) -> &'static str {
                "two"
            }
            fn input_dim(&self) -> usize {
                3 + 23 + 23
            }
            fn output_dim(&self) -> usize {
                2
            }
            fn run(&mut self, _: &[f32], _: &mut [f32]) -> Result<()> {
                Ok(())
            }
        }
        let spec = spec(1, "");
        let error = PolicyRunner::load(&spec, 0, Box::new(TwoOutputs))
            .expect_err("output mismatch")
            .to_string();
        assert!(error.contains("action"), "{error}");
        assert!(error.contains("23"), "{error}");
    }

    #[test]
    fn switching_keeps_the_last_action_and_restarts_the_ramp() {
        let spec = spec(2, "");
        let mut action = [0.0f32; JOINT_COUNT];
        action[0] = 0.4;
        let mut runner = runner(&spec, action);
        runner
            .infer(&joints(), [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], false)
            .unwrap();
        for _ in 0..100 {
            runner.ramp(0.004);
        }
        let settled = runner.targets();
        let last_action = runner.last_action;

        let dim = ObsAssembler::new(&spec, 0).unwrap().input_dim();
        let mut stronger = action;
        stronger[0] = 0.8;
        runner
            .switch(&spec, 0, Box::new(FixedBackend::new(stronger, dim)))
            .unwrap();
        assert_eq!(runner.last_action, last_action);
        assert_eq!(runner.targets(), settled);
        assert_eq!(runner.transition_elapsed, 0.0);

        // The switch restarts the ramp at the smallest alpha, so one tick barely
        // moves the target.
        runner
            .infer(&joints(), [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], false)
            .unwrap();
        runner.ramp(0.004);
        let moved = (runner.targets()[JOINT_COUNT - 1] - settled[JOINT_COUNT - 1]).abs();
        assert!(moved > 0.0 && moved < 0.01, "moved {moved}");
    }

    #[test]
    fn the_debug_view_names_the_backend() {
        let spec = spec(1, "");
        let runner = runner(&spec, [0.0; JOINT_COUNT]);
        let text = format!("{runner:?}");
        assert!(text.contains("fixed"), "{text}");
        assert!(text.contains("obs_dim"), "{text}");
        assert_eq!(runner.backend_name(), "fixed");
        assert_eq!(runner.action_dim(), JOINT_COUNT);
        assert_eq!(runner.obs_dim(), 49);
        assert!((runner.period() - 0.02).abs() < 1e-6);
    }

    #[test]
    fn a_motion_clip_advances_at_its_own_frame_rate() {
        let spec = spec(1, "");
        let mut runner = runner(&spec, [0.0; JOINT_COUNT]);
        assert!(!runner.has_motion());
        assert!(runner.motion_reference().is_none());
        assert!(runner.motion_start_base().is_none());

        // A 30 fps clip advances 0.6 frames per 50 Hz inference.
        let mut frames = vec![[0.0f32; FRAME_LEN]; 3];
        for (index, frame) in frames.iter_mut().enumerate() {
            frame[0] = index as f32;
        }
        runner.set_motion(MotionClip::from_frames(30, frames).unwrap());
        assert!(runner.has_motion());
        assert!(runner.motion_start_base().is_none());

        let infer = |runner: &mut PolicyRunner| {
            runner
                .infer(&joints(), [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], false)
                .unwrap();
        };

        // The clip is in model order, so model joint 0 is canonical joint 22.
        assert!((runner.motion_reference().unwrap()[JOINT_COUNT - 1]).abs() < 1e-6);
        infer(&mut runner);
        assert!((runner.motion_reference().unwrap()[JOINT_COUNT - 1]).abs() < 1e-6);
        infer(&mut runner);
        assert!((runner.motion_reference().unwrap()[JOINT_COUNT - 1] - 1.0).abs() < 1e-6);
        infer(&mut runner);
        assert!((runner.motion_reference().unwrap()[JOINT_COUNT - 1] - 1.0).abs() < 1e-6);
        infer(&mut runner);
        assert!((runner.motion_reference().unwrap()[JOINT_COUNT - 1] - 2.0).abs() < 1e-6);

        // A clip without an fps entry advances one frame per inference.
        runner.set_motion(MotionClip::from_frames(0, vec![[0.0f32; FRAME_LEN]; 2]).unwrap());
        infer(&mut runner);
        assert!(runner.has_motion());
    }

    #[test]
    fn the_ramp_settles_exactly_on_the_action() {
        let spec = spec(1, "");
        let mut action = [0.0f32; JOINT_COUNT];
        action[0] = 0.4;
        let mut runner = runner(&spec, action);
        runner
            .infer(&joints(), [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], false)
            .unwrap();
        // Past the transition the target is the action itself, not a blend.
        for _ in 0..200 {
            runner.ramp(0.004);
        }
        assert_eq!(runner.transition_elapsed, TRANSITION_SECONDS);
        assert_eq!(runner.targets(), runner.act);
        assert!((runner.targets()[JOINT_COUNT - 1] - 0.1).abs() < 1e-6);
    }
}
