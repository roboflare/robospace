//! Observation assembly, aligned with the deploy stack's `obs_manager.cpp`.
//!
//! Every rule here mirrors the reference implementation, because a policy that
//! sees a differently ordered or differently scaled vector produces plausible
//! looking but wrong motion:
//!
//! - terms are computed in layout order, and a term whose name and size repeat
//!   an earlier one reuses that value instead of reading the sensor twice;
//! - `dof_pos`/`dof_vel` are permuted by `usd2urdf` (the network works in
//!   training order) while `joint_limits` are checked in joint order;
//! - `last_action` is the previous network output *after* `action_rescale` and
//!   `clip_actions`, still in model order;
//! - the assembled frame is clamped to `±clip_observations`, then stacked
//!   `frame_major`, `obs_major`, or by explicit history taps;
//! - the first frame fills the whole history with the current frame.

use crate::config::{ObsLayout, PolicySpec, StackOrder};
use crate::protocol::JointState;
use crate::{Error, JOINT_COUNT, Result};

/// One history slice copied into the model input (sparse tap mode).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HistorySlice {
    /// Offset into the frame history, oldest frame first.
    pub history_offset: usize,
    pub size: usize,
}

/// Sensor readings for one inference tick.
#[derive(Debug, Clone, Copy)]
pub struct ObsInputs<'a> {
    /// Measured joint state in canonical joint order.
    pub joints: &'a JointState,
    /// Body-to-world orientation as `x, y, z, w`.
    pub quat: [f32; 4],
    /// Body-frame angular velocity, rad/s.
    pub ang_vel: [f32; 3],
    /// Desired base velocity `[vx, vy, yaw]`.
    pub cmd: [f32; 3],
    /// Previous action after rescale and clip, in model order.
    pub last_action: &'a [f32; JOINT_COUNT],
    pub interrupt: bool,
    /// Motion clip frame, `[pos(23), vel(23)]`, for `motion_command` layouts.
    pub motion: Option<&'a [f32]>,
}

/// Result of assembling one inference tick.
#[derive(Debug, Clone, Copy)]
pub struct ObsFrame<'a> {
    /// Model input, [`ObsAssembler::input_dim`] values.
    pub input: &'a [f32],
    /// True when `gravity_b.z` crossed `gravity_z_upper`, i.e. the robot fell.
    pub fell: bool,
}

/// Builds the model input from sensors, one call per inference tick.
pub struct ObsAssembler {
    layout: ObsLayout,
    frames: usize,
    order: StackOrder,
    scales: Scales,
    usd2urdf: [usize; JOINT_COUNT],
    default_angle: [f32; JOINT_COUNT],
    limits: [[f32; 2]; JOINT_COUNT],
    clip_observations: f32,
    gravity_z_upper: f32,
    /// Per-term buffers, reused every tick.
    segments: Vec<Vec<f32>>,
    /// Current frame, reused every tick.
    frame: Vec<f32>,
    /// Dense history, oldest frame first.
    history: Vec<f32>,
    /// Sparse gather plan; empty in dense mode.
    gather: Vec<HistorySlice>,
    input: Vec<f32>,
    first_frame: bool,
}

#[derive(Debug, Clone, Copy)]
struct Scales {
    lin_vel: f32,
    ang_vel: f32,
    dof_pos: f32,
    dof_vel: f32,
    gravity_b: f32,
}

impl ObsAssembler {
    /// Bind model `index` of `spec` to the joint contract.
    pub fn new(spec: &PolicySpec, index: usize) -> Result<Self> {
        let params = spec.params();
        let layout = params.layout_for(index)?;
        let frames = params.frame_stack_for(index)?;
        let order = params.stack_order_for(index)?;

        for term in &layout.terms {
            if matches!(term.name.as_str(), "perception" | "latent") {
                return Err(Error::Policy(format!(
                    "observation term `{}` is not supported in v1",
                    term.name
                )));
            }
        }

        let usd2urdf: [usize; JOINT_COUNT] = params
            .usd2urdf
            .as_slice()
            .try_into()
            .map_err(|_| Error::Config("usd2urdf must have 23 entries".into()))?;
        let default_angle = params.default_angle()?;
        let mut limits = [[0.0f32; 2]; JOINT_COUNT];
        for (index, limit) in limits.iter_mut().enumerate() {
            *limit = params
                .joint_limit(index)
                .map(|(lower, upper)| [lower, upper])
                .ok_or_else(|| {
                    Error::Config(format!("joint_limits has no entry for joint {index}"))
                })?;
        }

        let frame_dim = layout.frame_dim;
        let segments: Vec<Vec<f32>> = layout
            .terms
            .iter()
            .map(|term| vec![0.0; term.size])
            .collect();
        let gather = build_gather_plan(&layout, frames, order);
        let input_len = if gather.is_empty() {
            frame_dim * frames
        } else {
            gather.iter().map(|slice| slice.size).sum()
        };

        Ok(Self {
            frame: vec![0.0; frame_dim],
            history: vec![0.0; frame_dim * frames],
            input: vec![0.0; input_len],
            segments,
            gather,
            layout,
            frames,
            order,
            scales: Scales {
                lin_vel: params.obs_scales_lin_vel,
                ang_vel: params.obs_scales_ang_vel,
                dof_pos: params.obs_scales_dof_pos,
                dof_vel: params.obs_scales_dof_vel,
                gravity_b: params.obs_scales_gravity_b,
            },
            usd2urdf,
            default_angle,
            limits,
            clip_observations: params.clip_observations,
            gravity_z_upper: params.gravity_z_upper,
            first_frame: true,
        })
    }

    /// Number of values the model input expects.
    pub fn input_dim(&self) -> usize {
        self.input.len()
    }

    /// Values per observation frame.
    pub fn frame_dim(&self) -> usize {
        self.layout.frame_dim
    }

    /// True when explicit history taps select what goes into the input.
    pub fn is_sparse(&self) -> bool {
        !self.gather.is_empty()
    }

    /// Assemble one inference tick and return the model input.
    pub fn assemble(&mut self, inputs: &ObsInputs<'_>) -> Result<ObsFrame<'_>> {
        let mut fell = false;
        self.fill_segments(inputs, &mut fell)?;

        let mut offset = 0;
        for segment in &self.segments {
            self.frame[offset..offset + segment.len()].copy_from_slice(segment);
            offset += segment.len();
        }
        if self.clip_observations.is_finite() {
            let limit = self.clip_observations;
            for value in &mut self.frame {
                *value = value.clamp(-limit, limit);
            }
        }

        let frames = self.frames;
        let frame_dim = self.layout.frame_dim;
        let first = self.first_frame;

        // The frame-major history is always current: it is what the input is
        // built from and what a policy switch inherits.
        update_history(&mut self.history, &self.frame, frame_dim, frames, first);
        self.fill_input();

        self.first_frame = false;
        Ok(ObsFrame {
            input: &self.input,
            fell,
        })
    }

    /// Rebuild the model input from the frame-major history.
    fn fill_input(&mut self) {
        if self.is_sparse() {
            let mut offset = 0;
            for slice in &self.gather {
                let start = slice.history_offset;
                self.input[offset..offset + slice.size]
                    .copy_from_slice(&self.history[start..start + slice.size]);
                offset += slice.size;
            }
        } else if self.order == StackOrder::FrameMajor {
            self.input.copy_from_slice(&self.history);
        } else {
            // `obs_major`: one contiguous block per term, oldest frame first.
            let mut input_offset = 0;
            let mut term_offset = 0;
            for term in &self.layout.terms {
                for frame in 0..self.frames {
                    let start = frame * self.layout.frame_dim + term_offset;
                    self.input[input_offset..input_offset + term.size]
                        .copy_from_slice(&self.history[start..start + term.size]);
                    input_offset += term.size;
                }
                term_offset += term.size;
            }
        }
    }

    /// Forget the history, as after a reset or a fresh policy start.
    pub fn reset(&mut self) {
        self.first_frame = true;
        self.frame.fill(0.0);
        self.history.fill(0.0);
        self.input.fill(0.0);
        for segment in &mut self.segments {
            segment.fill(0.0);
        }
    }

    /// Seed the history from `previous`, matching fields by name and size.
    ///
    /// This is `switch_policy`'s buffer inheritance: the new model starts with
    /// the old model's frames instead of ten copies of the current reading.
    /// Frames the previous model did not have are filled with its oldest frame,
    /// and fields the previous layout did not carry keep the current value.
    pub fn inherit_history(&mut self, previous: &ObsAssembler) {
        let current = self.frame.clone();
        let mut obs = current.clone();
        for frame in 0..self.frames {
            obs.copy_from_slice(&current);
            let old_frame = previous
                .frames
                .saturating_sub(self.frames)
                .saturating_add(frame)
                .min(previous.frames.saturating_sub(1));

            let mut offset = 0;
            for term in &self.layout.terms {
                let mut old_offset = 0;
                for old_term in &previous.layout.terms {
                    if old_term.name == term.name
                        && old_term.size == term.size
                        && !matches!(term.name.as_str(), "motion_command" | "latent")
                    {
                        let start = old_frame * previous.layout.frame_dim + old_offset;
                        obs[offset..offset + term.size]
                            .copy_from_slice(&previous.history[start..start + term.size]);
                        break;
                    }
                    old_offset += old_term.size;
                }
                offset += term.size;
            }

            update_history(
                &mut self.history,
                &obs,
                self.layout.frame_dim,
                self.frames,
                frame == 0,
            );
        }
        self.first_frame = false;
        self.fill_input();
    }

    /// Fill every term of the current frame.
    fn fill_segments(&mut self, inputs: &ObsInputs<'_>, fell: &mut bool) -> Result<()> {
        for index in 0..self.layout.terms.len() {
            // A repeated source with the same size reuses the earlier value.
            let repeated = self.layout.terms[..index].iter().position(|earlier| {
                earlier.name == self.layout.terms[index].name
                    && earlier.size == self.layout.terms[index].size
            });
            if let Some(earlier) = repeated {
                let (head, tail) = self.segments.split_at_mut(index);
                tail[0].copy_from_slice(&head[earlier]);
                continue;
            }

            let name = self.layout.terms[index].name.clone();
            let segment = &mut self.segments[index];
            match name.as_str() {
                "ang_vel" => {
                    for (slot, raw) in segment.iter_mut().zip(inputs.ang_vel) {
                        *slot = raw * self.scales.ang_vel;
                    }
                }
                "gravity_b" => {
                    let gravity = gravity_body(inputs.quat);
                    if gravity[2] > self.gravity_z_upper {
                        *fell = true;
                    }
                    for (slot, raw) in segment.iter_mut().zip(gravity) {
                        *slot = raw * self.scales.gravity_b;
                    }
                }
                "cmd_vel" => {
                    let scale = [
                        self.scales.lin_vel,
                        self.scales.lin_vel,
                        self.scales.ang_vel,
                    ];
                    for (slot, (raw, scale)) in
                        segment.iter_mut().zip(inputs.cmd.into_iter().zip(scale))
                    {
                        *slot = raw * scale;
                    }
                }
                "dof_pos" => {
                    for (slot_index, slot) in segment.iter_mut().enumerate() {
                        let joint = self.usd2urdf[slot_index];
                        *slot = (inputs.joints.position[joint] - self.default_angle[joint])
                            * self.scales.dof_pos;
                    }
                    check_joint_limits(&self.limits, inputs.joints)?;
                }
                "dof_vel" => {
                    for (slot_index, slot) in segment.iter_mut().enumerate() {
                        *slot =
                            inputs.joints.velocity[self.usd2urdf[slot_index]] * self.scales.dof_vel;
                    }
                }
                "last_action" => segment.copy_from_slice(inputs.last_action),
                "interrupt" => {
                    segment[0] = if inputs.interrupt { 1.0 } else { 0.0 };
                }
                "motion_command" => {
                    let motion = inputs.motion.ok_or_else(|| {
                        Error::Policy(
                            "motion_command needs a motion clip, but none is loaded".into(),
                        )
                    })?;
                    if motion.len() != 2 * JOINT_COUNT {
                        return Err(Error::Policy(format!(
                            "motion frame has {} values, expected {}",
                            motion.len(),
                            2 * JOINT_COUNT
                        )));
                    }
                    segment.copy_from_slice(motion);
                }
                other => {
                    return Err(Error::Policy(format!(
                        "observation term `{other}` has no implementation"
                    )));
                }
            }
        }
        Ok(())
    }
}

/// The deploy stack aborts the run when a joint leaves its range.
fn check_joint_limits(limits: &[[f32; 2]; JOINT_COUNT], joints: &JointState) -> Result<()> {
    for (index, [lower, upper]) in limits.iter().enumerate() {
        let position = joints.position[index];
        if position < *lower || position > *upper {
            return Err(Error::Policy(format!(
                "joint {} ({}) at {position:.4} rad is outside its range [{lower}, {upper}]",
                index + 1,
                crate::JOINT_NAMES[index]
            )));
        }
    }
    Ok(())
}

/// Shift the history left by one frame and append `obs`.
fn update_history(history: &mut [f32], obs: &[f32], obs_num: usize, frames: usize, first: bool) {
    if first {
        for frame in 0..frames {
            history[frame * obs_num..(frame + 1) * obs_num].copy_from_slice(obs);
        }
        return;
    }
    history.copy_within(obs_num..frames * obs_num, 0);
    history[(frames - 1) * obs_num..].copy_from_slice(obs);
}

/// Build the sparse gather plan, mirroring `load_config`.
fn build_gather_plan(layout: &ObsLayout, frames: usize, order: StackOrder) -> Vec<HistorySlice> {
    if layout.terms.iter().all(|term| term.taps.is_empty()) {
        return Vec::new();
    }

    let mut plan = Vec::new();
    let mut push = |offset: usize, size: usize, tap: usize| {
        // Tap 0 is the newest frame, which sits last in the history.
        let frame = frames - 1 - tap;
        plan.push(HistorySlice {
            history_offset: frame * layout.frame_dim + offset,
            size,
        });
    };

    match order {
        StackOrder::ObsMajor => {
            let mut offset = 0;
            for term in &layout.terms {
                if term.taps.is_empty() {
                    for tap in (0..frames).rev() {
                        push(offset, term.size, tap);
                    }
                } else {
                    for tap in &term.taps {
                        push(offset, term.size, *tap);
                    }
                }
                offset += term.size;
            }
        }
        StackOrder::FrameMajor => {
            for tap in (0..frames).rev() {
                let mut offset = 0;
                for term in &layout.terms {
                    if term.taps.is_empty() || term.taps.contains(&tap) {
                        push(offset, term.size, tap);
                    }
                    offset += term.size;
                }
            }
        }
    }
    plan
}

/// World gravity `(0, 0, -1)` expressed in the body frame.
pub fn gravity_body(quat: [f32; 4]) -> [f32; 3] {
    let [x, y, z, w] = quat;
    let norm = (x * x + y * y + z * z + w * w).sqrt();
    if norm <= f32::EPSILON {
        return [0.0, 0.0, -1.0];
    }
    let (x, y, z, w) = (x / norm, y / norm, z / norm, w / norm);
    // `q_w2b · (0, 0, -1)` is the negated third row of the body-to-world
    // rotation: `(-R20, -R21, -R22)`.
    [
        -2.0 * (x * z - w * y),
        -2.0 * (y * z + w * x),
        -(1.0 - 2.0 * (x * x + y * y)),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    const LAYOUT: &str =
        "ang_vel:3, gravity_b:3, cmd_vel:3, dof_pos:23, dof_vel:23, last_action:23";

    fn joint_state() -> JointState {
        let mut joints = JointState::default();
        for (index, position) in joints.position.iter_mut().enumerate() {
            *position = 0.01 * index as f32;
        }
        for (index, velocity) in joints.velocity.iter_mut().enumerate() {
            *velocity = 0.1 * index as f32;
        }
        joints
    }

    /// A deliberate non-identity permutation so `usd2urdf` is actually exercised.
    fn permutation() -> Vec<usize> {
        let mut values: Vec<usize> = (0..JOINT_COUNT).collect();
        values.rotate_left(5);
        values.reverse();
        values
    }

    fn numbers(values: &[String]) -> String {
        values.join(", ")
    }

    fn spec_with(layout: &str, frames: usize, order: &str, extra: &str) -> PolicySpec {
        let zeros = numbers(&vec!["0.0".to_string(); JOINT_COUNT]);
        let ones = numbers(&vec!["100.0".to_string(); JOINT_COUNT]);
        let permutation = numbers(
            &permutation()
                .iter()
                .map(usize::to_string)
                .collect::<Vec<_>>(),
        );
        let limits = numbers(
            &(0..JOINT_COUNT)
                .flat_map(|_| ["-3.14".to_string(), "3.14".to_string()])
                .collect::<Vec<_>>(),
        );
        let yaml = format!(
            r#"
inference_node:
  ros__parameters:
    model_names: ["policy.onnx"]
    obs_layouts: ["{layout}"]
    frame_stacks: [{frames}]
    obs_stack_orders: ["{order}"]
    dt: 0.004
    decimation: 5
    action_scale: [0.25]
    usd2urdf: [{permutation}]
    clip_cmd: [-0.4, 0.6, -0.4, 0.4, -0.8, 0.8]
    joint_default_angle: [{zeros}]
    kp: [{ones}]
    kd: [{zeros}]
    joint_limits: [{limits}]
{extra}
"#
        );
        PolicySpec::from_yaml_str(&yaml).expect("spec")
    }

    fn spec(layout: &str, frames: usize, order: &str) -> PolicySpec {
        spec_with(layout, frames, order, "")
    }

    fn inputs<'a>(joints: &'a JointState, last_action: &'a [f32; JOINT_COUNT]) -> ObsInputs<'a> {
        ObsInputs {
            joints,
            quat: [0.0, 0.0, 0.0, 1.0],
            ang_vel: [0.1, 0.2, 0.3],
            cmd: [0.4, 0.0, -0.2],
            last_action,
            interrupt: false,
            motion: None,
        }
    }

    #[test]
    fn frame_major_input_matches_the_deploy_shape() {
        let spec = spec(LAYOUT, 10, "frame_major");
        let mut assembler = ObsAssembler::new(&spec, 0).unwrap();
        assert_eq!(assembler.frame_dim(), 78);
        assert_eq!(assembler.input_dim(), 780);
        assert!(!assembler.is_sparse());

        let joints = joint_state();
        let last_action = [0.5f32; JOINT_COUNT];
        let frame = assembler.assemble(&inputs(&joints, &last_action)).unwrap();
        assert!(!frame.fell);

        // Every frame of the first tick holds the same observation.
        let first: [f32; 78] = frame.input[..78].try_into().unwrap();
        for index in 0..10 {
            assert_eq!(&frame.input[index * 78..(index + 1) * 78], &first);
        }
        // ang_vel first, scaled by 1.0.
        assert!((first[0] - 0.1).abs() < 1e-6);
        assert!((first[2] - 0.3).abs() < 1e-6);
        // gravity_b is (0, 0, -1) when upright.
        assert!(first[3].abs() < 1e-6);
        assert!((first[5] + 1.0).abs() < 1e-6);
        // cmd_vel keeps lin/lin/ang scaling.
        assert!((first[6] - 0.4).abs() < 1e-6);
        assert!((first[8] + 0.2).abs() < 1e-6);
        // last_action is copied verbatim, in model order.
        assert!(
            first[9 + 46..9 + 69]
                .iter()
                .all(|value| (*value - 0.5).abs() < 1e-6)
        );
    }

    #[test]
    fn second_tick_shifts_the_history() {
        let spec = spec(LAYOUT, 3, "frame_major");
        let mut assembler = ObsAssembler::new(&spec, 0).unwrap();
        let joints = joint_state();
        let last_action = [0.0f32; JOINT_COUNT];

        let first = {
            let frame = assembler.assemble(&inputs(&joints, &last_action)).unwrap();
            frame.input.to_vec()
        };

        let permutation = spec.params().usd2urdf.clone();
        let mut moved = joint_state();
        moved.position[permutation[0]] = 1.0;
        let frame = assembler.assemble(&inputs(&moved, &last_action)).unwrap();
        // The oldest frame is gone and the new frame sits at the end.
        assert_eq!(&frame.input[..78], &first[78..156]);
        assert_eq!(&frame.input[78..156], &first[156..234]);
        assert!((frame.input[156 + 9] - 1.0).abs() < 1e-6);
    }

    #[test]
    fn dof_pos_follows_the_usd2urdf_permutation() {
        let spec = spec(LAYOUT, 1, "frame_major");
        let permutation = spec.params().usd2urdf.clone();
        let mut assembler = ObsAssembler::new(&spec, 0).unwrap();
        let joints = joint_state();
        let last_action = [0.0f32; JOINT_COUNT];
        let frame = assembler.assemble(&inputs(&joints, &last_action)).unwrap();

        for index in 0..JOINT_COUNT {
            let expected = joints.position[permutation[index]];
            assert!(
                (frame.input[9 + index] - expected).abs() < 1e-6,
                "dof_pos[{index}] = {}, expected {expected}",
                frame.input[9 + index]
            );
            let expected = joints.velocity[permutation[index]];
            assert!((frame.input[32 + index] - expected).abs() < 1e-6);
        }
    }

    #[test]
    fn obs_major_stacks_per_field() {
        let spec = spec(LAYOUT, 2, "obs_major");
        let mut assembler = ObsAssembler::new(&spec, 0).unwrap();
        let joints = joint_state();
        let last_action = [0.0f32; JOINT_COUNT];

        assembler.assemble(&inputs(&joints, &last_action)).unwrap();
        let permutation = spec.params().usd2urdf.clone();
        let mut moved = joint_state();
        moved.velocity[permutation[3]] += 2.0;
        let frame = assembler.assemble(&inputs(&moved, &last_action)).unwrap();

        // ang_vel block: oldest frame first, newest second.
        assert!((frame.input[0] - 0.1).abs() < 1e-6);
        assert!((frame.input[3] - 0.1).abs() < 1e-6);
        // dof_vel block starts at (3+3+3+23) * 2 = 64; newest half is last.
        let newest = 64 + 23;
        let expected = 0.1 * permutation[3] as f32 + 2.0;
        assert!((frame.input[newest + 3] - expected).abs() < 1e-6);
    }

    #[test]
    fn repeated_terms_reuse_the_earlier_segment() {
        let spec = spec("ang_vel:3, ang_vel:3", 1, "frame_major");
        let mut assembler = ObsAssembler::new(&spec, 0).unwrap();
        let joints = joint_state();
        let last_action = [0.0f32; JOINT_COUNT];
        let frame = assembler.assemble(&inputs(&joints, &last_action)).unwrap();
        assert_eq!(&frame.input[..3], &frame.input[3..6]);
    }

    #[test]
    fn explicit_taps_follow_the_declared_order() {
        let spec = spec("ang_vel:3@0|2, dof_pos:23@0", 3, "obs_major");
        let mut assembler = ObsAssembler::new(&spec, 0).unwrap();
        // Two taps for ang_vel plus one for dof_pos.
        assert_eq!(assembler.input_dim(), 3 + 3 + 23);
        assert!(assembler.is_sparse());

        let joints = joint_state();
        let last_action = [0.0f32; JOINT_COUNT];
        assembler.assemble(&inputs(&joints, &last_action)).unwrap();

        let mut moved = joint_state();
        moved.velocity[0] = 0.0;
        let mut next = inputs(&moved, &last_action);
        next.ang_vel = [9.0, 9.0, 9.0];
        let frame = assembler.assemble(&next).unwrap();
        // The gather plan keeps the declared order: tap 0 (newest) first.
        assert!((frame.input[0] - 9.0).abs() < 1e-6);
        // Tap 2 is two ticks old, so the second slice is the initial frame.
        assert!((frame.input[3] - 0.1).abs() < 1e-6);
    }

    #[test]
    fn gravity_b_detects_a_fall() {
        let spec = spec(LAYOUT, 1, "frame_major");
        let mut assembler = ObsAssembler::new(&spec, 0).unwrap();
        let joints = joint_state();
        let last_action = [0.0f32; JOINT_COUNT];
        let mut inputs = inputs(&joints, &last_action);

        // 90 degrees about x: body +z points to world -y, so world -z points
        // along body -y.
        let half = std::f32::consts::FRAC_1_SQRT_2;
        inputs.quat = [half, 0.0, 0.0, half];
        let frame = assembler.assemble(&inputs).unwrap();
        assert!(frame.fell);
        assert!((frame.input[4] + 1.0).abs() < 1e-6);
        assert!(frame.input[5].abs() < 1e-6);

        // Upright is not a fall.
        inputs.quat = [0.0, 0.0, 0.0, 1.0];
        let frame = assembler.assemble(&inputs).unwrap();
        assert!(!frame.fell);
    }

    #[test]
    fn gravity_b_follows_the_body_axes() {
        // Nose-down pitch: world gravity gains a +x component in the body.
        let half = (10.0f32).to_radians();
        let gravity = gravity_body([0.0, half.sin(), 0.0, half.cos()]);
        assert!(gravity[0] > 0.1, "{gravity:?}");
        assert!(gravity[1].abs() < 1e-6, "{gravity:?}");
        assert!(gravity[2] < -0.9, "{gravity:?}");

        // Roll towards +x (right): gravity gains a -y component in the body.
        let gravity = gravity_body([half.sin(), 0.0, 0.0, half.cos()]);
        assert!(gravity[0].abs() < 1e-6, "{gravity:?}");
        assert!(gravity[1] < -0.1, "{gravity:?}");
        assert!(gravity[2] < -0.9, "{gravity:?}");
    }

    #[test]
    fn observation_clip_is_applied() {
        let spec = spec_with("ang_vel:3", 1, "frame_major", "    clip_observations: 0.5");
        let mut assembler = ObsAssembler::new(&spec, 0).unwrap();
        let joints = joint_state();
        let last_action = [0.0f32; JOINT_COUNT];
        let mut inputs = inputs(&joints, &last_action);
        inputs.ang_vel = [5.0, -5.0, 0.25];
        let frame = assembler.assemble(&inputs).unwrap();
        assert!((frame.input[0] - 0.5).abs() < 1e-6);
        assert!((frame.input[1] + 0.5).abs() < 1e-6);
        assert!((frame.input[2] - 0.25).abs() < 1e-6);
    }

    #[test]
    fn rejects_unsupported_sources() {
        let spec = spec("latent:256@0", 1, "obs_major");
        let error = match ObsAssembler::new(&spec, 0) {
            Ok(_) => panic!("latent layouts are rejected in v1"),
            Err(error) => error.to_string(),
        };
        assert!(error.contains("latent"), "{error}");
        assert!(error.contains("v1"), "{error}");
    }

    #[test]
    fn motion_command_requires_a_clip() {
        let spec = spec("motion_command:46", 1, "frame_major");
        let mut assembler = ObsAssembler::new(&spec, 0).unwrap();
        let joints = joint_state();
        let last_action = [0.0f32; JOINT_COUNT];
        let error = assembler
            .assemble(&inputs(&joints, &last_action))
            .unwrap_err();
        assert!(error.to_string().contains("motion"), "{error}");

        let motion = [0.25f32; 46];
        let mut next = inputs(&joints, &last_action);
        next.motion = Some(&motion);
        let frame = assembler.assemble(&next).unwrap();
        assert!((frame.input[45] - 0.25).abs() < 1e-6);
    }

    #[test]
    fn out_of_range_joint_is_rejected() {
        let spec = spec(LAYOUT, 1, "frame_major");
        let mut assembler = ObsAssembler::new(&spec, 0).unwrap();
        let mut joints = joint_state();
        joints.position[4] = 9.0;
        let last_action = [0.0f32; JOINT_COUNT];
        let error = assembler
            .assemble(&inputs(&joints, &last_action))
            .unwrap_err()
            .to_string();
        assert!(error.contains("joint 5"), "{error}");
        assert!(error.contains("outside its range"), "{error}");
    }

    #[test]
    fn reset_fills_the_history_again() {
        let spec = spec(LAYOUT, 3, "frame_major");
        let mut assembler = ObsAssembler::new(&spec, 0).unwrap();
        let joints = joint_state();
        let last_action = [0.0f32; JOINT_COUNT];
        assembler.assemble(&inputs(&joints, &last_action)).unwrap();

        let mut moved = joint_state();
        moved.position[0] = 0.5;
        assembler.assemble(&inputs(&moved, &last_action)).unwrap();

        assembler.reset();
        let frame = assembler.assemble(&inputs(&moved, &last_action)).unwrap();
        let first: [f32; 78] = frame.input[..78].try_into().unwrap();
        for index in 0..3 {
            assert_eq!(&frame.input[index * 78..(index + 1) * 78], &first);
        }
    }

    #[test]
    fn a_switch_inherits_the_previous_history() {
        let previous_spec = spec(LAYOUT, 3, "frame_major");
        let mut previous = ObsAssembler::new(&previous_spec, 0).unwrap();
        let joints = joint_state();
        let last_action = [0.0f32; JOINT_COUNT];

        let mut tick = inputs(&joints, &last_action);
        previous.assemble(&tick).unwrap();
        tick.ang_vel = [0.5; 3];
        previous.assemble(&tick).unwrap();
        tick.ang_vel = [0.9; 3];
        previous.assemble(&tick).unwrap();

        let next_spec = spec(LAYOUT, 2, "frame_major");
        let mut next = ObsAssembler::new(&next_spec, 0).unwrap();
        next.assemble(&tick).unwrap();
        next.inherit_history(&previous);

        // The new model starts with the last two frames of the old one instead
        // of two copies of the current reading.
        assert!((next.input[0] - 0.5).abs() < 1e-6);
        assert!((next.input[78] - 0.9).abs() < 1e-6);
    }

    #[test]
    fn a_switch_pads_missing_fields_with_the_current_reading() {
        let previous_spec = spec("ang_vel:3", 2, "frame_major");
        let mut previous = ObsAssembler::new(&previous_spec, 0).unwrap();
        let joints = joint_state();
        let last_action = [0.0f32; JOINT_COUNT];
        let mut tick = inputs(&joints, &last_action);
        previous.assemble(&tick).unwrap();
        tick.ang_vel = [0.7; 3];
        previous.assemble(&tick).unwrap();

        let next_spec = spec("ang_vel:3, gravity_b:3", 2, "frame_major");
        let mut next = ObsAssembler::new(&next_spec, 0).unwrap();
        let mut current = inputs(&joints, &last_action);
        current.ang_vel = [0.7; 3];
        next.assemble(&current).unwrap();
        next.inherit_history(&previous);

        assert!((next.input[0] - 0.1).abs() < 1e-6);
        assert!((next.input[6] - 0.7).abs() < 1e-6);
        // `gravity_b` was not in the previous layout, so it keeps -1.
        assert!((next.input[5] + 1.0).abs() < 1e-6);
    }

    #[test]
    fn motion_command_needs_a_clip_of_the_right_size() {
        let spec = spec("ang_vel:3, motion_command:46", 1, "frame_major");
        let mut assembler = ObsAssembler::new(&spec, 0).unwrap();
        let joints = joint_state();
        let last = [0.0f32; JOINT_COUNT];

        let error = assembler
            .assemble(&inputs(&joints, &last))
            .unwrap_err()
            .to_string();
        assert!(error.contains("motion clip"), "{error}");

        let short = [0.0f32; 10];
        let error = assembler
            .assemble(&ObsInputs {
                motion: Some(&short),
                ..inputs(&joints, &last)
            })
            .unwrap_err()
            .to_string();
        assert!(error.contains("expected 46"), "{error}");

        let motion = [1.0f32; 2 * JOINT_COUNT];
        let frame = assembler
            .assemble(&ObsInputs {
                motion: Some(&motion),
                ..inputs(&joints, &last)
            })
            .unwrap();
        assert!((frame.input[3] - 1.0).abs() < 1e-6);
        assert!((frame.input[48] - 1.0).abs() < 1e-6);
    }

    #[test]
    fn history_taps_are_stacked_in_both_orders() {
        for order in ["frame_major", "obs_major"] {
            let spec = spec("ang_vel:3@1|0, dof_pos:23", 2, order);
            let mut assembler = ObsAssembler::new(&spec, 0).unwrap();
            assert_eq!(assembler.frame_dim(), 26);
            assert_eq!(assembler.input_dim(), 52);

            let joints = joint_state();
            let last = [0.0f32; JOINT_COUNT];
            let frame = assembler.assemble(&inputs(&joints, &last)).unwrap();
            assert_eq!(frame.input.len(), 52);
            // The tapped term only contributes two frames, not four.
            let filled = frame.input.iter().filter(|value| **value != 0.0).count();
            assert!(filled > 0, "{order}: nothing was assembled");
        }
    }

    #[test]
    fn gravity_body_handles_a_zero_quaternion() {
        assert_eq!(gravity_body([0.0, 0.0, 0.0, 0.0]), [0.0, 0.0, -1.0]);
        // And an unnormalised one is normalised first.
        let scaled = gravity_body([0.0, 0.0, 0.0, 2.0]);
        assert!((scaled[2] + 1.0).abs() < 1e-6, "{scaled:?}");
    }
}
