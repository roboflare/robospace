//! Fixed-rate engine: control ticks, telemetry assembly and run reports.
//!
//! The engine owns the only mutable simulation state. Every front end reads a
//! [`Snapshot`] and never derives state of its own, which is what keeps the
//! desktop view, the web dashboard and the recorded run identical.
//!
//! Physics sits behind [`Backend`]: MuJoCo when the `mujoco` feature is
//! compiled in and a model was supplied, otherwise the first-order kinematic
//! tracker. A report always names the backend that actually ran.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use crate::boards::{RdkX5, TriOne};
use crate::cmd::{ClipRange, CmdLimiter, VelocitySource};
use crate::devices::Battery;
use crate::metrics::{GaitMetrics, GaitTracker, OdomMode, Odometry};
use crate::policy::obs::gravity_body;
use crate::policy::{ActuatorMode, MotionClip, PdController, PolicyRunner, StandController};
use crate::protocol::{
    BaseState, CanChannel, CanState, CmdVel, FaultKind, FootState, ImuSample, JointState,
    OdomState, PolicySource, PolicyState, Pose, PowerState, Snapshot, Terrain,
};
use crate::rng::SplitMix64;
use crate::{CAN_CHANNELS, Error, JOINT_COUNT, Result};

use super::ContactPoint;
use super::kinematics::Kinematics;
#[cfg(feature = "mujoco")]
use super::mujoco::{ActuatorGains, MujocoOptions, MujocoSim};
use super::robot::RobotModel;
use super::terrain::TerrainSpec;

/// Fall threshold used by the standing controller, matching the specs'
/// `gravity_z_upper`.
const STAND_FALL_THRESHOLD: f32 = -0.5;

/// Fallback hip height when a description has no foot links to solve from.
///
/// The pinned RPO model carries foot meshes, so the kinematic backend normally
/// derives the height from FK instead of using this constant.
const KINEMATIC_FALLBACK_BASE_Z: f32 = 0.75;

/// Orientation of a robot lying on its back, `x, y, z, w`.
///
/// A −90° pitch puts the spine horizontal with the belly up, which is where
/// the get-up policy expects to start.
const LYING_BACK: [f32; 4] = [0.0, -0.707_106_77, 0.0, 0.707_106_77];

/// Clip range used until the caller installs the active spec's `clip_cmd`.
const UNCLIPPED_CMD: ClipRange = [
    f32::NEG_INFINITY,
    f32::INFINITY,
    f32::NEG_INFINITY,
    f32::INFINITY,
    f32::NEG_INFINITY,
    f32::INFINITY,
];

/// Runtime options for one engine instance.
#[derive(Debug, Clone, PartialEq)]
pub struct EngineConfig {
    /// Physics/telemetry tick rate, Hz.
    pub rate_hz: u32,
    /// Target real-time factor; `0` runs as fast as possible.
    pub realtime_factor: f32,
    /// Pin the base instead of simulating a floating base.
    pub fixed_base: bool,
    /// Reproducible RNG seed.
    pub seed: u64,
    /// MuJoCo timestep, seconds.
    pub mujoco_timestep: f64,
    /// Physics substeps per tick.
    pub substeps: u32,
    /// Torque or position actuators.
    pub actuator_mode: ActuatorMode,
    /// How `/odom` is produced.
    pub odom_mode: OdomMode,
    /// Standard deviation of the noise added to the policy's observations.
    pub obs_noise: f32,
    /// Delay between a policy action and the joint targets, ms.
    pub act_latency_ms: f32,
    /// Standard deviation of the initial joint pose jitter, rad.
    pub init_jitter: f32,
}

impl Default for EngineConfig {
    fn default() -> Self {
        Self {
            rate_hz: 1000,
            realtime_factor: 1.0,
            fixed_base: false,
            seed: 0,
            mujoco_timestep: 0.001,
            substeps: 1,
            actuator_mode: ActuatorMode::PdTorque,
            odom_mode: OdomMode::GroundTruth,
            obs_noise: 0.0,
            act_latency_ms: 0.0,
            init_jitter: 0.0,
        }
    }
}

impl EngineConfig {
    /// Joint control rate. The deploy stack runs 250 Hz control with 50 Hz
    /// inference, i.e. one control tick every four 1 ms physics ticks.
    pub fn control_hz(&self) -> u32 {
        (self.rate_hz / 4).max(1)
    }
}

/// One scenario run, as reported by `sim run`.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RunReport {
    pub scenario: String,
    /// `kinematic` or `mujoco`; never guessed, always the backend that ran.
    pub backend: String,
    pub terrain: Terrain,
    pub fixed_base: bool,
    /// True when `--fixed-base` had to fall back to zero gravity.
    pub gravity_fallback: bool,
    pub duration_s: f32,
    pub ticks: u64,
    pub sim_time: f64,
    pub realtime_factor: f32,
    pub fell: bool,
    pub fall_time: Option<f64>,
    /// Largest `|target − position|` over all joints and ticks, rad.
    pub max_tracking_error: f32,
    pub final_tracking_error: f32,
    pub distance_m: f32,
    /// Base height above the world origin at the end of the run, m.
    pub base_height_m: f32,
    /// Contacts of the final tick, as reported by the physics backend.
    pub contacts: Vec<ContactPoint>,
    /// Gait quality: steps, cadence, stride, slip, tracking, drift, CoT, tilt.
    pub gait: GaitMetrics,
    /// RMSE against the motion clip's reference pose, when one was running.
    pub motion_rmse: Option<f32>,
    /// `/odom` at the end of the run.
    pub odom: OdomState,
    pub policy: PolicyState,
    pub power: PowerState,
    pub can: CanState,
}

/// Physics backend behind the engine.
enum Backend {
    /// First-order joint tracking; no dynamics.
    Kinematic(Box<Kinematics>),
    /// MuJoCo dynamics.
    #[cfg(feature = "mujoco")]
    Mujoco(Box<MujocoSim>),
}

impl Backend {
    fn name(&self) -> &'static str {
        match self {
            Self::Kinematic(_) => "kinematic",
            #[cfg(feature = "mujoco")]
            Self::Mujoco(_) => "mujoco",
        }
    }

    fn position(&self) -> [f32; JOINT_COUNT] {
        match self {
            Self::Kinematic(kinematics) => kinematics.position(),
            #[cfg(feature = "mujoco")]
            Self::Mujoco(sim) => to_array(&sim.positions()),
        }
    }

    fn velocity(&self) -> [f32; JOINT_COUNT] {
        match self {
            Self::Kinematic(kinematics) => kinematics.velocity(),
            #[cfg(feature = "mujoco")]
            Self::Mujoco(sim) => to_array(&sim.velocities()),
        }
    }

    fn torque(&self) -> [f32; JOINT_COUNT] {
        match self {
            Self::Kinematic(kinematics) => kinematics.torque(),
            #[cfg(feature = "mujoco")]
            Self::Mujoco(sim) => to_array(&sim.torques()),
        }
    }

    /// Largest absolute deviation from the commanded joint angles, rad.
    fn tracking_error(&self, targets: &[f32; JOINT_COUNT]) -> f32 {
        let position = self.position();
        (0..JOINT_COUNT)
            .map(|index| (targets[index] - position[index]).abs())
            .fold(0.0, f32::max)
    }

    fn is_kinematic(&self) -> bool {
        matches!(self, Self::Kinematic(_))
    }

    fn base(&self) -> (Pose, [f32; 3], [f32; 3]) {
        match self {
            Self::Kinematic(_) => (Pose::default(), [0.0; 3], [0.0; 3]),
            #[cfg(feature = "mujoco")]
            Self::Mujoco(sim) => {
                let (linear, angular) = sim.base_velocity();
                (sim.base_pose(), linear, angular)
            }
        }
    }

    fn imu(&self) -> ImuSample {
        match self {
            Self::Kinematic(_) => ImuSample::default(),
            #[cfg(feature = "mujoco")]
            Self::Mujoco(sim) => sim.imu(),
        }
    }

    fn contacts(&self) -> Vec<ContactPoint> {
        match self {
            Self::Kinematic(_) => Vec::new(),
            #[cfg(feature = "mujoco")]
            Self::Mujoco(sim) => sim.contacts(),
        }
    }

    /// Left and right foot state; the kinematic backend has no feet.
    fn feet(&self) -> [FootState; 2] {
        match self {
            Self::Kinematic(_) => [FootState::default(); 2],
            #[cfg(feature = "mujoco")]
            Self::Mujoco(sim) => sim.feet(),
        }
    }

    /// Reset the joints and put the base in `orientation`, then settle on the
    /// ground. Backends without a floating base ignore the base pose.
    fn reset_at(&mut self, position: [f32; JOINT_COUNT], base: Option<Pose>) {
        match self {
            Self::Kinematic(kinematics) => **kinematics = Kinematics::with_position(position),
            #[cfg(feature = "mujoco")]
            Self::Mujoco(sim) => sim.reset_pose_at(&position, base),
        }
        #[cfg(not(feature = "mujoco"))]
        let _ = base;
    }

    /// Advance one tick with the given torque and joint targets.
    fn advance(
        &mut self,
        dt: f32,
        targets: [f32; JOINT_COUNT],
        torque: [f32; JOINT_COUNT],
        mode: ActuatorMode,
    ) -> Result<()> {
        #[cfg(not(feature = "mujoco"))]
        let _ = mode;
        match self {
            Self::Kinematic(kinematics) => {
                kinematics.set_target(targets);
                kinematics.step(dt, torque);
                Ok(())
            }
            #[cfg(feature = "mujoco")]
            Self::Mujoco(sim) => {
                match mode {
                    ActuatorMode::PdTorque => sim.set_torque(&torque)?,
                    ActuatorMode::Position => sim.set_position(&targets)?,
                }
                sim.step();
                Ok(())
            }
        }
    }

    fn gravity_fallback(&self) -> bool {
        match self {
            Self::Kinematic(_) => false,
            #[cfg(feature = "mujoco")]
            Self::Mujoco(sim) => sim.gravity_fallback(),
        }
    }
}

/// Resize a backend vector into the canonical joint array.
#[cfg(feature = "mujoco")]
fn to_array(values: &[f32]) -> [f32; JOINT_COUNT] {
    let mut out = [0.0; JOINT_COUNT];
    for (slot, value) in out.iter_mut().zip(values) {
        *slot = *value;
    }
    out
}

/// Perturb the observation the policy sees, not the physics.
///
/// A real deploy stack feeds the policy motor feedback and an IMU estimate,
/// both of which are noisy; `--obs-noise` reproduces that without touching the
/// simulated state, so the metrics stay comparable to a noise-free run.
fn apply_obs_noise(
    noise: f32,
    rng: &mut SplitMix64,
    joints: &mut JointState,
    quat: &mut [f32; 4],
    gyro: &mut [f32; 3],
) {
    if noise <= 0.0 {
        return;
    }
    for value in joints.position.iter_mut() {
        *value += noise * rng.normal();
    }
    for value in joints.velocity.iter_mut() {
        *value += noise * 10.0 * rng.normal();
    }
    for value in gyro.iter_mut() {
        *value += noise * 10.0 * rng.normal();
    }

    // A small rotation, as `w = 1, v = σ/2 · N(0,1)` then normalised.
    let delta = [
        0.5 * noise * rng.normal(),
        0.5 * noise * rng.normal(),
        0.5 * noise * rng.normal(),
        1.0,
    ];
    *quat = quat_mul(*quat, delta);
}

/// Put a kinematic base on the ground using the lower foot sole from FK.
///
/// MuJoCo already publishes a physical base pose and must not be adjusted.
fn grounded_base(
    robot: &RobotModel,
    pose: Pose,
    positions: &[f32; JOINT_COUNT],
    kinematic: bool,
) -> Pose {
    if !kinematic {
        return pose;
    }
    let mut pose = pose;
    pose.position[2] = robot
        .grounded_base_z(pose, positions)
        .unwrap_or(KINEMATIC_FALLBACK_BASE_Z);
    pose
}

/// `a * b` for `x, y, z, w` quaternions, normalised.
fn quat_mul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    let [ax, ay, az, aw] = a;
    let [bx, by, bz, bw] = b;
    let out = [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ];
    let norm = out.iter().map(|value| value * value).sum::<f32>().sqrt();
    if norm > 0.0 {
        out.map(|value| value / norm)
    } else {
        [0.0, 0.0, 0.0, 1.0]
    }
}

/// The simulation engine.
pub struct Engine {
    robot: RobotModel,
    controller: PdController,
    backend: Backend,
    config: EngineConfig,
    terrain: TerrainSpec,
    battery: Battery,
    tri_one: TriOne,
    rdk: RdkX5,
    motors_per_channel: [u8; CAN_CHANNELS],
    snapshot: Snapshot,
    targets: [f32; JOINT_COUNT],
    rdk_temp_c: f32,
    sim_time: f64,
    wall_start: Instant,
    ticks: u64,
    max_tracking_error: f32,
    /// Neural policy, when one is running.
    policy: Option<Box<PolicyRunner>>,
    /// Standing controller, when the policy chain degraded.
    balance: Option<StandController>,
    /// `gravity_b.z` above which the run is over.
    fall_threshold: f32,
    /// Time since the last control tick.
    control_elapsed: f32,
    /// Time since the last inference tick.
    inference_elapsed: f32,
    /// Clips and optionally ramps the velocity command.
    cmd: CmdLimiter,
    /// Timed command schedule, when the scenario drives the command itself.
    velocity_source: Option<VelocitySource>,
    /// Gait quality accumulator.
    gait: GaitTracker,
    /// `/odom` integrator.
    odom: Odometry,
    /// Seeded disturbances: observation noise and initial pose jitter.
    rng: SplitMix64,
    /// Targets waiting out the actuator latency, oldest first.
    latency: VecDeque<[f32; JOINT_COUNT]>,
    latency_ticks: usize,
    /// Squared error against the motion clip's reference, and its sample count.
    motion_sq_error: f64,
    motion_samples: u64,
    /// Faults injected from a front end, in insertion order.
    faults: Vec<FaultKind>,
}

impl Engine {
    /// Engine on the kinematic backend.
    pub fn new(
        robot: RobotModel,
        controller: PdController,
        terrain: TerrainSpec,
        config: EngineConfig,
    ) -> Result<Self> {
        let backend = Backend::Kinematic(Box::new(Kinematics::with_position(
            controller.default_angle(),
        )));
        Self::with_backend(robot, controller, terrain, config, backend)
    }

    /// Engine on the MuJoCo backend, compiled from `mjcf`.
    #[cfg(feature = "mujoco")]
    pub fn with_mujoco(
        robot: RobotModel,
        controller: PdController,
        terrain: TerrainSpec,
        config: EngineConfig,
        mjcf: &std::path::Path,
    ) -> Result<Self> {
        let options = MujocoOptions {
            timestep: config.mujoco_timestep,
            substeps: config.substeps,
            fixed_base: config.fixed_base,
            friction: terrain.friction,
            slope_deg: terrain.slope_deg,
            actuator: config.actuator_mode,
            gains: ActuatorGains {
                kp: controller.kp(),
                kd: controller.kd(),
                limits: controller.limits(),
            },
        };
        let mut sim = MujocoSim::load(mjcf, &options)?;
        let driven = sim.positions().len();
        if driven != JOINT_COUNT {
            return Err(Error::Physics(format!(
                "{} drives {driven} joints, expected {JOINT_COUNT}",
                mjcf.display()
            )));
        }
        sim.reset_pose(&controller.default_angle());
        Self::with_backend(
            robot,
            controller,
            terrain,
            config,
            Backend::Mujoco(Box::new(sim)),
        )
    }

    fn with_backend(
        robot: RobotModel,
        controller: PdController,
        terrain: TerrainSpec,
        config: EngineConfig,
        backend: Backend,
    ) -> Result<Self> {
        let mut motors_per_channel = [0u8; CAN_CHANNELS];
        for index in 0..JOINT_COUNT {
            if let Some(binding) = robot.binding(index) {
                motors_per_channel[usize::from(binding.channel)] += 1;
            }
        }

        let targets = controller.default_angle();
        let mut snapshot = Snapshot {
            terrain: terrain.terrain,
            running: true,
            ..Snapshot::default()
        };
        snapshot.policy = PolicyState {
            source: PolicySource::Stand,
            spec: "stand".to_string(),
            model: String::new(),
            sha256: None,
            fallback_reason: None,
            inference_hz: 0.0,
            obs_dim: 0,
            action_dim: JOINT_COUNT,
        };
        snapshot.joints.position = targets;
        snapshot.joints.target = targets;
        snapshot.cmd = CmdVel::zero();
        let (pose, lin_vel, ang_vel) = backend.base();
        let pose = grounded_base(&robot, pose, &targets, backend.is_kinematic());
        snapshot.base = BaseState {
            pose,
            lin_vel,
            ang_vel,
        };

        let gait = GaitTracker::new(robot.total_mass());
        let odom = Odometry::new(config.odom_mode, config.seed);
        let latency_ticks =
            (f64::from(config.act_latency_ms) * 1e-3 * f64::from(config.control_hz()))
                .round()
                .max(0.0) as usize;
        let rng = SplitMix64::new(config.seed);

        Ok(Self {
            robot,
            controller,
            backend,
            config,
            terrain,
            battery: Battery::new(Default::default())?,
            tri_one: TriOne::load()?,
            rdk: RdkX5::load()?,
            motors_per_channel,
            snapshot,
            targets,
            rdk_temp_c: 25.0,
            sim_time: 0.0,
            wall_start: Instant::now(),
            ticks: 0,
            max_tracking_error: 0.0,
            policy: None,
            balance: None,
            fall_threshold: STAND_FALL_THRESHOLD,
            control_elapsed: 0.0,
            inference_elapsed: 0.0,
            cmd: CmdLimiter::new(UNCLIPPED_CMD, 0.0),
            velocity_source: None,
            gait,
            odom,
            rng,
            latency: VecDeque::new(),
            latency_ticks,
            motion_sq_error: 0.0,
            motion_samples: 0,
            faults: Vec::new(),
        })
    }

    /// Run `runner` at its own rate, replacing the scenario's joint targets.
    ///
    /// The engine keeps the deploy stack's timing: physics at `rate_hz`,
    /// control at `rate_hz / 4` and inference at the spec's
    /// `dt × decimation` (50 Hz for the official policy).
    pub fn attach_policy(&mut self, runner: PolicyRunner) {
        self.fall_threshold = runner.gravity_z_upper();
        self.snapshot.policy = PolicyState {
            source: PolicySource::User,
            spec: String::new(),
            model: String::new(),
            sha256: None,
            fallback_reason: None,
            inference_hz: 1.0 / runner.period(),
            obs_dim: runner.obs_dim(),
            action_dim: runner.action_dim(),
        };
        self.policy = Some(Box::new(runner));
        self.balance = None;
        self.control_elapsed = 0.0;
        self.inference_elapsed = 0.0;
    }

    /// Hold the default pose with IMU feedback; no neural policy runs.
    pub fn attach_balance(&mut self, controller: StandController) {
        self.targets = controller.default_targets();
        self.fall_threshold = STAND_FALL_THRESHOLD;
        self.snapshot.policy = PolicyState {
            source: PolicySource::Stand,
            spec: "stand".to_string(),
            model: String::new(),
            sha256: None,
            fallback_reason: None,
            inference_hz: 0.0,
            obs_dim: 0,
            action_dim: JOINT_COUNT,
        };
        self.balance = Some(controller);
        self.policy = None;
        self.control_elapsed = 0.0;
    }

    /// Publish provenance, including the fallback reason, in every snapshot.
    pub fn set_policy_state(&mut self, state: PolicyState) {
        self.snapshot.policy = state;
    }

    pub fn policy_source(&self) -> PolicySource {
        self.snapshot.policy.source
    }

    pub fn snapshot(&self) -> &Snapshot {
        &self.snapshot
    }

    pub fn robot(&self) -> &RobotModel {
        &self.robot
    }

    pub fn config(&self) -> &EngineConfig {
        &self.config
    }

    pub fn terrain(&self) -> &TerrainSpec {
        &self.terrain
    }

    /// `kinematic` or `mujoco`.
    pub fn backend(&self) -> &'static str {
        self.backend.name()
    }

    pub fn default_targets(&self) -> [f32; JOINT_COUNT] {
        self.controller.default_angle()
    }

    /// Set joint targets, clamped to the joint range.
    pub fn set_targets(&mut self, targets: [f32; JOINT_COUNT]) {
        self.targets = self.controller.clamp(targets);
    }

    /// Name the scenario in every snapshot of this run.
    pub fn set_scenario(&mut self, name: &str) {
        self.snapshot.scenario = Some(name.to_string());
    }

    /// Record why the run stopped, for the front ends and the report.
    pub fn set_error(&mut self, error: Option<String>) {
        self.snapshot.error = error;
    }

    /// Publish whether the caller is stepping this engine.
    ///
    /// Pausing is a host decision (the web server stops calling [`Engine::step`]
    /// when the user hits pause), but every front end needs to see it, so the
    /// flag travels in the snapshot.
    pub fn set_paused(&mut self, paused: bool) {
        self.snapshot.paused = paused;
    }

    /// Inject or clear a fault.
    ///
    /// Only the faults the simulated hardware can actually express are
    /// accepted; `external_force` and `motor_over_temp` need the interface
    /// hooks that arrive with the P7 bring-up, and silently accepting them
    /// would let a UI claim it injected something it did not.
    pub fn set_fault(&mut self, kind: FaultKind, enabled: bool) -> Result<()> {
        if matches!(kind, FaultKind::ExternalForce | FaultKind::MotorOverTemp) {
            return Err(Error::Config(format!(
                "fault `{}` needs the interface-level bring-up planned for P7; \
                 available faults: can_drop, can_bus_off, imu_dropout, battery_sag",
                kind.as_str()
            )));
        }
        if enabled {
            if !self.faults.contains(&kind) {
                self.faults.push(kind);
            }
        } else {
            self.faults.retain(|fault| *fault != kind);
        }
        self.snapshot.faults = self.faults.clone();
        Ok(())
    }

    /// True when `kind` is currently injected.
    pub fn has_fault(&self, kind: FaultKind) -> bool {
        self.faults.contains(&kind)
    }

    /// Start the run from a given joint pose at rest.
    ///
    /// The deploy stack powers up wherever the motors happen to be and then
    /// ramps to the default pose; a scenario that starts away from its target
    /// therefore exercises the same transient.
    pub fn reset_pose(&mut self, position: [f32; JOINT_COUNT]) {
        self.reset_pose_with(position, None);
    }

    fn reset_pose_with(&mut self, position: [f32; JOINT_COUNT], base: Option<Pose>) {
        // A seeded run starts from a slightly different pose every seed; that
        // is what makes `bench --seeds` explore more than one initial state.
        self.rng.reseed(self.config.seed);
        let position = if self.config.init_jitter > 0.0 {
            let mut jittered = position;
            for value in jittered.iter_mut() {
                *value += self.config.init_jitter * self.rng.normal();
            }
            self.controller.clamp(jittered)
        } else {
            position
        };

        self.backend.reset_at(position, base);
        self.max_tracking_error = 0.0;
        self.snapshot.joints.position = position;
        self.snapshot.joints.velocity = [0.0; JOINT_COUNT];
        self.snapshot.joints.torque = [0.0; JOINT_COUNT];
        if let Some(policy) = self.policy.as_mut() {
            policy.reset();
            self.targets = policy.targets();
        }
        self.control_elapsed = 0.0;
        self.inference_elapsed = 0.0;
        self.motion_sq_error = 0.0;
        self.motion_samples = 0;
        self.latency.clear();
        self.latency
            .extend(std::iter::repeat_n(position, self.latency_ticks));

        // Metrics start from wherever the robot was put down.
        let (pose, _, _) = self.backend.base();
        self.gait.reset();
        self.odom.reset(&pose);
        self.snapshot.gait = Default::default();
        self.snapshot.odom = self.odom.state();
        // A reset starts a new run, so a previous fall no longer applies.
        self.snapshot.running = true;
        self.snapshot.faults = self.faults.clone();
    }

    /// Start from `base` in the world, e.g. the first frame of a get-up clip.
    pub fn reset_pose_at(&mut self, position: [f32; JOINT_COUNT], base: Pose) {
        self.reset_pose_with(position, Some(base));
    }

    /// Start lying on the back, for clips that do not record their base pose.
    pub fn reset_pose_lying(&mut self, position: [f32; JOINT_COUNT]) {
        self.reset_pose_with(
            position,
            Some(Pose {
                position: [0.0; 3],
                orientation: LYING_BACK,
            }),
        );
    }

    /// Set the desired base velocity (used from the walking stage on).
    ///
    /// The value is published through [`Engine::cmd`]: clipped against the
    /// active spec's `clip_cmd` and, when `--cmd-ramp` is non-zero, ramped over
    /// that many seconds. With the default zero ramp the clipped value is
    /// published immediately, exactly like the deploy stack.
    pub fn set_cmd(&mut self, cmd: CmdVel) {
        self.cmd.set_target(cmd);
        if self.cmd.ramp_s() <= 0.0 {
            self.snapshot.cmd = self.cmd.step(0.0);
        }
    }

    /// Install the active policy spec's `clip_cmd` and the optional ramp.
    pub fn set_cmd_limits(&mut self, clip: ClipRange, ramp_s: f32) {
        self.cmd.set_clip(clip);
        self.cmd.set_ramp_s(ramp_s);
        self.snapshot.cmd = self.cmd.step(0.0);
    }

    /// The command published on the last tick.
    pub fn cmd(&self) -> CmdVel {
        self.cmd.current()
    }

    /// True when the running policy is following a motion clip.
    pub fn has_motion(&self) -> bool {
        self.policy
            .as_ref()
            .is_some_and(|policy| policy.has_motion())
    }

    /// Reference joint positions of the motion clip, when one is running.
    pub fn motion_reference(&self) -> Option<[f32; JOINT_COUNT]> {
        self.policy
            .as_ref()
            .and_then(|policy| policy.motion_reference())
    }

    /// Give the running policy a motion clip to follow.
    pub fn attach_motion(&mut self, clip: MotionClip) -> Result<()> {
        let Some(policy) = self.policy.as_mut() else {
            return Err(Error::Policy(
                "a motion clip needs a neural policy; none is running".into(),
            ));
        };
        policy.set_motion(clip);
        Ok(())
    }

    /// World pose the motion clip starts from, when it records one.
    pub fn motion_start_base(&self) -> Option<Pose> {
        self.policy
            .as_ref()
            .and_then(|policy| policy.motion_start_base())
    }

    /// RMSE between the joints and the motion reference over the whole run.
    pub fn motion_rmse(&self) -> Option<f32> {
        if self.motion_samples == 0 {
            return None;
        }
        let mean = self.motion_sq_error / self.motion_samples as f64 / JOINT_COUNT as f64;
        Some(mean.sqrt() as f32)
    }

    /// Drive the command from a schedule instead of `set_cmd`.
    ///
    /// The schedule is evaluated against simulated time on every tick, so a
    /// scripted scenario replays identically at any real-time factor.
    pub fn set_velocity_source(&mut self, source: VelocitySource) {
        self.velocity_source = Some(source);
    }

    /// Advance one tick.
    pub fn step(&mut self, dt: f32) -> Result<()> {
        if dt <= 0.0 || !dt.is_finite() {
            return Ok(());
        }

        // The command stream is clipped/ramped at the tick rate, before the
        // control loop reads it, so the policy always sees one value per tick.
        if let Some(source) = &self.velocity_source {
            let cmd = source.at(self.sim_time as f32);
            self.cmd.set_target(cmd);
        }
        self.snapshot.cmd = self.cmd.step(dt);
        self.advance_controllers(dt)?;

        let position = self.backend.position();
        let velocity = self.backend.velocity();
        let torque = self.controller.torque(&self.targets, &position, &velocity);

        self.backend
            .advance(dt, self.targets, torque, self.config.actuator_mode)?;

        self.sim_time += f64::from(dt);
        self.ticks += 1;
        self.max_tracking_error = self
            .max_tracking_error
            .max(self.backend.tracking_error(&self.targets));
        self.update_snapshot(dt, &torque, &velocity);
        self.check_upright();
        Ok(())
    }

    /// Run for `duration_s` seconds of simulated time, or until a fall.
    pub fn run(&mut self, duration_s: f32) -> Result<RunReport> {
        self.run_each(duration_s, |_| Ok(()))
    }

    /// [`Engine::run`], handing every published snapshot to `on_tick`.
    ///
    /// The recorder uses this to write the same snapshots the GUI and the web
    /// client see, so a recording is a run, not a re-simulation of one.
    pub fn run_each<F>(&mut self, duration_s: f32, mut on_tick: F) -> Result<RunReport>
    where
        F: FnMut(&Snapshot) -> Result<()>,
    {
        let dt = 1.0 / self.config.rate_hz as f32;
        let ticks = (duration_s * self.config.rate_hz as f32).round().max(1.0) as u64;
        let realtime = self.config.realtime_factor > 0.0;

        for _ in 0..ticks {
            self.step(dt)?;
            on_tick(&self.snapshot)?;
            if !self.snapshot.running {
                break;
            }
            if realtime {
                let target =
                    Duration::from_secs_f64(self.sim_time / f64::from(self.config.realtime_factor));
                let elapsed = self.wall_start.elapsed();
                if target > elapsed {
                    std::thread::sleep(target - elapsed);
                }
            }
        }

        Ok(self.report())
    }

    /// Step the policy or balance controller at the control rate.
    ///
    /// Inference runs every `dt × decimation` and the target is blended on
    /// every control tick, exactly like the deploy stack's 50 Hz inference
    /// thread feeding a 250 Hz control thread.
    fn advance_controllers(&mut self, dt: f32) -> Result<()> {
        if self.policy.is_none() && self.balance.is_none() {
            return Ok(());
        }
        let control_dt = 1.0 / self.config.control_hz() as f32;
        self.control_elapsed += dt;
        while self.control_elapsed + 1e-9 >= control_dt {
            self.control_elapsed -= control_dt;
            self.control_tick(control_dt)?;
        }
        Ok(())
    }

    fn control_tick(&mut self, dt: f32) -> Result<()> {
        let mut fell = false;

        if self.policy.is_some() {
            self.inference_elapsed += dt;
            let period = self.policy.as_ref().map_or(1.0, |policy| policy.period());
            let infer = self.inference_elapsed + 1e-9 >= period;
            if infer {
                self.inference_elapsed -= period;
            }

            let targets = {
                let dropping_imu = self.has_fault(FaultKind::ImuDropout);
                let Some(policy) = self.policy.as_mut() else {
                    return Ok(());
                };
                if infer {
                    let imu = self.backend.imu();
                    // A dropout hands the policy a frozen, level IMU instead of
                    // the real one: the estimator is what a real drop kills, and
                    // the policy has no way to know it is looking at stale data.
                    let (mut quat, mut gyro) = if dropping_imu {
                        ([0.0, 0.0, 0.0, 1.0], [0.0f32; 3])
                    } else {
                        (imu.orientation, imu.gyro)
                    };
                    let mut joints = JointState {
                        position: self.backend.position(),
                        velocity: self.backend.velocity(),
                        torque: self.backend.torque(),
                        target: self.targets,
                    };
                    apply_obs_noise(
                        self.config.obs_noise,
                        &mut self.rng,
                        &mut joints,
                        &mut quat,
                        &mut gyro,
                    );
                    let cmd = self.snapshot.cmd;
                    fell = policy.infer(&joints, quat, gyro, [cmd.vx, cmd.vy, cmd.yaw], false)?;
                }
                policy.ramp(dt);
                policy.targets()
            };
            self.targets = self.controller.clamp(targets);
        } else if let Some(balance) = &self.balance {
            let imu = self.backend.imu();
            let (_, lin_vel, _) = self.backend.base();
            self.targets =
                self.controller
                    .clamp(balance.targets(imu.orientation, imu.gyro, lin_vel));
        }

        self.apply_actuator_latency();

        if fell {
            self.record_fall();
        }
        Ok(())
    }

    /// Delay the joint targets by the configured actuator latency.
    ///
    /// The queue is pre-filled at reset, so the run starts with the pipe full
    /// instead of replaying the initial pose as a spurious first command.
    fn apply_actuator_latency(&mut self) {
        if self.latency_ticks == 0 {
            return;
        }
        let produced = self.targets;
        let delayed = self.latency.pop_front().unwrap_or(produced);
        self.latency.push_back(produced);
        self.targets = delayed;
    }

    /// End the run when the body has tipped past the fall threshold.
    fn check_upright(&mut self) {
        if self.policy.is_none() && self.balance.is_none() {
            return;
        }
        if self.snapshot.gait.fall_time.is_some() {
            return;
        }
        if gravity_body(self.snapshot.imu.orientation)[2] > self.fall_threshold {
            self.record_fall();
        }
    }

    fn record_fall(&mut self) {
        if self.snapshot.gait.fall_time.is_none() {
            self.snapshot.gait.fall_time = Some(self.sim_time);
            self.snapshot.running = false;
        }
    }

    pub fn report(&self) -> RunReport {
        RunReport {
            scenario: self
                .snapshot
                .scenario
                .clone()
                .unwrap_or_else(|| "stand".to_string()),
            backend: self.backend.name().to_string(),
            terrain: self.terrain.terrain,
            fixed_base: self.config.fixed_base,
            gravity_fallback: self.backend.gravity_fallback(),
            duration_s: self.sim_time as f32,
            ticks: self.ticks,
            sim_time: self.sim_time,
            realtime_factor: self.snapshot.realtime_factor,
            fell: self.snapshot.gait.fall_time.is_some(),
            fall_time: self.snapshot.gait.fall_time,
            max_tracking_error: self.max_tracking_error,
            final_tracking_error: self.backend.tracking_error(&self.targets),
            distance_m: self.snapshot.gait.distance_m,
            base_height_m: self.snapshot.base.pose.position[2],
            contacts: self.backend.contacts(),
            gait: self.gait.metrics(self.snapshot.gait.fall_time),
            motion_rmse: self.motion_rmse(),
            odom: self.snapshot.odom,
            policy: self.snapshot.policy.clone(),
            power: self.snapshot.power,
            can: self.snapshot.can,
        }
    }

    fn update_snapshot(
        &mut self,
        dt: f32,
        torque: &[f32; JOINT_COUNT],
        velocity: &[f32; JOINT_COUNT],
    ) {
        let positions = self.backend.position();
        let (pose, lin_vel, ang_vel) = self.backend.base();
        let pose = grounded_base(&self.robot, pose, &positions, self.backend.is_kinematic());
        let imu = self.backend.imu();
        let feet = self.backend.feet();

        self.snapshot.seq += 1;
        self.snapshot.sim_time = self.sim_time;
        self.snapshot.wall_time = self.wall_start.elapsed().as_secs_f64();
        self.snapshot.realtime_factor = if self.snapshot.wall_time > 0.0 {
            (self.sim_time / self.snapshot.wall_time) as f32
        } else {
            0.0
        };
        self.snapshot.joints.position = positions;
        self.snapshot.joints.velocity = self.backend.velocity();
        self.snapshot.joints.torque = self.backend.torque();
        self.snapshot.joints.target = self.targets;
        self.snapshot.base = BaseState {
            pose,
            lin_vel,
            ang_vel,
        };
        self.snapshot.imu = imu;
        self.snapshot.policy.inference_hz = self
            .policy
            .as_ref()
            .map_or(0.0, |policy| 1.0 / policy.period());

        self.update_metrics(dt, &pose, &lin_vel, &ang_vel, &feet, torque, velocity);
        self.update_power(dt, torque, velocity);
        self.update_can();
    }

    /// Feed the gait tracker and the odometry, then publish both.
    #[allow(clippy::too_many_arguments)]
    fn update_metrics(
        &mut self,
        dt: f32,
        pose: &Pose,
        lin_vel: &[f32; 3],
        ang_vel: &[f32; 3],
        feet: &[FootState; 2],
        torque: &[f32; JOINT_COUNT],
        velocity: &[f32; JOINT_COUNT],
    ) {
        let cmd = self.snapshot.cmd;
        let time = self.sim_time as f32;
        self.gait.update(
            time, dt, pose, lin_vel, ang_vel, cmd, feet, torque, velocity,
        );

        let yaw = crate::metrics::yaw_of(pose.orientation);
        let (vx, vy) = crate::metrics::body_velocity(lin_vel, yaw);
        let tracking_error = [vx - cmd.vx, vy - cmd.vy, ang_vel[2] - cmd.yaw];

        self.odom.update(pose);
        self.snapshot.gait = self
            .gait
            .state(feet, tracking_error, self.snapshot.gait.fall_time);
        self.snapshot.odom = self.odom.state();

        if let Some(reference) = self
            .policy
            .as_ref()
            .and_then(|policy| policy.motion_reference())
        {
            let position = self.snapshot.joints.position;
            let mut sum = 0.0f64;
            for (actual, expected) in position.iter().zip(reference) {
                let error = f64::from(actual - expected);
                sum += error * error;
            }
            self.motion_sq_error += sum;
            self.motion_samples += 1;
        }
    }

    fn update_power(
        &mut self,
        dt: f32,
        torque: &[f32; JOINT_COUNT],
        velocity: &[f32; JOINT_COUNT],
    ) {
        let mut branch_power = [0.0f32; CAN_CHANNELS];
        for index in 0..JOINT_COUNT {
            let channel = self
                .robot
                .binding(index)
                .map_or(0, |binding| usize::from(binding.channel));
            branch_power[channel] += (torque[index] * velocity[index]).abs();
        }
        let battery_voltage = self.battery.open_circuit_voltage().max(1.0);
        let branch_current = branch_power.map(|power| power / battery_voltage);

        // The RDK X5 sits on the 5 V rail; its load follows the control loop.
        let rdk_power = self.rdk.power_w(0.2);
        let rail5v_current = rdk_power / 5.0;
        let input_power = self.tri_one.input_power_w(rail5v_current, branch_current);
        let battery_current = input_power / battery_voltage;
        let reading = self.battery.step(dt, battery_current);

        // A sagging pack is the classic 13S failure: the terminal voltage
        // collapses under load while the open-circuit estimate stays high.
        let sag = if self.has_fault(FaultKind::BatterySag) {
            2.5
        } else {
            0.0
        };

        self.rdk_temp_c = self.rdk.thermal_step(self.rdk_temp_c, rdk_power, 25.0, dt);

        self.snapshot.power = PowerState {
            battery_voltage: (reading.voltage - sag).max(1.0),
            battery_current,
            battery_soc: reading.soc,
            branch_current,
            rail5v_voltage: 5.0,
            rail5v_current,
            total_power_w: input_power,
            rdk_temp_c: self.rdk_temp_c,
            rdk_throttled: self.rdk.is_throttled(self.rdk_temp_c),
        };
    }

    fn update_can(&mut self) {
        // Commands and feedback for every motor, twice per control tick.
        let control_hz = f32::from(self.config.control_hz() as u16);
        let dropping = self.has_fault(FaultKind::CanDrop);
        let bus_off = self.has_fault(FaultKind::CanBusOff);
        let mut channels = [CanChannel::default(); CAN_CHANNELS];
        for (index, channel) in channels.iter_mut().enumerate() {
            let frames_per_s = f32::from(self.motors_per_channel[index]) * 2.0 * control_hz;
            *channel = CanChannel {
                load: (frames_per_s * 111e-6).min(1.0),
                frames_per_s: frames_per_s as u32,
                // One frame in ten is lost while the drop fault is active.
                errors: if dropping {
                    (self.ticks as u32 / 5) + 1
                } else {
                    0
                },
                bus_off,
            };
        }
        self.snapshot.can = CanState { channels };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::policy::motion::FRAME_LEN;
    use crate::sim::robot::tests::canonical_model;

    /// Kinematic harness: no bundle, no MuJoCo, deterministic.
    fn controller() -> PdController {
        PdController::new(
            [60.0; JOINT_COUNT],
            [1.0; JOINT_COUNT],
            [0.0; JOINT_COUNT],
            [[-0.5, 0.5]; JOINT_COUNT],
            [40.0; JOINT_COUNT],
        )
    }

    fn terrain() -> TerrainSpec {
        TerrainSpec {
            terrain: Terrain::Flat,
            bundle_path: "description/mjcf/rpo.xml".to_string(),
            path: std::path::PathBuf::from("unused.xml"),
            friction: None,
            slope_deg: None,
        }
    }

    fn engine_with(config: EngineConfig) -> Engine {
        Engine::new(canonical_model(), controller(), terrain(), config).expect("kinematic engine")
    }

    fn engine() -> Engine {
        engine_with(EngineConfig {
            realtime_factor: 0.0,
            ..EngineConfig::default()
        })
    }

    fn tipped() -> Pose {
        Pose {
            position: [0.0; 3],
            orientation: [0.0, -0.707_106_77, 0.0, 0.707_106_77],
        }
    }

    #[test]
    fn the_control_rate_is_a_quarter_of_the_physics_rate() {
        assert_eq!(EngineConfig::default().control_hz(), 250);
        assert_eq!(
            EngineConfig {
                rate_hz: 0,
                ..EngineConfig::default()
            }
            .control_hz(),
            1
        );
    }

    #[test]
    fn a_new_engine_publishes_its_initial_state() {
        let engine = engine();

        assert_eq!(engine.backend(), "kinematic");
        assert_eq!(engine.policy_source(), PolicySource::Stand);
        assert_eq!(engine.default_targets(), [0.0; JOINT_COUNT]);
        assert_eq!(engine.robot().actuated().count(), JOINT_COUNT);
        assert_eq!(engine.terrain().terrain, Terrain::Flat);

        let snapshot = engine.snapshot();
        assert!(snapshot.running);
        assert_eq!(snapshot.terrain, Terrain::Flat);
        assert_eq!(snapshot.cmd, CmdVel::zero());
        assert_eq!(snapshot.joints.target, [0.0; JOINT_COUNT]);
        assert_eq!(snapshot.policy.action_dim, JOINT_COUNT);

        let report = engine.report();
        assert_eq!(report.scenario, "stand");
        assert_eq!(report.backend, "kinematic");
        assert!(!report.fell);
        assert_eq!(report.ticks, 0);
        assert!(!report.fixed_base);
        assert!(!report.gravity_fallback);
    }

    #[test]
    fn a_tick_moves_the_joints_and_counts_the_tick() {
        let mut engine = engine();
        engine.set_targets([0.4; JOINT_COUNT]);
        assert_eq!(engine.targets, [0.4; JOINT_COUNT]);

        engine.step(0.001).unwrap();
        assert_eq!(engine.snapshot().seq, 1);
        assert_eq!(engine.snapshot().joints.target, [0.4; JOINT_COUNT]);
        assert_eq!(engine.report().ticks, 1);
        assert!(
            engine
                .snapshot()
                .joints
                .position
                .iter()
                .any(|value| *value > 0.0),
            "the joints must move toward the new target: {:?}",
            engine.snapshot().joints.position
        );

        // Targets are clamped to the joint range.
        engine.set_targets([5.0; JOINT_COUNT]);
        assert_eq!(engine.targets, [0.5; JOINT_COUNT]);
    }

    #[test]
    fn a_non_finite_tick_is_ignored() {
        let mut engine = engine();
        engine.step(0.0).unwrap();
        engine.step(-1.0).unwrap();
        engine.step(f32::NAN).unwrap();
        assert_eq!(engine.report().ticks, 0);
        assert_eq!(engine.snapshot().seq, 0);
    }

    #[test]
    fn a_run_reports_its_scenario_and_duration() {
        let mut engine = engine();
        engine.set_scenario("walk-straight");

        let report = engine.run(0.05).unwrap();
        assert_eq!(report.scenario, "walk-straight");
        assert_eq!(report.ticks, 50);
        assert!(
            (report.duration_s - 0.05).abs() < 1e-5,
            "{}",
            report.duration_s
        );
        assert!(!report.fell);
        assert_eq!(report.policy.source, PolicySource::Stand);
    }

    #[test]
    fn run_each_hands_every_tick_to_the_callback_and_propagates_errors() {
        let mut engine = engine();
        let mut seen = 0;
        let report = engine
            .run_each(0.01, |_| {
                seen += 1;
                Ok(())
            })
            .unwrap();
        assert_eq!(seen, 10);
        assert_eq!(report.ticks, 10);

        let error = engine
            .run_each(0.01, |_| Err(Error::Scenario("stop here".into())))
            .unwrap_err();
        assert!(error.to_string().contains("stop here"), "{error}");
    }

    #[test]
    fn a_recorded_fall_ends_the_run() {
        let mut engine = engine();
        engine.attach_balance(StandController::new([0.0; JOINT_COUNT]));
        engine.step(0.001).unwrap();
        assert!(engine.snapshot().running);

        engine.record_fall();
        assert!(!engine.snapshot().running);
        let fall_time = engine.snapshot().gait.fall_time.expect("fall time");
        assert_eq!(fall_time, engine.snapshot().sim_time);
        assert!(engine.report().fell);

        // A second fall does not move the timestamp.
        engine.record_fall();
        assert_eq!(engine.snapshot().gait.fall_time, Some(fall_time));

        // And the upright check stops re-recording it.
        engine.step(0.001).unwrap();
        assert_eq!(engine.snapshot().gait.fall_time, Some(fall_time));
    }

    #[test]
    fn a_run_without_a_controller_never_falls() {
        let mut engine = engine();
        engine.reset_pose_at([0.0; JOINT_COUNT], tipped());

        let report = engine.run(0.02).unwrap();
        assert!(!report.fell);
        assert!(engine.snapshot().running);
    }

    #[test]
    fn a_reset_starts_a_new_run() {
        let mut engine = engine();
        engine.attach_balance(StandController::new([0.0; JOINT_COUNT]));
        engine.record_fall();
        assert!(!engine.snapshot().running);

        engine.reset_pose([0.0; JOINT_COUNT]);
        assert!(engine.snapshot().running);
        assert!(engine.snapshot().gait.fall_time.is_none());
        assert_eq!(engine.snapshot().joints.velocity, [0.0; JOINT_COUNT]);
    }

    #[test]
    fn the_kinematic_backend_ignores_the_base_pose() {
        let mut engine = engine();
        engine.attach_balance(StandController::new([0.0; JOINT_COUNT]));
        engine.reset_pose_lying([0.0; JOINT_COUNT]);
        assert!(engine.snapshot().running);

        // The kinematic backend has no floating base, so the lying start does
        // not tip the IMU and the run stays upright. Its reported base still
        // sits at standing height so the renderer can draw both legs.
        let report = engine.run(0.05).unwrap();
        assert!(!report.fell);
        assert_eq!(
            engine.snapshot().base.pose.position,
            [0.0, 0.0, KINEMATIC_FALLBACK_BASE_Z]
        );
        assert_eq!(
            engine.snapshot().base.pose.orientation,
            [0.0, 0.0, 0.0, 1.0]
        );
    }

    #[test]
    fn the_kinematic_backend_reports_a_standing_base_height() {
        let engine = engine();
        let pose = engine.snapshot().base.pose;

        // The model's hip is the base_link; the legs hang below it. A zero
        // height would bury them under the ground in every front end.
        assert_eq!(pose.position, [0.0, 0.0, KINEMATIC_FALLBACK_BASE_Z]);
        assert_eq!(pose.orientation, [0.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn faults_are_injected_once_and_cleared() {
        let mut engine = engine();
        for kind in [
            FaultKind::CanDrop,
            FaultKind::CanBusOff,
            FaultKind::ImuDropout,
            FaultKind::BatterySag,
        ] {
            engine.set_fault(kind, true).unwrap();
            assert!(engine.has_fault(kind));
        }
        assert_eq!(engine.snapshot().faults.len(), 4);

        // Injecting the same fault twice does not duplicate it.
        engine.set_fault(FaultKind::CanDrop, true).unwrap();
        assert_eq!(engine.snapshot().faults.len(), 4);

        engine.set_fault(FaultKind::CanDrop, false).unwrap();
        assert!(!engine.has_fault(FaultKind::CanDrop));
        assert_eq!(engine.snapshot().faults.len(), 3);

        for kind in [FaultKind::ExternalForce, FaultKind::MotorOverTemp] {
            let error = engine.set_fault(kind, true).unwrap_err().to_string();
            assert!(error.contains("P7"), "{error}");
            assert!(!engine.has_fault(kind));
        }
    }

    #[test]
    fn a_reset_keeps_the_injected_faults() {
        let mut engine = engine();
        engine.set_fault(FaultKind::CanBusOff, true).unwrap();
        engine.reset_pose([0.0; JOINT_COUNT]);
        assert!(engine.snapshot().faults.contains(&FaultKind::CanBusOff));
    }

    #[test]
    fn the_command_is_clipped_and_published_immediately() {
        let mut engine = engine();
        engine.set_cmd_limits([-0.5, 0.5, -0.2, 0.2, -1.0, 1.0], 0.0);
        engine.set_cmd(CmdVel {
            vx: 2.0,
            vy: -1.0,
            yaw: 0.5,
        });

        let expected = CmdVel {
            vx: 0.5,
            vy: -0.2,
            yaw: 0.5,
        };
        assert_eq!(engine.cmd(), expected);
        assert_eq!(engine.snapshot().cmd, expected);
    }

    #[test]
    fn a_ramped_command_arrives_gradually() {
        let mut engine = engine();
        engine.set_cmd_limits([-0.5, 0.5, -0.2, 0.2, -1.0, 1.0], 1.0);
        engine.set_cmd(CmdVel {
            vx: 0.4,
            ..CmdVel::zero()
        });
        assert!(
            engine.snapshot().cmd.vx.abs() < 1e-6,
            "the ramp must not jump: {}",
            engine.snapshot().cmd.vx
        );

        engine.step(0.5).unwrap();
        let half_way = engine.snapshot().cmd.vx;
        assert!(half_way > 0.0 && half_way < 0.4, "{half_way}");

        engine.step(0.6).unwrap();
        assert!((engine.snapshot().cmd.vx - 0.4).abs() < 1e-5);
    }

    #[test]
    fn a_velocity_schedule_drives_the_command() {
        let mut engine = engine();
        engine.set_velocity_source(VelocitySource::Schedule(vec![
            (
                0.0,
                CmdVel {
                    vx: 0.2,
                    ..CmdVel::zero()
                },
            ),
            (
                0.02,
                CmdVel {
                    vx: 0.4,
                    ..CmdVel::zero()
                },
            ),
        ]));

        engine.step(0.001).unwrap();
        assert!((engine.snapshot().cmd.vx - 0.2).abs() < 1e-6);

        for _ in 0..25 {
            engine.step(0.001).unwrap();
        }
        assert!((engine.snapshot().cmd.vx - 0.4).abs() < 1e-6);
    }

    #[test]
    fn actuator_latency_holds_the_targets_back() {
        let mut engine = engine_with(EngineConfig {
            realtime_factor: 0.0,
            act_latency_ms: 20.0,
            ..EngineConfig::default()
        });
        engine.reset_pose([0.5; JOINT_COUNT]);
        engine.attach_balance(StandController::new([0.0; JOINT_COUNT]));
        assert_eq!(engine.targets, [0.0; JOINT_COUNT]);

        // One control tick runs every four 1 ms steps; the first one returns
        // the pre-filled reset pose, not the controller's new target.
        for _ in 0..4 {
            engine.step(0.001).unwrap();
        }
        assert_eq!(
            engine.targets, [0.5; JOINT_COUNT],
            "the delayed pose must arrive first"
        );

        // After the pipe has drained the controller target wins.
        for _ in 0..100 {
            engine.step(0.001).unwrap();
        }
        assert_eq!(engine.targets, [0.0; JOINT_COUNT]);
    }

    #[test]
    fn power_and_can_reflect_the_injected_faults() {
        let mut engine = engine();
        engine.step(0.001).unwrap();
        let nominal_voltage = engine.snapshot().power.battery_voltage;
        let channel = engine.snapshot().can.channels[0];
        assert!(channel.frames_per_s > 0);
        assert_eq!(channel.errors, 0);
        assert!(!channel.bus_off);
        assert!(channel.load > 0.0 && channel.load <= 1.0);
        assert!(!engine.snapshot().power.rdk_throttled);

        engine.set_fault(FaultKind::BatterySag, true).unwrap();
        engine.set_fault(FaultKind::CanDrop, true).unwrap();
        engine.set_fault(FaultKind::CanBusOff, true).unwrap();
        engine.step(0.001).unwrap();

        assert!(
            engine.snapshot().power.battery_voltage < nominal_voltage,
            "the sag fault must lower the terminal voltage"
        );
        assert!(engine.snapshot().can.channels[0].errors > 0);
        assert!(engine.snapshot().can.channels[0].bus_off);
    }

    #[test]
    fn pausing_and_errors_travel_in_the_snapshot() {
        let mut engine = engine();
        engine.set_paused(true);
        assert!(engine.snapshot().paused);
        engine.set_paused(false);
        assert!(!engine.snapshot().paused);

        engine.set_error(Some("stopped by the user".to_string()));
        assert_eq!(
            engine.snapshot().error.as_deref(),
            Some("stopped by the user")
        );
        engine.set_error(None);
        assert!(engine.snapshot().error.is_none());
    }

    #[test]
    fn the_motion_helpers_need_a_running_policy() {
        let mut engine = engine();
        assert!(!engine.has_motion());
        assert!(engine.motion_reference().is_none());
        assert!(engine.motion_start_base().is_none());
        assert!(engine.motion_rmse().is_none());

        let clip = MotionClip::from_frames(50, vec![[0.0; FRAME_LEN]; 2]).unwrap();
        let error = engine.attach_motion(clip).unwrap_err().to_string();
        assert!(error.contains("needs a neural policy"), "{error}");
    }

    #[test]
    fn the_initial_jitter_is_seeded() {
        let jittered = |seed| {
            let mut engine = engine_with(EngineConfig {
                realtime_factor: 0.0,
                init_jitter: 0.01,
                seed,
                ..EngineConfig::default()
            });
            engine.reset_pose([0.1; JOINT_COUNT]);
            engine.snapshot().joints.position
        };

        let first = jittered(7);
        assert_eq!(first, jittered(7), "the same seed must replay identically");
        assert_ne!(first, jittered(8), "a different seed must differ");
        assert_ne!(first, [0.1; JOINT_COUNT]);
        assert!(first.iter().all(|value| value.abs() <= 0.5));
    }

    #[test]
    fn a_realtime_run_paces_itself() {
        let mut engine = engine_with(EngineConfig {
            realtime_factor: 0.5,
            ..EngineConfig::default()
        });
        let start = std::time::Instant::now();
        let report = engine.run(0.004).unwrap();
        assert_eq!(report.ticks, 4);
        assert!(
            start.elapsed() >= std::time::Duration::from_millis(4),
            "a 0.5x run of 4 ms must not finish instantly"
        );
    }

    /// The fall threshold needs a floating base, which only MuJoCo provides.
    #[cfg(feature = "mujoco")]
    #[test]
    fn a_lying_start_falls_on_mujoco() {
        let layout = crate::assets::AssetLayout::discover();
        let installed = layout
            .verify(crate::assets::ModelSelection::Default, false)
            .map(|report| report.is_ok())
            .unwrap_or(false);
        if !installed {
            eprintln!(
                "skipping a_lying_start_falls_on_mujoco: no verified bundle under {}",
                layout.root().display()
            );
            return;
        }

        let terrain =
            crate::sim::terrain::resolve(&layout, Terrain::Flat, None, None).expect("flat terrain");
        let mjcf = terrain.path.clone();
        let mut engine = Engine::with_mujoco(
            canonical_model(),
            controller(),
            terrain,
            EngineConfig {
                realtime_factor: 0.0,
                ..EngineConfig::default()
            },
            &mjcf,
        )
        .expect("mujoco engine");
        engine.attach_balance(StandController::new([0.0; JOINT_COUNT]));
        engine.reset_pose_lying([0.0; JOINT_COUNT]);

        let report = engine.run(0.5).unwrap();
        assert_eq!(report.backend, "mujoco");
        assert!(report.fell, "a lying start must trip the fall threshold");
        assert!(report.fall_time.unwrap() < 0.5);
    }
}
