//! Fixed-rate engine: control ticks, telemetry assembly and run reports.
//!
//! The engine owns the only mutable simulation state. Every front end reads a
//! [`Snapshot`] and never derives state of its own, which is what keeps the
//! desktop view, the web dashboard and the recorded run identical.
//!
//! Physics sits behind [`Backend`]: MuJoCo when the `mujoco` feature is
//! compiled in and a model was supplied, otherwise the first-order kinematic
//! tracker. A report always names the backend that actually ran.

use std::time::{Duration, Instant};

#[cfg(feature = "mujoco")]
use crate::Error;
use crate::boards::{RdkX5, TriOne};
use crate::devices::Battery;
use crate::policy::obs::gravity_body;
use crate::policy::{ActuatorMode, PdController, PolicyRunner, StandController};
use crate::protocol::{
    BaseState, CanChannel, CanState, CmdVel, ImuSample, JointState, PolicySource, PolicyState,
    Pose, PowerState, Snapshot, Terrain,
};
use crate::{CAN_CHANNELS, JOINT_COUNT, Result};

use super::ContactPoint;
use super::kinematics::Kinematics;
#[cfg(feature = "mujoco")]
use super::mujoco::{ActuatorGains, MujocoOptions, MujocoSim};
use super::robot::RobotModel;
use super::terrain::TerrainSpec;

/// Fall threshold used by the standing controller, matching the specs'
/// `gravity_z_upper`.
const STAND_FALL_THRESHOLD: f32 = -0.5;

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
    /// Contacts of the final tick, as reported by the physics backend.
    pub contacts: Vec<ContactPoint>,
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

    fn reset(&mut self, position: [f32; JOINT_COUNT]) {
        match self {
            Self::Kinematic(kinematics) => **kinematics = Kinematics::with_position(position),
            #[cfg(feature = "mujoco")]
            Self::Mujoco(sim) => sim.reset_pose(&position),
        }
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

    /// Start the run from a given joint pose at rest.
    ///
    /// The deploy stack powers up wherever the motors happen to be and then
    /// ramps to the default pose; a scenario that starts away from its target
    /// therefore exercises the same transient.
    pub fn reset_pose(&mut self, position: [f32; JOINT_COUNT]) {
        self.backend.reset(position);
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
    }

    /// Set the desired base velocity (used from the walking stage on).
    pub fn set_cmd(&mut self, cmd: CmdVel) {
        self.snapshot.cmd = cmd;
    }

    /// Advance one tick.
    pub fn step(&mut self, dt: f32) -> Result<()> {
        if dt <= 0.0 || !dt.is_finite() {
            return Ok(());
        }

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
        let dt = 1.0 / self.config.rate_hz as f32;
        let ticks = (duration_s * self.config.rate_hz as f32).round().max(1.0) as u64;
        let realtime = self.config.realtime_factor > 0.0;

        for _ in 0..ticks {
            self.step(dt)?;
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

        if let Some(policy) = self.policy.as_mut() {
            self.inference_elapsed += dt;
            if self.inference_elapsed + 1e-9 >= policy.period() {
                self.inference_elapsed -= policy.period();
                let imu = self.backend.imu();
                let joints = JointState {
                    position: self.backend.position(),
                    velocity: self.backend.velocity(),
                    torque: self.backend.torque(),
                    target: self.targets,
                };
                let cmd = [
                    self.snapshot.cmd.vx,
                    self.snapshot.cmd.vy,
                    self.snapshot.cmd.yaw,
                ];
                fell = policy.infer(&joints, imu.orientation, imu.gyro, cmd, false)?;
            }
            policy.ramp(dt);
            self.targets = self.controller.clamp(policy.targets());
        } else if let Some(balance) = &self.balance {
            let imu = self.backend.imu();
            let (_, lin_vel, _) = self.backend.base();
            self.targets =
                self.controller
                    .clamp(balance.targets(imu.orientation, imu.gyro, lin_vel));
        }

        if fell {
            self.record_fall();
        }
        Ok(())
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
            contacts: self.backend.contacts(),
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
        let (pose, lin_vel, ang_vel) = self.backend.base();
        let imu = self.backend.imu();

        self.snapshot.seq += 1;
        self.snapshot.sim_time = self.sim_time;
        self.snapshot.wall_time = self.wall_start.elapsed().as_secs_f64();
        self.snapshot.realtime_factor = if self.snapshot.wall_time > 0.0 {
            (self.sim_time / self.snapshot.wall_time) as f32
        } else {
            0.0
        };
        self.snapshot.joints.position = self.backend.position();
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

        self.update_power(dt, torque, velocity);
        self.update_can();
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

        self.rdk_temp_c = self.rdk.thermal_step(self.rdk_temp_c, rdk_power, 25.0, dt);

        self.snapshot.power = PowerState {
            battery_voltage: reading.voltage,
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
        let mut channels = [CanChannel::default(); CAN_CHANNELS];
        for (index, channel) in channels.iter_mut().enumerate() {
            let frames_per_s = f32::from(self.motors_per_channel[index]) * 2.0 * control_hz;
            *channel = CanChannel {
                load: (frames_per_s * 111e-6).min(1.0),
                frames_per_s: frames_per_s as u32,
                errors: 0,
                bus_off: false,
            };
        }
        self.snapshot.can = CanState { channels };
    }
}
