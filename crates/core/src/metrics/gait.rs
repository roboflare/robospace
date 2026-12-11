//! Gait quality metrics accumulated over a run.
//!
//! Every metric here comes from state the engine already publishes, so the
//! numbers in a report can always be traced back to a tick: foot contacts give
//! steps, cadence, stride and slip; the base pose gives distance, tilt and yaw
//! drift; the commanded velocity gives the tracking error.
//!
//! Metrics are windowed only where a window is the definition (cadence and
//! stride over the last few steps); everything else is a run total, so a
//! report is order independent and a benchmark run is comparable to a manual
//! one.

use std::collections::VecDeque;

use crate::JOINT_COUNT;
use crate::protocol::{CmdVel, FootState, GaitState, Pose};

/// Steps kept for the cadence and stride windows.
const STEP_WINDOW: usize = 16;

/// Gravity, m/s².
const GRAVITY: f32 = 9.81;

/// Metrics for one run, as reported by `sim run` and `bench`.
#[derive(Debug, Clone, Copy, PartialEq, Default, serde::Serialize, serde::Deserialize)]
pub struct GaitMetrics {
    pub steps: u32,
    /// Steps per second over the last [`STEP_WINDOW`] steps.
    pub cadence_hz: f32,
    /// Mean horizontal foot travel per step, m.
    pub stride_m: f32,
    /// Horizontal distance covered by the base, m.
    pub distance_m: f32,
    /// Sum of horizontal foot motion while the foot was on the ground, m.
    pub slip_m: f32,
    /// RMSE of `[vx, vy, yaw]` against the command, in the base frame.
    pub rmse: [f32; 3],
    /// Unwrapped yaw minus the integral of the commanded yaw rate, rad.
    pub yaw_drift_rad: f32,
    /// Mechanical cost of transport, `energy / (m g distance)`; `0` when the
    /// robot did not move.
    pub cot: f32,
    /// Largest angle between the body z axis and world up, rad.
    pub max_tilt_rad: f32,
    /// Simulation time of the first fall, if the robot fell.
    pub fall_time: Option<f64>,
}

/// One foot's previous sample, used to detect touchdowns and slip.
#[derive(Debug, Clone, Copy, Default)]
struct FootTrack {
    contact: bool,
    /// World position at the previous tick.
    position: [f32; 3],
    /// Position at the moment the foot left the ground.
    liftoff: Option<[f32; 3]>,
}

/// Accumulates [`GaitMetrics`] tick by tick.
#[derive(Debug, Clone)]
pub struct GaitTracker {
    mass_kg: f32,
    feet: [FootTrack; 2],
    /// False until the first update, so the starting contacts are not steps.
    primed: bool,
    steps: u32,
    step_times: VecDeque<f32>,
    stride_lengths: VecDeque<f32>,
    slip_m: f32,
    distance_m: f32,
    /// Sum of squared tracking error and the number of samples.
    sq_error: [f64; 3],
    samples: u64,
    /// Unwrapped yaw and the integral of the commanded yaw rate.
    yaw: f32,
    cmd_yaw_integral: f32,
    /// Mechanical energy, J.
    energy_j: f64,
    max_tilt_rad: f32,
    /// Base position at the previous tick; `None` before the first update.
    prev_base: Option<[f32; 3]>,
    prev_time: f32,
}

impl Default for GaitTracker {
    fn default() -> Self {
        Self::new(0.0)
    }
}

impl GaitTracker {
    pub fn new(mass_kg: f32) -> Self {
        Self {
            mass_kg,
            feet: [FootTrack::default(); 2],
            primed: false,
            steps: 0,
            step_times: VecDeque::with_capacity(STEP_WINDOW),
            stride_lengths: VecDeque::with_capacity(STEP_WINDOW),
            slip_m: 0.0,
            distance_m: 0.0,
            sq_error: [0.0; 3],
            samples: 0,
            yaw: 0.0,
            cmd_yaw_integral: 0.0,
            energy_j: 0.0,
            max_tilt_rad: 0.0,
            prev_base: None,
            prev_time: 0.0,
        }
    }

    /// Forget everything; the next update starts a new run.
    pub fn reset(&mut self) {
        let mass = self.mass_kg;
        *self = Self::new(mass);
    }

    pub fn distance_m(&self) -> f32 {
        self.distance_m
    }

    /// Feed one tick.
    #[allow(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        time: f32,
        dt: f32,
        pose: &Pose,
        lin_vel_world: &[f32; 3],
        ang_vel: &[f32; 3],
        cmd: CmdVel,
        feet: &[FootState; 2],
        torque: &[f32; JOINT_COUNT],
        velocity: &[f32; JOINT_COUNT],
    ) {
        let yaw = yaw_of(pose.orientation);
        let (vx, vy) = body_velocity(lin_vel_world, yaw);
        let yaw_rate = ang_vel[2];

        self.track_motion(dt, pose, yaw, yaw_rate, cmd, vx, vy);
        self.track_feet(time, feet);
        self.track_energy(dt, torque, velocity);
        self.track_tilt(pose);

        self.prev_time = time;
    }

    #[allow(clippy::too_many_arguments)]
    fn track_motion(
        &mut self,
        dt: f32,
        pose: &Pose,
        yaw: f32,
        yaw_rate: f32,
        cmd: CmdVel,
        vx: f32,
        vy: f32,
    ) {
        if let Some(previous) = self.prev_base {
            let dx = pose.position[0] - previous[0];
            let dy = pose.position[1] - previous[1];
            self.distance_m += (dx * dx + dy * dy).sqrt();
        }
        self.prev_base = Some(pose.position);

        // Unwrap the yaw so a turn that crosses ±π keeps counting.
        if self.samples > 0 {
            let delta = wrap_pi(yaw - self.yaw);
            self.yaw += delta;
        } else {
            self.yaw = yaw;
        }
        self.cmd_yaw_integral += cmd.yaw * dt;

        let error = [vx - cmd.vx, vy - cmd.vy, yaw_rate - cmd.yaw];
        for (sum, value) in self.sq_error.iter_mut().zip(error) {
            *sum += f64::from(value) * f64::from(value);
        }
        self.samples += 1;
    }

    fn track_feet(&mut self, time: f32, feet: &[FootState; 2]) {
        // Work on a copy so the per-foot update can also touch the totals.
        let mut tracks = self.feet;
        for (track, foot) in tracks.iter_mut().zip(feet) {
            if self.primed {
                if foot.contact {
                    if track.contact {
                        // Slip is foot motion along the ground while it is
                        // planted.
                        let dx = foot.position[0] - track.position[0];
                        let dy = foot.position[1] - track.position[1];
                        self.slip_m += (dx * dx + dy * dy).sqrt();
                    } else {
                        let liftoff = track.liftoff.take();
                        self.record_step(time, foot.position, liftoff);
                    }
                } else if track.contact {
                    track.liftoff = Some(track.position);
                }
            }
            track.contact = foot.contact;
            track.position = foot.position;
        }
        self.feet = tracks;
        self.primed = true;
    }

    fn record_step(&mut self, time: f32, position: [f32; 3], liftoff: Option<[f32; 3]>) {
        self.steps += 1;
        self.step_times.push_back(time);
        if self.step_times.len() > STEP_WINDOW {
            self.step_times.pop_front();
        }

        if let Some(start) = liftoff {
            let dx = position[0] - start[0];
            let dy = position[1] - start[1];
            self.stride_lengths.push_back((dx * dx + dy * dy).sqrt());
            if self.stride_lengths.len() > STEP_WINDOW {
                self.stride_lengths.pop_front();
            }
        }
    }

    fn track_energy(
        &mut self,
        dt: f32,
        torque: &[f32; JOINT_COUNT],
        velocity: &[f32; JOINT_COUNT],
    ) {
        let power: f32 = (0..JOINT_COUNT)
            .map(|index| (torque[index] * velocity[index]).abs())
            .sum();
        self.energy_j += f64::from(power) * f64::from(dt);
    }

    fn track_tilt(&mut self, pose: &Pose) {
        let gravity = crate::policy::obs::gravity_body(pose.orientation);
        let tilt = (-gravity[2]).clamp(-1.0, 1.0).acos();
        self.max_tilt_rad = self.max_tilt_rad.max(tilt);
    }

    /// Cadence over the steps in the window.
    fn cadence_hz(&self) -> f32 {
        if self.step_times.len() < 2 {
            return 0.0;
        }
        let span = self.step_times.back().copied().unwrap_or(0.0)
            - self.step_times.front().copied().unwrap_or(0.0);
        if span <= 0.0 {
            return 0.0;
        }
        (self.step_times.len() - 1) as f32 / span
    }

    fn stride_m(&self) -> f32 {
        if self.stride_lengths.is_empty() {
            return 0.0;
        }
        let sum: f32 = self.stride_lengths.iter().sum();
        sum / self.stride_lengths.len() as f32
    }

    /// Live panel state: the subset the UI shows every tick.
    pub fn state(
        &self,
        feet: &[FootState; 2],
        tracking_error: [f32; 3],
        fall_time: Option<f64>,
    ) -> GaitState {
        GaitState {
            feet: *feet,
            steps: self.steps,
            cadence_hz: self.cadence_hz(),
            stride_m: self.stride_m(),
            distance_m: self.distance_m,
            tracking_error,
            fall_time,
        }
    }

    /// Run summary.
    pub fn metrics(&self, fall_time: Option<f64>) -> GaitMetrics {
        let samples = self.samples.max(1) as f64;
        let rmse = self.sq_error.map(|sum| (sum / samples).sqrt() as f32);
        let cot = if self.mass_kg > 0.0 && self.distance_m > 1e-3 {
            let denominator =
                f64::from(self.mass_kg) * f64::from(GRAVITY) * f64::from(self.distance_m);
            (self.energy_j / denominator) as f32
        } else {
            0.0
        };
        GaitMetrics {
            steps: self.steps,
            cadence_hz: self.cadence_hz(),
            stride_m: self.stride_m(),
            distance_m: self.distance_m,
            slip_m: self.slip_m,
            rmse,
            yaw_drift_rad: self.yaw - self.cmd_yaw_integral,
            cot,
            max_tilt_rad: self.max_tilt_rad,
            fall_time,
        }
    }

    pub fn yaw(&self) -> f32 {
        self.yaw
    }

    pub fn energy_j(&self) -> f64 {
        self.energy_j
    }

    pub fn max_tilt_rad(&self) -> f32 {
        self.max_tilt_rad
    }
}

/// Yaw of a `x, y, z, w` quaternion, rad.
pub fn yaw_of(orientation: [f32; 4]) -> f32 {
    let [x, y, z, w] = orientation;
    let siny = 2.0 * (w * z + x * y);
    let cosy = 1.0 - 2.0 * (y * y + z * z);
    siny.atan2(cosy)
}

/// World-frame planar velocity rotated into the base frame.
pub fn body_velocity(lin_vel_world: &[f32; 3], yaw: f32) -> (f32, f32) {
    let (sin, cos) = yaw.sin_cos();
    (
        cos * lin_vel_world[0] + sin * lin_vel_world[1],
        -sin * lin_vel_world[0] + cos * lin_vel_world[1],
    )
}

/// Wrap an angle to `(-π, π]`.
pub fn wrap_pi(angle: f32) -> f32 {
    let two_pi = std::f32::consts::TAU;
    let wrapped = (angle + std::f32::consts::PI).rem_euclid(two_pi) - std::f32::consts::PI;
    if wrapped <= -std::f32::consts::PI {
        wrapped + two_pi
    } else {
        wrapped
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pose(x: f32, y: f32, yaw: f32) -> Pose {
        Pose {
            position: [x, y, 0.7],
            orientation: [0.0, 0.0, (yaw / 2.0).sin(), (yaw / 2.0).cos()],
        }
    }

    fn foot(contact: bool, x: f32, y: f32) -> FootState {
        FootState {
            contact,
            position: [x, y, 0.0],
            force: if contact { 50.0 } else { 0.0 },
        }
    }

    #[test]
    fn yaw_and_body_velocity_round_trip() {
        let yaw = 0.7;
        let (vx, vy) = body_velocity(&[1.0, 0.0, 0.0], yaw);
        assert!((vx - yaw.cos()).abs() < 1e-6);
        assert!((vy + yaw.sin()).abs() < 1e-6);
        assert!((yaw_of(pose(0.0, 0.0, yaw).orientation) - yaw).abs() < 1e-5);
    }

    #[test]
    fn wrap_pi_keeps_angles_in_range() {
        assert!((wrap_pi(3.5) - (3.5 - std::f32::consts::TAU)).abs() < 1e-6);
        assert!((wrap_pi(-3.5) - (std::f32::consts::TAU - 3.5)).abs() < 1e-6);
        assert!((wrap_pi(0.2) - 0.2).abs() < 1e-6);
    }

    #[test]
    fn a_touchdown_counts_one_step() {
        let mut tracker = GaitTracker::new(20.0);
        let mut feet = [foot(true, 0.0, 0.0), foot(true, 0.0, 0.0)];
        tracker.update(
            0.0,
            0.001,
            &pose(0.0, 0.0, 0.0),
            &[0.0; 3],
            &[0.0; 3],
            CmdVel::zero(),
            &feet,
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
        );

        // Left foot lifts, swings forward, lands.
        feet[0] = foot(false, 0.0, 0.0);
        tracker.update(
            0.1,
            0.001,
            &pose(0.0, 0.0, 0.0),
            &[0.0; 3],
            &[0.0; 3],
            CmdVel::zero(),
            &feet,
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
        );
        feet[0] = foot(false, 0.1, 0.0);
        tracker.update(
            0.2,
            0.001,
            &pose(0.0, 0.0, 0.0),
            &[0.0; 3],
            &[0.0; 3],
            CmdVel::zero(),
            &feet,
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
        );
        feet[0] = foot(true, 0.2, 0.0);
        tracker.update(
            0.3,
            0.001,
            &pose(0.0, 0.0, 0.0),
            &[0.0; 3],
            &[0.0; 3],
            CmdVel::zero(),
            &feet,
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
        );

        let metrics = tracker.metrics(None);
        assert_eq!(metrics.steps, 1);
        assert!(
            (metrics.stride_m - 0.2).abs() < 1e-5,
            "stride {} should be the swing travel",
            metrics.stride_m
        );
        // The right foot never moved, so it contributed no slip.
        assert!(metrics.slip_m < 1e-6);
    }

    #[test]
    fn a_planted_foot_that_drags_accumulates_slip() {
        let mut tracker = GaitTracker::new(20.0);
        let feet = [foot(true, 0.0, 0.0), foot(true, 0.0, 0.0)];
        tracker.update(
            0.0,
            0.001,
            &pose(0.0, 0.0, 0.0),
            &[0.0; 3],
            &[0.0; 3],
            CmdVel::zero(),
            &feet,
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
        );
        let feet = [foot(true, 0.01, 0.0), foot(true, 0.0, 0.0)];
        tracker.update(
            0.001,
            0.001,
            &pose(0.0, 0.0, 0.0),
            &[0.0; 3],
            &[0.0; 3],
            CmdVel::zero(),
            &feet,
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
        );

        assert!((tracker.metrics(None).slip_m - 0.01).abs() < 1e-6);
    }

    #[test]
    fn distance_follows_the_base_and_tracking_error_is_in_the_base_frame() {
        let mut tracker = GaitTracker::new(20.0);
        let cmd = CmdVel {
            vx: 0.5,
            ..CmdVel::zero()
        };
        let feet = [foot(false, 0.0, 0.0); 2];
        tracker.update(
            0.0,
            0.1,
            &pose(0.0, 0.0, 0.0),
            &[0.5, 0.0, 0.0],
            &[0.0; 3],
            cmd,
            &feet,
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
        );
        tracker.update(
            0.1,
            0.1,
            &pose(0.1, 0.0, 0.0),
            &[0.5, 0.0, 0.0],
            &[0.0; 3],
            cmd,
            &feet,
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
        );

        let metrics = tracker.metrics(None);
        assert!((metrics.distance_m - 0.1).abs() < 1e-5);
        assert!(metrics.rmse[0] < 1e-6, "the robot is on command");
        assert!(metrics.yaw_drift_rad.abs() < 1e-6);
    }

    #[test]
    fn yaw_drift_accumulates_against_the_command() {
        let mut tracker = GaitTracker::new(20.0);
        let cmd = CmdVel {
            yaw: 0.5,
            ..CmdVel::zero()
        };
        let feet = [foot(false, 0.0, 0.0); 2];
        let mut time = 0.0;
        for _ in 0..10 {
            time += 0.1;
            tracker.update(
                time,
                0.1,
                &pose(0.0, 0.0, 0.0),
                &[0.0; 3],
                &[0.0, 0.0, 0.0],
                cmd,
                &feet,
                &[0.0; JOINT_COUNT],
                &[0.0; JOINT_COUNT],
            );
        }
        // The robot never turned but was told to: 1 s of 0.5 rad/s.
        let drift = tracker.metrics(None).yaw_drift_rad;
        assert!((drift + 0.5).abs() < 1e-5, "drift {drift}");
    }

    #[test]
    fn cost_of_transport_uses_the_mechanical_work() {
        let mut tracker = GaitTracker::new(10.0);
        let feet = [foot(false, 0.0, 0.0); 2];
        let torque = [1.0; JOINT_COUNT];
        let velocity = [1.0; JOINT_COUNT];
        tracker.update(
            0.0,
            0.1,
            &pose(0.0, 0.0, 0.0),
            &[1.0, 0.0, 0.0],
            &[0.0; 3],
            CmdVel::zero(),
            &feet,
            &torque,
            &velocity,
        );
        tracker.update(
            0.1,
            0.1,
            &pose(1.0, 0.0, 0.0),
            &[1.0, 0.0, 0.0],
            &[0.0; 3],
            CmdVel::zero(),
            &feet,
            &torque,
            &velocity,
        );

        let metrics = tracker.metrics(None);
        // 23 W for 0.2 s = 4.6 J over 10 kg * 9.81 * 1 m.
        let expected = 4.6 / (10.0 * 9.81);
        assert!((metrics.cot - expected).abs() < 1e-4, "cot {}", metrics.cot);
    }

    #[test]
    fn the_tracker_reports_its_running_totals() {
        let mut tracker = GaitTracker::default();
        assert_eq!(tracker.distance_m(), 0.0);
        assert_eq!(tracker.yaw(), 0.0);
        assert_eq!(tracker.energy_j(), 0.0);
        assert_eq!(tracker.max_tilt_rad(), 0.0);

        let torque = [2.0f32; JOINT_COUNT];
        let velocity = [3.0f32; JOINT_COUNT];
        let mut feet = [foot(true, 0.0, 0.0), foot(true, 0.0, 0.0)];
        let tick = |tracker: &mut GaitTracker, time: f32, x: f32, feet: &[FootState; 2]| {
            tracker.update(
                time,
                0.1,
                &pose(x, 0.0, 0.0),
                &[0.1, 0.0, 0.0],
                &[0.0; 3],
                CmdVel::zero(),
                feet,
                &torque,
                &velocity,
            );
        };

        tick(&mut tracker, 0.0, 0.0, &feet);
        feet[0] = foot(false, 0.0, 0.0);
        tick(&mut tracker, 0.1, 0.1, &feet);
        feet[0] = foot(false, 0.1, 0.0);
        tick(&mut tracker, 0.2, 0.2, &feet);
        feet[0] = foot(true, 0.2, 0.0);
        tick(&mut tracker, 0.3, 0.3, &feet);

        assert!(tracker.distance_m() > 0.0, "{}", tracker.distance_m());
        assert!(tracker.energy_j() > 0.0, "{}", tracker.energy_j());
        assert!(tracker.max_tilt_rad() >= 0.0);

        let metrics = tracker.metrics(None);
        assert_eq!(metrics.steps, 1);
        assert_eq!(metrics.cadence_hz, 0.0, "one step has no cadence");
        assert!(metrics.stride_m > 0.0, "{}", metrics.stride_m);
    }

    #[test]
    fn two_feet_landing_together_have_no_cadence() {
        let mut tracker = GaitTracker::new(20.0);
        let mut feet = [foot(false, 0.0, 0.0), foot(false, 0.0, 0.0)];
        tracker.update(
            0.0,
            0.1,
            &pose(0.0, 0.0, 0.0),
            &[0.0; 3],
            &[0.0; 3],
            CmdVel::zero(),
            &feet,
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
        );
        feet = [foot(true, 0.0, 0.0), foot(true, 0.0, 0.0)];
        tracker.update(
            0.1,
            0.1,
            &pose(0.0, 0.0, 0.0),
            &[0.0; 3],
            &[0.0; 3],
            CmdVel::zero(),
            &feet,
            &[0.0; JOINT_COUNT],
            &[0.0; JOINT_COUNT],
        );

        let metrics = tracker.metrics(None);
        assert_eq!(metrics.steps, 2);
        assert_eq!(metrics.cadence_hz, 0.0, "simultaneous steps span no time");
    }
}
