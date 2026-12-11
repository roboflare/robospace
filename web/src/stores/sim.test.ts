// Unit tests for the store's snapshot ingestion.
//
// The store is the only place that turns a 30 Hz stream into bounded UI state,
// so the caps and the schema guard are worth pinning down: a regression there
// shows up as a leak or a silently frozen chart, not as an exception.

import { beforeEach, describe, expect, it } from 'vitest';
import { createPinia, setActivePinia } from 'pinia';
import { tiltOf, useSim } from './sim';
import { SCHEMA_VERSION, type Snapshot } from '../types';

function snapshot(overrides: Partial<Snapshot> = {}): Snapshot {
  return {
    schema: SCHEMA_VERSION,
    seq: 1,
    sim_time: 0,
    wall_time: 0,
    realtime_factor: 1,
    running: true,
    paused: false,
    error: null,
    terrain: 'flat',
    scenario: 'walk-straight',
    base: {
      pose: { position: [0, 0, 0.75], orientation: [0, 0, 0, 1] },
      lin_vel: [0, 0, 0],
      ang_vel: [0, 0, 0],
    },
    joints: { position: [], velocity: [], torque: [], target: [] },
    imu: { orientation: [0, 0, 0, 1], gyro: [0, 0, 0], accel: [0, 0, 9.81], temperature_c: 30 },
    power: {
      battery_voltage: 54.6,
      battery_current: 1,
      battery_soc: 1,
      branch_current: [0, 0, 0, 0],
      rail5v_voltage: 5,
      rail5v_current: 1,
      total_power_w: 10,
      rdk_temp_c: 30,
      rdk_throttled: false,
    },
    can: { channels: [] },
    policy: {
      source: 'official_fallback',
      spec: 'default',
      model: 'policy.onnx',
      sha256: null,
      fallback_reason: null,
      inference_hz: 50,
      obs_dim: 780,
      action_dim: 23,
    },
    cmd: { vx: 0, vy: 0, yaw: 0 },
    gait: {
      feet: [
        { contact: true, position: [0, 0, 0], force: 0 },
        { contact: false, position: [0, 0, 0], force: 0 },
      ],
      steps: 0,
      cadence_hz: 0,
      stride_m: 0,
      distance_m: 0,
      tracking_error: [0, 0, 0],
      fall_time: null,
    },
    odom: { position: [0, 0], yaw: 0, distance_m: 0, drift_m: 0 },
    faults: [],
    ...overrides,
  };
}

describe('tiltOf', () => {
  it('is zero when the body is upright', () => {
    expect(tiltOf([0, 0, 0, 1])).toBeCloseTo(0, 6);
  });

  it('is a quarter turn for a ninety degree pitch', () => {
    const half = Math.SQRT1_2;
    expect(tiltOf([half, 0, 0, half])).toBeCloseTo(Math.PI / 2, 6);
  });

  it('stays finite for an unnormalised quaternion', () => {
    expect(tiltOf([1, 1, 1, 1])).toBeCloseTo(Math.PI, 6);
  });
});

describe('snapshot ingestion', () => {
  beforeEach(() => {
    setActivePinia(createPinia());
  });

  it('appends one history sample per snapshot and keeps the window bounded', () => {
    const sim = useSim();
    for (let index = 0; index < 300; index += 1) {
      sim.apply(snapshot({ seq: index, sim_time: index / 30 }));
    }

    expect(sim.messages).toBe(300);
    expect(sim.history.time).toHaveLength(240);
    expect(sim.history.vx).toHaveLength(240);
    expect(sim.history.time[239]).toBeCloseTo(299 / 30, 6);
  });

  it('keeps the contact strip bounded', () => {
    const sim = useSim();
    for (let index = 0; index < 200; index += 1) {
      sim.apply(snapshot({ seq: index }));
    }

    expect(sim.contacts[0]).toHaveLength(150);
    expect(sim.contacts[1]).toHaveLength(150);
  });

  it('rejects a snapshot from another schema instead of mixing it in', () => {
    const sim = useSim();
    sim.apply(snapshot({ seq: 1 }));
    sim.apply(snapshot({ schema: SCHEMA_VERSION + 1, seq: 2 }));

    expect(sim.status).toBe('mismatch');
    expect(sim.snapshot?.seq).toBe(1);
    expect(sim.messages).toBe(1);
  });

  it('records a trail point only after a centimetre of travel', () => {
    const sim = useSim();
    sim.apply(snapshot({ odom: { position: [0, 0], yaw: 0, distance_m: 0, drift_m: 0 } }));
    sim.apply(snapshot({ odom: { position: [0.004, 0], yaw: 0, distance_m: 0, drift_m: 0 } }));
    expect(sim.trail).toHaveLength(1);

    sim.apply(snapshot({ odom: { position: [0.02, 0], yaw: 0, distance_m: 0, drift_m: 0 } }));
    expect(sim.trail).toHaveLength(2);
  });

  it('reports the fallback policy as degraded', () => {
    const sim = useSim();
    sim.apply(snapshot());
    expect(sim.isFallback).toBe(true);
    expect(sim.isDegraded).toBe(true);
  });
});
