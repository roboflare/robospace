// Single source of truth for the UI: the latest snapshot, the scene graph and a
// short rolling history for the charts.
//
// Every component reads from here; nothing polls on its own. The WebSocket
// pushes at 30 Hz and the history is capped, so a long session costs the same
// memory as a short one.

import { defineStore } from 'pinia';
import { api } from '../api/client';
import { SnapshotStream, type StreamStatus } from '../api/ws';
import {
  SCHEMA_VERSION,
  type AppConfig,
  type Command,
  type FaultKind,
  type Health,
  type Quat,
  type SceneGraph,
  type Snapshot,
  type Terrain,
  type TerrainScene,
} from '../types';

const HISTORY = 240;
const CONTACT_SAMPLES = 150;
const TRAIL_POINTS = 900;

export interface History {
  time: number[];
  power: number[];
  voltage: number[];
  rail: number[];
  can: number[];
  cmdVx: number[];
  vx: number[];
  height: number[];
  tilt: number[];
}

function emptyHistory(): History {
  return {
    time: [],
    power: [],
    voltage: [],
    rail: [],
    can: [],
    cmdVx: [],
    vx: [],
    height: [],
    tilt: [],
  };
}

/** Angle between the body +z axis and world up, radians. */
export function tiltOf(quaternion: Quat): number {
  const [x, y] = quaternion;
  const cosine = 1 - 2 * (x * x + y * y);
  return Math.acos(Math.min(1, Math.max(-1, cosine)));
}

let stream: SnapshotStream | null = null;

export const useSim = defineStore('sim', {
  state: () => ({
    snapshot: null as Snapshot | null,
    scene: null as SceneGraph | null,
    terrainScene: null as TerrainScene | null,
    health: null as Health | null,
    config: null as AppConfig | null,
    status: 'idle' as StreamStatus,
    statusDetail: '' as string,
    error: '' as string,
    history: emptyHistory(),
    contacts: [[], []] as boolean[][],
    trail: [] as Array<[number, number]>,
    messages: 0,
    connectedAt: 0,
    rateHz: 0,
    rateCount: 0,
    rateWindow: 0,
  }),

  getters: {
    schema: (state) => state.snapshot?.schema ?? SCHEMA_VERSION,
    policySource: (state) => state.snapshot?.policy.source ?? 'stand',
    isFallback: (state) => state.snapshot?.policy.source === 'official_fallback',
    isDegraded: (state) => {
      const policy = state.snapshot?.policy;
      return Boolean(policy && (policy.source !== 'user' || policy.fallback_reason));
    },
    speed: (state) => {
      const velocity = state.snapshot?.base.lin_vel ?? [0, 0, 0];
      return Math.hypot(velocity[0], velocity[1]);
    },
    tilt: (state) => (state.snapshot ? tiltOf(state.snapshot.imu.orientation) : 0),
    fell: (state) => state.snapshot?.gait.fall_time != null,
    paused: (state) => state.snapshot?.paused ?? true,
    live: (state) => state.status === 'live',
  },

  actions: {
    /** Load the static data, then open the stream. */
    async start() {
      await this.refresh();
      this.connect();
    },

    async refresh() {
      try {
        const [health, scene, config] = await Promise.all([
          api.health(),
          api.scene(),
          api.config(),
        ]);
        this.health = health;
        this.scene = scene;
        this.config = config;
        await this.refreshTerrain();
        this.error = '';
      } catch (error) {
        this.fail(error);
      }
    },

    async refreshTerrain() {
      try {
        this.terrainScene = await api.terrain();
      } catch (error) {
        this.fail(error);
      }
    },

    connect() {
      stream?.stop();
      stream = new SnapshotStream({
        onSnapshot: (snapshot) => this.apply(snapshot),
        onStatus: (status, detail) => {
          this.status = status;
          this.statusDetail = detail ?? '';
          if (status === 'live') {
            this.connectedAt = Date.now();
            this.rateWindow = performance.now();
            this.rateCount = 0;
          }
        },
      });
      stream.start();
    },

    apply(snapshot: Snapshot) {
      if (snapshot.schema !== SCHEMA_VERSION) {
        this.status = 'mismatch';
        this.statusDetail = `snapshot schema ${snapshot.schema}, client speaks ${SCHEMA_VERSION}`;
        return;
      }

      const previousTerrain = this.snapshot?.terrain;
      this.snapshot = snapshot;
      this.messages += 1;

      const now = performance.now();
      this.rateCount += 1;
      if (now - this.rateWindow >= 1000) {
        this.rateHz = (this.rateCount * 1000) / (now - this.rateWindow);
        this.rateWindow = now;
        this.rateCount = 0;
      }

      const history = this.history;
      history.time.push(snapshot.sim_time);
      history.power.push(snapshot.power.total_power_w);
      history.voltage.push(snapshot.power.battery_voltage);
      history.rail.push(snapshot.power.rail5v_voltage);
      history.can.push(Math.max(0, ...snapshot.can.channels.map((channel) => channel.load)));
      history.cmdVx.push(snapshot.cmd.vx);
      history.vx.push(snapshot.base.lin_vel[0]);
      history.height.push(snapshot.base.pose.position[2]);
      history.tilt.push(tiltOf(snapshot.imu.orientation));
      if (history.time.length > HISTORY) {
        for (const key of Object.keys(history) as Array<keyof History>) {
          history[key].shift();
        }
      }

      for (let foot = 0; foot < 2; foot += 1) {
        const row = this.contacts[foot];
        row.push(snapshot.gait.feet[foot]?.contact ?? false);
        if (row.length > CONTACT_SAMPLES) {
          row.shift();
        }
      }

      const [x, y] = snapshot.odom.position;
      const last = this.trail[this.trail.length - 1];
      if (!last || Math.hypot(x - last[0], y - last[1]) > 0.01) {
        this.trail.push([x, y]);
        if (this.trail.length > TRAIL_POINTS) {
          this.trail.shift();
        }
      }

      if (previousTerrain && previousTerrain !== snapshot.terrain) {
        void this.refreshTerrain();
      }
    },

    fail(error: unknown) {
      this.error = error instanceof Error ? error.message : String(error);
    },

    async send(command: Command, silent = false) {
      try {
        await api.command(command);
        if (!silent) {
          this.error = '';
        }
      } catch (error) {
        this.fail(error);
      }
    },

    setVelocity(vx: number, vy: number, yaw: number) {
      return this.send({ type: 'cmd_vel', vx, vy, yaw }, true);
    },

    async stopMotion() {
      await this.setVelocity(0, 0, 0);
    },

    setTerrain(terrain: Terrain) {
      return this.send({ type: 'set_terrain', terrain });
    },

    scenario(action: 'start' | 'pause' | 'resume' | 'stop' | 'reset', name?: string) {
      if (action === 'reset') {
        this.trail = [];
        this.contacts = [[], []];
      }
      return this.send({ type: 'scenario', action, name: name ?? null });
    },

    setPolicy(spec: string | null, index: number | null) {
      return this.send({ type: 'set_policy', spec, index });
    },

    fault(kind: FaultKind, enabled: boolean) {
      return this.send({ type: 'fault', kind, enabled });
    },
  },
});
