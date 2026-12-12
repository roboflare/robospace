# robospace

This note describes the simulator's delivered capabilities and current limits.

## Highlights / 核心亮点

- One engine with three front ends: the desktop window, web UI and ROS bridge read the same snapshot stream.
- Pinned upstream assets verified against SHA-256 before use, so a changed policy cannot silently change the numbers.
- The upstream ONNX policy runs as-is; observations, clipping and PD control follow the deploy specification, and the official fallback is clearly labelled.
- A simulated hardware stack exposes topic, `vcan`, PTY and TCP transports so an external deploy stack or `robospace-agent` can talk to the simulator like a robot.
- A Vue SPA and an embedded axum server provide eight REST/WebSocket endpoints with a 30 Hz snapshot stream.
- ROS 2 integration runs over zenoh with eight topics, with no ROS installation needed on the simulator side.

## Features / 功能

**Simulator core & assets.** The workspace defines a shared protocol, configuration and device models for the RPO machine: 23 DM motors, a HIPNUC IMU, a 48 V battery, the RDK X5 power budget and the three-in-one board. Pinned bundles provide URDF/MJCF, meshes, `robot.yaml`, policy specs, ONNX weights and motion clips; MuJoCo runs the physics at 1 kHz with flat, rough and stairs terrain.

**Policy & locomotion.** Observations are assembled from the deploy spec and fed to tract-onnx at `dt × decimation`. Joint targets are mapped through `usd2urdf`, scaled, clipped and tracked with PD control. Resolution order is `--policy` → `--spec` → `policy.model` → official fallback ONNX → standing controller; `--no-fallback` turns a missing or incompatible candidate into a hard failure. `/cmd_vel`, keyboard and virtual pad commands share the same clipping. Scenarios cover stand, walking, turning, stairs, motion tracking and falls. Gait metrics, `/odom`, `bench` sweeps and `.rosrec` record/replay complete the loop.

**Hardware interfaces.** DM and HIPNUC frames are encoded and decoded byte for byte. `sim up` offers `topic`, `vcan`, `pty` and `tcp` modes, length-prefixed postcard framing for the TCP relay, and a separate `robospace-agent` binary for the robot side. Motor init/zero semantics and a 100 ms offline watchdog match the deploy stack.

**Web & desktop.** The axum server embeds the Vue SPA and serves health, scene, terrain, config, snapshot, assets, command and stream endpoints; non-loopback listeners require `--token`. The three.js viewport, board topology, telemetry charts, gait panel and control pad share the same commands as the CLI. The native egui/wgpu window renders the same simulation, with a grounded base pose derived from foot kinematics and four captured desktop views: stand, walk-straight, walk-turn and stairs in `screenshots/`.

**ROS 2.** CDR payloads are published on the key expressions that `zenoh-bridge-ros2dds` maps to eight DDS topics: `/joint_states`, `/imu/data`, `/battery_state`, `/odom`, `/tf`, `/robospace/telemetry`, plus subscriptions to `/cmd_vel` and `/joint_commands`.

**Quality & CI.** Cross-platform formatting, lint and test jobs are joined by MuJoCo, end-to-end, browser and coverage jobs. The coverage gate is 94% of lines, with the measured suite at roughly 94–95%. Tests cover the bridge, GUI input precedence, renderer layouts, asset checks, PTY/VCAN error paths, compiled binaries, the rendered desktop window and the browser SPA.

## Getting started / 快速开始

```bash
cargo build --release --features gui,mujoco,policy
robospace assets fetch rpo
robospace gui
robospace serve --port 8770
robospace sim run --scenario walk-straight --duration 20
```

- The first fetch needs network access; afterwards the simulator runs fully offline from the verified cache.
- Walking screenshots use the MuJoCo backend; build with `--features mujoco` before capturing them.
- The web UI listens on loopback by default. Add `--token` whenever the listener is not loopback.

## Packages & deployment / 打包与部署

```bash
pnpm -C web build
cargo build --release --features gui,mujoco,policy,ros
scripts/package.sh
```

- Archives and installers for Linux, macOS and Windows, including `.msi` and shell/powershell installers, are produced by cargo-dist from the targets and features declared in `dist-workspace.toml`.
- `scripts/package.sh` adds `.deb` and `.AppImage` on Linux and `.dmg` on macOS from the published archives.
- The image workflow pushes `roboflare/robospace` to DockerHub, GHCR and Quay; the headless image fetches and verifies assets on first start and requires a token for non-loopback listening.

## Known limitations / 局限

- RPO only; other robots, `parkour` and `latent` policies are out of scope.
- No training and no hand-written locomotion. The simulator reproduces the upstream policy; if it falls, the policy fell.
- No automatic get-up; `getup` replays a motion clip.
- Joint limits abort the run, matching the deploy stack's `check_joint_limits`.
- No `cmd_vel` watchdog; the last command holds until another arrives.
- `/odom` is ground truth by default; `--odom-mode noisy` switches to the estimated path.
- ROS coverage is eight topics, with no services, actions or `tf_static`.
- One robot and one engine thread per process; web, desktop and ROS read the same snapshot stream.
- MuJoCo contacts and the servo model are approximations; passing here is not a safety certification.
- WSL2 kernels do not provide vcan, so interface-level checks need an Ubuntu host.

## Assets & licensing / 资产与许可

- Repository code is MIT; assets are not.
- `rpo_description` (URDF/MJCF/meshes) is CERN-OHL-W-2.0; ONNX policies and motion clips are GPL-3.0.
- Neither asset set is vendored. Both are fetched from fixed upstream commits and checked against pinned SHA-256 hashes; `THIRD_PARTY_NOTICES.md` records their origins.
- The fallback ONNX is used as a separate work and is not linked into the binary.
