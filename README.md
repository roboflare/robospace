<div align="center">
<a name="readme-top"></a>

# robospace

**Hardware-in-the-loop simulator for the RoboParty RPO humanoid**

It runs the robot's own pinned artefacts — the URDF/MJCF, `robot.yaml`,<br/>
policy specs and ONNX weights — inside MuJoCo, and drives one engine from<br/>
three front ends: a native **egui/wgpu** window, a **web UI with an<br/>
HTTP/WebSocket API**, and **simulated hardware** for an external deploy<br/>
stack. An optional **ROS 2 over zenoh** bridge needs no ROS installation<br/>
on the simulator host.

[English](./README.md) · [简体中文](./README_cn.md) · [Releases](https://github.com/roboflare/robospace/releases)

[![][release-shield]][release-link] [![][language-shield]][language-link] [![][license-shield]][license-link] [![][lastcommit-shield]][lastcommit-link]
<br/>
</div>

<details>
<summary><kbd>Table of contents</kbd></summary>

#### TOC

**Get started**

- [✨ Features](#-features)
- [🏗️ Architecture](#-architecture)
- [📸 Screenshots](#-screenshots)
- [🧩 Modules](#-modules)
- [🚀 Quick start](#-quick-start)

**Commands and interfaces**

- [🧰 Command line](#-command-line)
- [🌐 Web API](#-web-api)
- [🔌 ROS 2 over zenoh](#-ros-2-over-zenoh)

**Inside the simulator**

- [🎯 Scenarios](#-scenarios)
- [📐 Parameters and provenance](#-parameters-and-provenance)
- [🔁 Fallback policy and licences](#-fallback-policy-and-licences)

**Build and verify**

- [🛳 Packaging and releases](#-packaging-and-releases)
- [⚠️ Limitations](#-limitations)
- [🔨 Development](#-development)

**Project**

- [📚 Project resources](#-project-resources)
- [📝 License](#-license)
- [🤝 Engineering conventions](#-engineering-conventions)

</details>

## ✨ Features

`robospace` reproduces deploy workflows rather than inventing a demo gait: every parameter comes from a pinned asset bundle or the command line.

- 🧱 **One engine, three front ends** — `robospace gui`, `robospace serve` and `robospace sim up` all drive the same core; the desktop window, web UI and ROS bridge read one snapshot stream.
- 📌 **Pinned, verified assets** — URDF/MJCF, meshes, `robot.yaml`, spec YAML, ONNX weights and motion clips are downloaded from fixed upstream commits and checked against SHA-256 before use.
- 🧠 **The upstream policy, not a hand-written walk** — observations are assembled from the deploy spec, inference runs through tract-onnx at `dt × decimation`, and joint commands go through the project's own clipping and limit checks.
- 🚌 **Simulated hardware** — `sim up` exposes a topic mode plus `vcan`, `pty` and `tcp` transports so an external deploy stack or the separate `robospace-agent` can talk to the simulator as if it were the robot.
- 🌐 **Web UI and API** — an axum server embeds the Vue SPA and serves eight REST/WebSocket endpoints; snapshots are broadcast at 30 Hz by default.
- 🔌 **ROS 2 without ROS** — CDR payloads are published on the key expressions that `zenoh-bridge-ros2dds` maps to DDS topics; eight topics, no ROS installation on the simulator side.
- 📊 **Batch runs and recording** — `bench` sweeps velocities × terrains × seeds with machine-checkable expectations; `record`/`replay` store and replay `.rosrec` runs.
- 🛡️ **Honest unknowns** — quantities the bundle does not provide (such as battery charge and capacity) are `NaN` or empty arrays, never fabricated measurements.

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🏗️ Architecture

One `robospace` binary hosts every entry point. `crates/core` owns the engine, policy, hardware bus and protocol codecs without GUI or async-runtime dependencies, so the same code cross-compiles for the robot's RDK X5; the web server and desktop shell are thin layers around it.

### Tech stack

![robospace architecture](./arch.png)

The diagram shows the single binary, the three front ends, `robospace-core` with its MuJoCo, policy, fallback, bus and ROS subsystems, and the hardware / ROS 2 interfaces around them.

### Data flow

![robospace data flow](./dataflow.png)

The diagram traces a command from web / CLI / ROS through clip + ramp into the policy and bus / motors, then shows how every engine tick fans out one snapshot to the front ends and recorder. The dashed line is the observation path returning to the policy.

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 📸 Screenshots

The desktop shell renders the live simulation, policy state, power/CAN telemetry and gait metrics in one window:

![robospace desktop — standing on flat ground](screenshots/01_Desktop_stand.png)

<details>
<summary><kbd>All 4 desktop views · screenshots/</kbd></summary>

| # | View | PNG |
| --- | --- | --- |
| 01 | Stand on flat ground | [PNG](screenshots/01_Desktop_stand.png) |
| 02 | Walk straight with the official fallback policy | [PNG](screenshots/02_Desktop_walk_straight.png) |
| 03 | Turn in place with a velocity command | [PNG](screenshots/03_Desktop_walk_turn.png) |
| 04 | Standing on stairs | [PNG](screenshots/04_Desktop_stairs.png) |

</details>

All captures live in [`screenshots/`](screenshots/). They are native 1360×860 window readbacks from `robospace gui`. The walking views use the MuJoCo backend, so build with `cargo build -p robospace --features mujoco` first:

```bash
# stand / stairs (kinematic)
xvfb-run -a env ROBOSPACE_GUI_SCREENSHOT=screenshots/01_Desktop_stand.png \
  RUST_LOG=error ./target/debug/robospace gui \
  --scenario stand --backend kinematic --no-ros --seed 1

# walk-straight / walk-turn (MuJoCo, for a physical base pose)
xvfb-run -a env ROBOSPACE_GUI_SCREENSHOT=screenshots/02_Desktop_walk_straight.png \
  RUST_LOG=error ./target/debug/robospace gui \
  --scenario walk-straight --backend mujoco --no-ros --seed 1
```

Replace `--scenario` / `--terrain` for the other views; `ROBOSPACE_GUI_DRIVE_VX=<m/s>` seeds the velocity pad when needed.

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🧩 Modules

| Module | What it is |
|--------|------------|
| **robospace-core** | Engine, scenarios, policy runner and fallback, bus/devices, config, metrics, recording and ROS CDR codec; free of GUI and async-runtime dependencies. |
| **robospace-server** | axum HTTP/WebSocket server, token auth and the embedded Vue SPA (`rust-embed`). |
| **robospace** | The `crates/app` binary: clap CLI, egui/wgpu desktop window and all entry points. |
| **robospace-agent** | Separate binary: TCP relay agent that bridges a real RDK X5 CAN/IMU stack to the simulator (`--loopback` for local testing). |
| **web** | Vue 3 + TypeScript + Three.js SPA; embedded into the binary at build time. |
| **bench** | Benchmark expectation profiles used by `bench --expectations`. |

> **Build boundary:** the `mujoco` and `ros` features are off in a plain `cargo build`; release builds and CI turn them on. The `policy` feature is a core default. `robospace-agent` builds core with default features off.

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🚀 Quick start

```bash
cargo build --release --features gui,mujoco,policy

# once: download the pinned asset bundle (needs network; see "Fallback policy and licences")
robospace assets fetch rpo

robospace gui                # desktop window
robospace serve --port 8770  # http://127.0.0.1:8770
robospace sim run --scenario walk-straight --duration 20
```

The bundle is cached under `~/.cache/robospace/assets/rpo/55551badd6a9` on Linux (the directory name is a stable id for the pinned file set; `ROBOSPACE_ASSETS_DIR` overrides the root). Every file is verified against its pinned SHA-256 before use, so a policy changed upstream is rejected instead of producing numbers nobody can reproduce. After the fetch, the simulator runs fully offline.

If the binary is not on `PATH`, prefix the commands above with `cargo run --release -p robospace --`.

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🧰 Command line

Global flags: `--config <PATH>` selects `robospace.yaml` (otherwise `robospace.yaml` or `config/robospace.yaml` is discovered), and `--json` switches output to JSON.

| Command | What it does |
|---------|--------------|
| `gui` | Desktop window; the default when no subcommand is given. Accepts the `serve` simulation options except the web listener. |
| `serve` | Headless engine, embedded web UI, REST + WebSocket API; `--host`, `--port` (8770), `--token`, `--web-dir`, `--publish-hz` (30). |
| `sim run` | Run one scenario to completion; `--scenario`, `--policy`, `--spec`, `--duration`, `--terrain`, `--cmd-vel`, `--seed`, `--no-fallback` and physics/actuator overrides. |
| `sim up` | Simulated hardware for an external deploy stack: `--mode topic\|vcan\|pty\|tcp`, `--bind` (127.0.0.1:8771), `--can`, `--bitrate`. |
| `bench` | Sweep velocities × terrains × seeds; `--expectations` checks the result against a profile, `--out`/`--csv` write reports. |
| `record <path>` / `replay <path>` | Write and replay `.rosrec` runs; `replay --trace` also prints the step trace. |
| `assets fetch/status/dir` | Fetch, inspect or locate the pinned bundle; `fetch` accepts `--models default\|all\|none`, `--motions` and `--force`. |
| `doctor [--strict]` / `boards` | Environment readiness check and board topology. |
| `robospace-agent` | Separate binary: the relay agent on the robot, with `--host`, `--can`, `--imu`, `--baud` and `--loopback`. |

`--ros` forces the bridge on and `--no-ros` forces it off for `gui` and `serve`; without either, `ros.enabled` in `robospace.yaml` decides.

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🌐 Web API

| Method | Path | Purpose |
|--------|------|---------|
| GET | `/api/health` | Readiness, asset state, policy source |
| GET | `/api/scene` | Links, joints, mesh URLs |
| GET | `/api/terrain` | Drawable ground for the current preset |
| GET | `/api/config` | The resolved `robospace.yaml` |
| GET | `/api/snapshot` | Latest snapshot, for polling clients |
| GET | `/api/assets/{sha}/{name}` | Pinned STL / height field (hash re-verified) |
| POST | `/api/command` | Velocity, terrain, policy, scenario, faults |
| GET | `/api/stream` | WebSocket snapshot stream (30 Hz) |

Authentication is off on loopback and mandatory everywhere else: pass `--token`; REST calls use `Authorization: Bearer <token>`, and the WebSocket uses `?token=` because browsers cannot set handshake headers. Static files and the SPA are public.

```bash
robospace serve --host 0.0.0.0 --port 8770 --token "$ROBOSPACE_TOKEN"
curl -H "Authorization: Bearer $ROBOSPACE_TOKEN" http://127.0.0.1:8770/api/health
```

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🔌 ROS 2 over zenoh

The `ros` feature (compiled into release builds, off in a plain `cargo build`) publishes CDR payloads on the key expressions that `zenoh-bridge-ros2dds` maps to DDS topics. The simulator needs no ROS installation; build it in with `--features gui,mujoco,policy,ros`.

| ROS topic | Type | Direction |
|-----------|------|-----------|
| `/joint_states` | `sensor_msgs/msg/JointState` | publish |
| `/imu/data` | `sensor_msgs/msg/Imu` | publish |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | publish |
| `/odom` | `nav_msgs/msg/Odometry` | publish |
| `/tf` | `tf2_msgs/msg/TFMessage` | publish |
| `/robospace/telemetry` | `std_msgs/msg/String` (snapshot JSON) | publish |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | subscribe |
| `/joint_commands` | `sensor_msgs/msg/JointState` | subscribe |

```bash
# 1. a bridge router (1.10.2 matches the client in this repo).
#    ROS_DISTRO matters: without it the bridge assumes iron and mis-parses
#    humble's discovery traffic.
docker run -d --name zenoh --network host -e ROS_DISTRO=humble \
  eclipse/zenoh-bridge-ros2dds:1.10.2

# 2. ROS 2 tooling, same host network
docker run -it --rm --network host --name ros ros:humble
  source /opt/ros/humble/setup.bash && ros2 topic echo /odom --once --no-daemon

# 3. the simulator
robospace serve --ros --port 8770
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" -r 10
```

The bridge maps `/odom` to the zenoh key `odom`: the leading slash is dropped and only a bridge namespace is prepended. `rmw_zenoh`'s `rt/` scheme is a different transport and matches nothing here. Without `--ros`/`--no-ros`, the `ros.enabled` flag in `robospace.yaml` decides (`true` by default, endpoint `tcp/127.0.0.1:7447`). A bridge that is not running costs one warning, not a failed run: the task retries every two seconds.

The bridge creates a DDS publisher for a topic only once a *typed* DDS reader exists for it, so the first `ros2 topic echo /odom` may answer "does not appear to be published yet" until some node has subscribed with a known type. The same discovery delay applies in reverse: a `ros2 topic pub` that runs for less than a couple of seconds can end before the bridge has noticed it.

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🎯 Scenarios

Scenarios are named after the deploy workflows they reproduce. A scenario a later stage owns is rejected with that stage named instead of silently running something plausible. Names are case-insensitive and `_` is accepted for `-`.

```text
stand · stand-balance · policy-stand · walk-straight · walk-turn · walk-omni
walk-rough · walk-stairs · walk-cmd-step · getup · motion-track · walk-can-drop
```

Each walking scenario carries a default command and terrain, so `sim run --scenario walk-turn` does the obvious thing; `--cmd-vel` and `--terrain` override them. `bench` uses the walking subset.

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 📐 Parameters and provenance

Nothing is tuned to make a demo look good; every parameter is either read from the pinned bundle or given on the command line.

| Value | Source |
|-------|--------|
| Link geometry, inertials, meshes | `Roboparty/rpo_description` @ `9634c8b…` (URDF + MJCF), CERN-OHL-W-2.0 |
| Joint order, limits, PD gains, bus ids | the bundle's `robot.yaml`, parsed at load |
| Policy inputs/outputs, scaling, decimation | the deploy stack's spec YAML (`configs/*.yaml`) |
| ONNX weights | `Roboparty/roboparty_inference` @ `49c7872…`, GPL-3.0 |
| Physics rate | `sim.rate_hz`, default 1000 Hz; control at `rate_hz / 4`, policy at `dt × decimation` (50 Hz for the official policy) |
| Command clipping / ramp | `clip_cmd` in the spec; `--cmd-ramp` overrides the ramp |
| Unknown quantities (battery charge, capacity) | `NaN` or empty arrays — never a fabricated measurement |

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🔁 Fallback policy and licences

Resolution order: `--policy` file → `--spec` name → `policy.model` from the config → the official fallback ONNX → the standing controller. `--no-fallback` turns the chain into a hard failure, and `policy.fallback.on_error` in `robospace.yaml` controls the same behaviour for the server (`stand` by default, `fail` for reproducibility runs).

The code here is MIT. The assets are not:

- `rpo_description` (URDF/MJCF/meshes) is **CERN-OHL-W-2.0**;
- the ONNX policies and motion clips are **GPL-3.0**.

Neither can be vendored into this repository, so both are fetched on first use and verified against pinned hashes. That means **the first run needs network**; after `robospace assets fetch rpo` the simulator is fully offline. The bundle carries a `THIRD_PARTY_NOTICES.md` recording what came from where, and the fallback ONNX is used as a separate work, not linked into the binary.

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🛳 Packaging and releases

```bash
pnpm -C web build  # the SPA is embedded by rust-embed
cargo build --release --features gui,mujoco,policy,ros
scripts/package.sh  # .deb + .AppImage (Linux), .dmg (macOS)
```

`cargo-dist` (see [`dist-workspace.toml`](./dist-workspace.toml)) produces the release archives for Linux/macOS/Windows, the `.msi`, and shell/powershell installers; its release workflow also builds the SPA before `cargo build`. Since cargo-dist 0.34 has no installer for `.deb`, `.AppImage` or `.dmg`, `scripts/package.sh` builds those from the already published archive and the release workflow uploads them (`.github/workflows/package-extra.yml`). An `appimagetool` on `PATH` is required for the AppImage; without an icon the script generates a placeholder one. The image workflow also pushes `roboflare/robospace` to DockerHub, GHCR and Quay.

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## ⚠️ Limitations

- **RPO only.** Other robots, `parkour` and `latent` policies are out of scope.
- **No training and no hand-written locomotion.** The simulator reproduces the upstream policy; if it falls, the policy fell.
- **No automatic get-up.** `getup` replays a motion clip; there is no recovery controller.
- **Joint limits abort the run.** The deploy stack's own `check_joint_limits` stops the engine when the policy drives a joint out of range, which is what the robot does too.
- **No `cmd_vel` watchdog.** The last command holds until another one arrives.
- **Odometry is ground truth by default;** `--odom-mode noisy` switches to the estimated path.
- **ROS coverage is eight topics.** No services, actions or `tf_static`.
- **One robot per process**, and one engine thread: the web UI, the desktop window and the ROS bridge all read the same snapshot stream.
- MuJoCo contacts and the servo model are approximations; passing here is not a safety certification.

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🔨 Development

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo clippy --workspace --all-targets --features robospace/mujoco -- -D warnings
cargo test --workspace
cargo test --workspace --features robospace/mujoco
cargo test -p robospace --test e2e
cargo test -p robospace-agent --test e2e
pnpm -C web test && pnpm -C web build
pnpm -C web test:e2e
```

The `e2e` suites spawn the compiled binaries: `serve` on an ephemeral port with its HTTP and WebSocket API, `sim up` over a PTY and the TCP relay, `record` then `replay`, `bench`, `doctor`, the agent's `--loopback`, and the desktop window, which renders forty frames and writes a PNG (`ROBOSPACE_GUI_SCREENSHOT`). The window test needs a display; headless machines run it under `xvfb-run -a` with a software Vulkan driver, as CI does. `web/e2e` then drives Chromium with Playwright against the real server and the built bundle. All of them need the pinned bundle (`robospace assets fetch rpo`) and skip with a message when it is absent; `ROBOSPACE_E2E_REQUIRED=1` makes a missing bundle fail instead, as CI does.

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 📚 Project resources

| Resource | What it covers |
|----------|----------------|
| [`Cargo.toml`](./Cargo.toml) | Workspace members, features and lints (`unsafe_code = "forbid"`) |
| [`crates/app/src/main.rs`](./crates/app/src/main.rs) | CLI definition and all entry points |
| [`crates/core/src/assets/manifest.rs`](./crates/core/src/assets/manifest.rs) | Pinned upstream commits, bundle id and per-file SHA-256 |
| [`crates/server/src/routes.rs`](./crates/server/src/routes.rs) | HTTP/WebSocket route table and token guard |
| [`crates/core/src/ros/contract.rs`](./crates/core/src/ros/contract.rs) | ROS topic contract and zenoh key mapping |
| [`dist-workspace.toml`](./dist-workspace.toml), [`scripts/package.sh`](./scripts/package.sh) | Release archives, installers and extra packages |
| [`.github/workflows/ci.yml`](./.github/workflows/ci.yml) | Cross-platform CI, e2e, coverage and SPA checks |

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 📝 License

MIT. See [LICENSE](./LICENSE). Asset licences are listed in [Fallback policy and licences](#-fallback-policy-and-licences).

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🤝 Engineering conventions

This repository follows the Harness Engineering philosophy: the repository is the agent's context, and the documents that govern it are versioned alongside the code.

- [`AGENTS.md`](./AGENTS.md) — agent engineering context entry and directory index
- [`requirements.md`](./requirements.md) — requirements spec (feature boundaries / exceptions / acceptance criteria), human-review-gated before implementation
- [`task.md`](./task.md) — implementation task checklist

<div align="right">

[![][back-to-top]](#readme-top)

</div>

---

<div align="center">

Copyright © 2026 [roboflare][org]. <br/>
This project is [MIT](./LICENSE) licensed.

</div>

<!-- LINK GROUP -->

[org]: https://github.com/roboflare
[release-link]: https://github.com/roboflare/robospace/releases
[language-link]: ./Cargo.toml
[license-link]: ./LICENSE
[lastcommit-link]: https://github.com/roboflare/robospace/commits

[release-shield]: https://img.shields.io/github/v/release/roboflare/robospace?style=flat-square&labelColor=black&color=555
[language-shield]: https://img.shields.io/badge/language-Rust%20%2F%20Vue%20%2F%20TS-555?style=flat-square&labelColor=black
[license-shield]: https://img.shields.io/github/license/roboflare/robospace?style=flat-square&labelColor=black&color=555
[lastcommit-shield]: https://img.shields.io/github/last-commit/roboflare/robospace?style=flat-square&labelColor=black&color=555

[back-to-top]: https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square
