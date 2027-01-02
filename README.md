<div align="center">
<a name="readme-top"></a>

# robospace

**Circuit simulation and MuJoCo motion for RoboParty ROBOTO ORIGIN.**

The host process runs an ngspice netlist and a MuJoCo plant. The motion program runs inside a simulated RDK X5: a QEMU `virt` guest with Ubuntu 22.04, CAN0–CAN3, a HIPNUC serial port, and a virtual Xbox pad. CAN is the standard abbreviation of the bus protocol. The full name is Controller Area Network. The host does not link ROS and does not run ONNX. Those stay in the guest, the same place they run on the real board.

**English** · [简体中文](./README_cn.md)

[![][release-shield]][release-link] [![][ci-shield]][ci-link] [![][language-shield]][language-link] [![][license-shield]][license-link] [![][lastcommit-shield]][lastcommit-link]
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

**CLI & deploy**

- [🧰 Command line](#-command-line)
- [🔌 Extend the circuit](#-extend-the-circuit)
- [🛳 Deployment](#-deployment)
- [🐳 Docker](#-docker)
- [🔨 Development](#-development)
- [✅ CI](#-ci)

**Runtime**

- [🧠 CAN and joint ownership](#-can-and-joint-ownership)
- [🐋 Guest board](#-guest-board)
- [🌐 HTTP API](#-http-api)
- [🛡️ Limits](#-limits)

**Trust & governance**

- [📚 Documentation](#-documentation)
- [📝 License](#-license)
- [🤝 Engineering conventions](#-engineering-conventions)

</details>

## ✨ Features

`robospace` gives every operator the same co-simulation shape — elaborate the deck, step the plant, then read rails and joints — while YAML decides which boards, feeds and motors are in the scene:

- 🔌 **Default electrical deck** — D-Robotics RDK X5 and the ROBOTO ORIGIN tri-in-one board together. A 48 V pack feeds the tri-in-one board. The rear switch is closed, Type-C 5 V feeds the RDK X5, and USB2CAN lands on one RDK USB 3 port. The ideal 5 V source is not in this deck.
- 🤖 **ROBOTO ORIGIN motion** — fixed base, 23 hinges from `rpo_description` `mjcf/rpo.xml` at commit `9634c8b357255fac0e9f9ba5f0486ccb04cc7019`.
- 🧠 **PD hold until board CAN** — motors power up disabled. Until a joint is enabled and the guest sends a Damiao MIT frame, a joint PD hold keeps the default pose. After open, the knees stay near that pose. Disable returns that joint to hold.
- 🚌 **Four CAN buses** — CAN0 is the left leg, CAN1 the right leg and waist, CAN2 the left arm, CAN3 the right arm. [`configs/robots/roboto_origin.yaml`](configs/robots/roboto_origin.yaml) lists each motor CAN ID; Master ID = CAN ID + 16. Commands are matched by bus and CAN ID. Feedback returns on that motor's bus; the frame ID is the Master ID.
- 📊 **Live panels** — while the plant is running, power connector labels on the circuit 2D view show that port's rail voltage. The RDK X5 `USB3 2` label shows IMU USB status. The motion panel lists every motor with its bus, CAN ID, Master ID, live position, velocity, torque, owner (`hold` or `board`), and winding current when a winding is bound. It also shows the simulated IMU sample, whether a gamepad is connected, where the frames come from, and the official button map. The ROBOTO ORIGIN 2D/3D views mark the IMU. The ROBOTO ORIGIN 3D view draws a status LED on each motor: red when disabled, green when enabled, blinking red on a fault.
- 🖥️ **Web and desktop** — Vue 3 + Three.js in `web/`, served by axum. The desktop app is a Tauri window around that same UI on `127.0.0.1`. The page opens in English; a language menu switches between English and 中文 and the browser keeps that choice.
- 🐋 **Simulated RDK X5** — QEMU `virt` with Ubuntu 22.04, CAN0–CAN3, `/dev/ttyUSB0`, and a virtual Xbox pad. Installing `roboparty_deploy`, ROS 2 Humble, and the policy weights is the same job as on a real RDK X5. After `./tools/start_robot.sh`, an XInput pad on the operator computer drives the robot with the official button map.
- 🎮 **Gamepad** — the page reads the Gamepad API and posts frames to `/api/joy`. On Linux, if `/dev/input/js*` is present and the page is not already sending, the host reads it directly. The guest relay creates `Microsoft X-Box 360 pad` so Humble `joy_node` keeps the standard mapping. USB pads are not passed through to QEMU.
- 📦 **Downloaded assets** — meshes, PCB STEP files and the Ubuntu image stay out of git. `assets fetch` and `board fetch` pull them into the cache. Those downloads use `HTTPS_PROXY` or `HTTP_PROXY` when one is set. Loopback is not sent through the proxy.
- 🐳 **Compose image** — `roboflare/robospace` serves the same UI, runs ngspice and MuJoCo, and can boot the QEMU guest. Meshes, STEP files and the Ubuntu image stay on a cache volume.
- ✅ **CI** — GitHub Actions runs format, lint, serial unit tests, a 100% line-coverage gate, the Vue build, Playwright e2e, and a Linux desktop compile.

> **Host boundary:** the host process does not link ROS and does not run ONNX. Those stay in the guest.

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🏗️ Architecture

Three front-ends share one engine: the `robospace` CLI, the Vue web UI, and `robospace-desktop`. `serve` and the desktop shell open axum; `run`, `doctor` and `board` call `robospace-core` directly. The engine elaborates YAML, steps ngspice and MuJoCo, bridges CAN, IMU and the gamepad, and plans the QEMU guest.

### Tech stack

![robospace architecture](./arch.png)

The diagram shows the CLI, web UI and desktop over axum and `robospace-core`. The engine drives ngspice (`crates/spice`), the MuJoCo plant, the CAN/IMU/gamepad bridge and the QEMU guest. The default system is the 48 V pack, tri-in-one board, Type-C 5 V into the RDK X5, USB2CAN, ROBOTO ORIGIN, and PD hold until board CAN. The engine clock runs at 500 Hz, control at 250 Hz, snapshots at about 30 Hz. The pinned MJCF timestep is 0.005 s. ROS 2 and ONNX stay in the guest. The guest also sees a virtual Xbox pad on `/dev/input/js0`.

### Data flow

A run starts from system YAML, elaborates the SPICE deck and CAN maps, then ticks the engine. Hold PD owns each joint until that motor is enabled and a Damiao MIT frame arrives. Snapshots fan out to the web/desktop UI and to CLI `run`.

![robospace data flow](./dataflow.png)

YAML lists boards, the 48 V feed, power and data links, and 23 motors with CAN ID and Master ID. Elaborate checks power rules, builds the SPICE deck and scene connectors, and requires the two board CAN maps to match. The engine opens in the default pose with owner `hold`. The QEMU guest sees Ubuntu, CAN0–CAN3, `/dev/ttyUSB0` and a virtual Xbox pad; ROS 2, ONNX, `joy_node` and inference stay there. Gamepad frames come from the page Gamepad API or from host `/dev/input/js*`, enter the host joy bridge on TCP 8774, and reach the guest pad. The CAN bridge matches `(channel, can_id)` on a Damiao MIT frame after enable and sets owner `board`. The 3D view shows each motor LED from the Damiao ERR nibble. The engine tick applies hold or MIT torque at the 500 Hz engine clock, reads ngspice rails, returns feedback on Master ID, emits HIPNUC HI91 from the plant IMU at 500 Hz, and sends the current pad frame. The IMU USB plug is recorded on RDK `usb3_2`. The optional D435i USB plug is recorded on RDK `usb3_3`. The host raycasts a 480×270 Z16 depth frame from the official torso camera pose. The snapshot carries joints, rails, link currents, guest phase, serial tail, SSH, gamepad state, IMU state and camera state, and `/api/stream` pushes it at about 30 Hz. `GET /api/depth` returns the latest depth frame. The web/desktop UI shows the circuit view, the motor table, the serial console and the pad status. CLI `run` prints a JSON summary after the requested duration. CAN0 is the left leg, CAN1 the right leg and waist, CAN2 the left arm, CAN3 the right arm. Master ID = CAN ID + 16.

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 📸 Screenshots

The web UI shows the live circuit, ROBOTO ORIGIN, motor state and the Ubuntu console on one page:

![robospace web UI — default overview](screenshots/01_Web_overview.png)

<details>
<summary><kbd>All 5 web views · screenshots/</kbd></summary>

| # | View | PNG |
| --- | --- | --- |
| 01 | Default overview: circuit 2D, motion 3D, guest console | [PNG](screenshots/01_Web_overview.png) |
| 02 | Circuit 3D with the official PCB models | [PNG](screenshots/02_Web_circuit_3d.png) |
| 03 | Motion 2D | [PNG](screenshots/03_Web_motion_2d.png) |
| 04 | Chinese UI | [PNG](screenshots/04_Web_zh.png) |
| 05 | Rear switch open: 5 V and XT30 at 0 V | [PNG](screenshots/05_Web_switch_open.png) |

</details>

All captures live in [`screenshots/`](screenshots/). They are 1440×900 Chromium screenshots of `robospace serve`. Views 01–04 use the default deck after `assets fetch roboto-origin` and `assets fetch boards`. View 05 uses [`configs/examples/tri_one_switch_open.yaml`](configs/examples/tri_one_switch_open.yaml).

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🧩 Modules

| Module | What it is |
|---|---|
| **`configs/default.yaml`** | RDK X5 and the tri-in-one board together; motion points at ROBOTO ORIGIN. |
| **`configs/examples/rdk_x5_tri_one.yaml`** | Battery, tri-in-one board and RDK X5 power plus USB-CAN interconnect. |
| **`configs/boards/`** | Board YAML modules. |
| **`configs/robots/roboto_origin.yaml`** | Model pointer, PD hold, CAN/IMU/gamepad ports, IMU USB on RDK `usb3_2`, D435i USB on RDK `usb3_3`, and each motor's CAN ID and Master ID. |
| **`configs/robots/roboto_origin_visual.yaml`** | Head shells, V2.0 head STEP and the official D435i pose on the torso. The pinned `rpo.xml` stays unchanged. |
| **`configs/guest/`** | CAN, serial relay, virtual Xbox pad and depth relay inside the guest. |
| **`crates/spice`** | libngspice. The only crate allowed to use `unsafe`. |
| **`crates/core`** | YAML, netlist, MuJoCo/kinematics, CAN, gamepad, QEMU plan. |
| **`crates/server`** | axum HTTP, WebSocket snapshot stream, and static web UI. |
| **`crates/app`** | The `robospace` binary. |
| **`crates/desktop`** | Tauri desktop shell, `robospace-desktop`. The window opens local axum. |
| **`web/`** | Vue 3 + Three.js circuit and motion views. |
| **`Dockerfile` / `docker-compose.yml`** | Multi-stage image for `serve`, ngspice, MuJoCo and the QEMU guest. Cache volume holds meshes, STEP files and the Ubuntu image. |
| **`.github/workflows/ci.yml`** | Format, lint, serial tests, 100% line coverage, web build, Playwright e2e, desktop compiles. |
| **`.github/workflows/release.yml`** | CLI archives, desktop installers, and linux/amd64 images on DockerHub, GHCR and Quay. |

> **Ownership boundary:** after a motor is enabled and a board MIT command arrives, the built-in PD no longer claims that joint.

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🚀 Quick start

```bash
# 1. host packages
sudo apt install libngspice0 qemu-system-arm qemu-utils qemu-efi-aarch64 cloud-image-utils openssh-client

# 2. build
cargo build --release

# 3. check the host, print the deck, step once
./target/release/robospace doctor
./target/release/robospace elaborate
./target/release/robospace run --duration 2

# 4. build the web UI once, then serve
npm --prefix web install
npm --prefix web run build
./target/release/robospace serve --port 8770

# 5. fetch meshes, PCB models and the guest image
./target/release/robospace assets fetch roboto-origin
./target/release/robospace assets fetch boards
./target/release/robospace board fetch
./target/release/robospace board up

# or serve the compose image
docker compose up --build
```

> Without libngspice the deck still elaborates and the plant still steps; voltages stay empty and `doctor` says so. Without QEMU, inject CAN frames into the bridge to drive joints. WSL2 often has no `vcan`; the guest relay uses a TCP socket and the program still opens the CAN0 interface `can0`.
>
> During development, `npm --prefix web run dev` proxies `/api` to port 8770.

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🧰 Command line

The `robospace` binary elaborates the deck, steps the plant, serves the UI, and manages assets and the guest. `--config` selects the system YAML; the default is [`configs/default.yaml`](configs/default.yaml).

```bash
# Inspect and step
robospace doctor
robospace elaborate
robospace run --duration 2

# Serve the web UI (loopback by default)
robospace serve --port 8770
robospace serve --host 127.0.0.1 --port 8770

# Assets (not vendored)
robospace assets fetch roboto-origin
robospace assets fetch boards

# Simulated RDK X5
robospace board fetch
robospace board up
robospace board exec -- ./tools/start_robot.sh rpo default

# Desktop window around the same UI
cargo run -p robospace-desktop
```

> `board exec` SSHes into the guest. After the guest kernel reaches the serial login prompt, the page signs in as `ubuntu` and the circuit panel console is an Ubuntu TTY. Click that pane to type, paste with Ctrl+V or Ctrl+Shift+V, copy a selection with Ctrl+Shift+C, and run ordinary commands such as `ls`, `cd`, Tab completion, arrow-key history, and Ctrl+C. The page sets the guest serial TTY to the console rows and columns, so a full-screen editor such as `vi` draws the file in the visible pane. The same shell can start the motion program.
>
> `serve --host` stays on loopback for the CLI. The container image passes `0.0.0.0`. CAN, IMU, joy and depth bridges stay on `--bridge-host`, default `127.0.0.1`.

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🔌 Extend the circuit

Boards are YAML modules. A system file lists modules, ideal feeds, and links. The default system, and [`configs/examples/rdk_x5_tri_one.yaml`](configs/examples/rdk_x5_tri_one.yaml), connect the boards like this:

- 48 V pack to `tri_one.xt60_in`
- `tri_one.usbc_5v` to `rdk_x5.usbc_power` (the ideal 5 V feed is removed)
- a closed rear-switch link on the tri-in-one board, so the 5 V rail and the XT30 plugs are live
- `tri_one.usbc_can` to `rdk_x5.usb3_1`, so CAN0–CAN3 leave through that board. The tri-in-one `can` map and the RDK X5 `guest.can` map both assign every motor; they must match.

A power input cannot be ideal-fed and linked at the same time. An ideal feed cannot sit on a `power_out` whose rail already has a converter or a power input. Power links must be `power_out` to `power_in` at compatible voltages.

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🛳 Deployment

The same UI is served by `robospace serve`, by the Tauri desktop window, and by the compose image `roboflare/robospace`. Meshes, PCB STEP files and the Ubuntu image stay in `~/.cache/robospace`.

### 1. Host packages

```bash
sudo apt install libngspice0 qemu-system-arm qemu-utils qemu-efi-aarch64 cloud-image-utils openssh-client
```

### 2. Web UI

The web UI is `web/`. It opens in English. The header shows the RoboFlare mark and RoboSpace on the left, and a language menu switches between English and 中文. The browser keeps that choice. One header button toggles guest Start and Stop. Pause freezes circuit time, motion and the guest; Resume continues from that instant. Build it once so `serve` can host it:

```bash
npm --prefix web install
npm --prefix web run build
./target/release/robospace serve --port 8770
```

### 3. Desktop

The desktop app is a Tauri window around that same UI. It binds the server on `127.0.0.1` and opens the page there:

```bash
cargo run -p robospace-desktop
```

The installer is an Ubuntu `.deb`. Build it on Ubuntu:

```bash
cargo install tauri-cli --version "^2" --locked
cargo tauri build --config crates/desktop/tauri.conf.json
```

Ubuntu needs `libwebkit2gtk-4.1-dev`, `libgtk-3-dev`, and `patchelf`.

### 4. Container

See [Docker](#-docker).

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🐳 Docker

The image builds the Vue UI and `robospace`, then ships a runtime that can serve the page, run the ngspice deck, step MuJoCo, and boot the QEMU aarch64 Ubuntu guest. Meshes, PCB STEP files and the Ubuntu cloud image stay on the named volume `robospace-cache`, mounted at `/home/robospace/.cache/robospace` inside the container. The container listens on `0.0.0.0:8770`. Compose publishes that port, and guest SSH `2222`, on the host loopback by default.

Two equivalent builds share the image name `roboflare/robospace`. Build args may come from the shell or a local `.env` file:

```bash
# optional mirrors for the image build
export CARGO_MIRROR=sparse+https://mirrors.ustc.edu.cn/crates.io-index/
docker compose up --build
```

```bash
docker build --network=host \
  --build-arg BUILD_PROXY=http://127.0.0.1:7897 \
  --build-arg CARGO_MIRROR=sparse+https://mirrors.ustc.edu.cn/crates.io-index/ \
  -f Dockerfile -t roboflare/robospace .
docker compose up
```

| Build arg | Default | Role |
|---|---|---|
| `BUILD_PROXY` | empty | HTTP(S) proxy for apt, cargo, git and npm during the build. A host loopback proxy needs `docker build --network=host`. Compose 5.7+ can set `BUILD_NETWORK=host` for that path. |
| `CARGO_MIRROR` | empty | Sparse crates.io index mirror. Empty keeps `index.crates.io`. |
| `APT_MIRROR` | `mirrors.aliyun.com` | apt archive host. |
| `NPM_REGISTRY` | `https://registry.npmmirror.com` | npm registry for the web build. Empty uses `registry.npmjs.org`. |

Then open `http://127.0.0.1:8770`. Override the bind with `ROBOSPACE_BIND_HOST`, `ROBOSPACE_PORT` and `ROBOSPACE_SSH_PORT`. Asset downloads inside the container use `ROBOSPACE_HTTP_PROXY` / `ROBOSPACE_HTTPS_PROXY` when those are set. Compose leaves the host shell `HTTP_PROXY` unset inside the container, because a loopback proxy URL would point at the container itself.

```bash
docker compose exec robospace robospace assets fetch roboto-origin
docker compose exec robospace robospace assets fetch boards
docker compose exec robospace robospace board fetch
```

The page can start the guest after the image is cached. Host SSH to the guest uses the published `2222` port; `board exec` inside the container talks to `127.0.0.1:2222`. The image health check is `GET /api/health`. Compose does not pass `/dev/kvm` into the container, so the guest boots with TCG unless that device is added.

Published tags are `roboflare/robospace`, `ghcr.io/roboflare/robospace` and `quay.io/roboflare/robospace`, each with the release tag and `latest`. The published image is linux/amd64:

```bash
docker pull roboflare/robospace:latest
docker compose up
```

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🔨 Development

| Target | Effect |
|---|---|
| `cargo test -p robospace-core` | Core unit tests. |
| `cargo test -p robospace-core --features mujoco` | Core tests with the MuJoCo backend. |
| `cargo test --workspace -- --test-threads=1` | Workspace tests, single-threaded. |
| `cargo llvm-cov --workspace --all-features --fail-under-lines 100 -- --test-threads=1` | Line coverage gate. |
| `cargo clippy --workspace --all-targets -- -D warnings` | Lint with warnings as errors. |
| `npm --prefix web run build` | Build the Vue UI. |
| `npm --prefix web run test:e2e` | Playwright suite against `robospace serve`. |
| `cargo run -p robospace-desktop` | Open the desktop shell. |
| `docker compose up --build` | Build and serve the compose image. |

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## ✅ CI

[`.github/workflows/ci.yml`](.github/workflows/ci.yml) runs on push to `main`, on pull requests, and on `workflow_dispatch`.

| Job | What it checks |
|---|---|
| `test` | Builds the Vue UI, then `cargo fmt --check`, clippy with warnings as errors (including the MuJoCo feature), then `cargo test --workspace` and `--all-features`, both with `--test-threads=1`. Linux installs `libngspice0` and the Tauri build libraries. Unit tests run on Linux: the spice mock is a `.so` and several helpers are Unix-only. |
| `coverage` | Measures `cargo llvm-cov --workspace --all-features -- --test-threads=1`, uploads `lcov.info`, then fails unless every source line is executed (`--fail-under-lines 100`). The lcov report is uploaded even when the gate fails. |
| `web` | `npm --prefix web ci` and `npm --prefix web run build`. |
| `e2e` | Playwright Chromium against four `robospace serve` processes: default deck, tri-in-one example, open rear switch, and lone RDK X5. The suite also checks the serial console. The job runs the same `npm --prefix web run test:e2e` command as a local checkout. |
| `desktop` | Clippy and tests for `robospace-desktop` on Ubuntu. |

[`.github/workflows/release.yml`](.github/workflows/release.yml) runs when a GitHub release is created. Linux builds format, lint and test first. A failing Linux test run publishes neither archives, installers nor images.

| Deliverable | What is published |
|---|---|
| CLI archives | `robospace_<version>_linux_x86_64.tar.gz`. |
| Desktop installers | Ubuntu `.deb` (built on ubuntu-22.04). |
| Container images | linux/amd64 on DockerHub, GHCR and Quay. A smoke job pulls the published image and checks `/api/health`. |

Release image builds clear `APT_MIRROR`, `NPM_REGISTRY`, `CARGO_MIRROR` and `BUILD_PROXY` so the runners use the public Debian, npm and crates.io endpoints. DockerHub and Quay need `DOCKERHUB_USERNAME` / `DOCKERHUB_TOKEN` and `QUAY_USERNAME` / `QUAY_TOKEN`. GHCR uses `GITHUB_TOKEN`.

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🧠 CAN and joint ownership

CAN is the standard abbreviation of the bus protocol. The full name is Controller Area Network. CAN0–CAN3 joint maps live on the RDK X5 `guest.can` and on the tri-in-one board `can`. The guest Linux interfaces are `can0`–`can3`. Commands enter a joint by `(channel, can_id)`. Feedback returns on that motor's channel; the frame ID is the Master ID.

| Bus | Joints |
|---|---|
| CAN0 | left leg |
| CAN1 | right leg and waist |
| CAN2 | left arm |
| CAN3 | right arm |

Default CAN IDs are left leg 1–6, right leg 7–12, waist 13, left arm 14–18, right arm 19–23. Master ID = CAN ID + 16. On one CAN bus, CAN IDs and Master IDs are each unique, a Master ID cannot equal a CAN ID on the same bus, and Master ID stays in 1..=0x7FF. Damiao feedback D0 carries only the low 4 bits of the CAN ID, so motors 16–23 alias 0–7 in that nibble; the receiver identifies the motor by the Master ID in the frame header. D6 and D7 are MOS and rotor temperatures in °C: about 35 at idle, rising with joint torque. The two board maps must match; a missing joint, a duplicate joint or an unknown joint refuses to start.

Motors power up disabled (ERR 0, red LED). Enable (`0xFC`) sets ERR 1 and the green LED. Disable (`0xFD`) returns ERR 0 and the red LED. MIT frames are ignored until that motor is enabled. After enable, the first MIT command for a joint sets owner to `board`. If the tri-in-one `switched48` rail is known and near 0 V, every motor reports undervoltage (ERR 9) and the LED blinks red. Clear-error (`0xFB`) leaves the motor disabled when the rail is live again.

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🐋 Guest board

The motion program runs in a QEMU `virt` aarch64 Ubuntu 22.04 guest. QEMU attaches four Kvaser PCI CAN controllers. The cloud-init seed installs `linux-modules-extra` for the running kernel, because the cloud image `linux-modules` package has no `kvaser_pci` driver, then brings up the CAN0–CAN3 interfaces `can0`–`can3` at the YAML `can_bitrate`, plus `/dev/ttyUSB0` and a virtual Xbox pad, and bridges them to the host. Those interfaces are kind `can`, so `ip -details link show type can` and `ip -details -statistics link show type can` list them. Guest git uses HTTP/1.1 so `roboparty_deploy` can be cloned from Gitee. The guest turns off unattended-upgrades and the apt daily timers, so `sudo apt update` and `sudo apt install` in the guest do not wait on `/var/lib/dpkg/lock-frontend`. cloud-init adds the ROS 2 Humble apt source, so `sudo apt install -y ros-humble-joy` finds the package. After a guest reboot, `robospace-guest.service` brings those interfaces back. The HIPNUC YAML baud is 921600. The IMU USB plug is RDK `usb3_2`. The host emits one HI91 frame every 2 ms from the plant IMU. If RDK `vin5v` is known and 0 V, the host stops those frames. The optional D435i is recorded on RDK `usb3_3`. The host does not pass USB through to the guest. A TCP bridge on port 8775 carries 480×270 Z16 frames. When ROS 2 is already installed, the guest publishes `/camera/camera/depth/image_rect_raw`. The unmodified `start_camera.sh` still waits for a real RealSense. In this simulator, skip RealSense and start `depth_node` on the existing topic with `depth.launch.py start_camera:=false`. If `vin5v` is 0 V the camera is unpowered and stops frames. After `./tools/start_robot.sh`, use an XInput pad on the operator computer: X enable/disable, A reset, B inference, Y switch cmd_vel, LB switch policy, RB switch motion, right stick move, LT/RT turn.

```bash
robospace board fetch
robospace board up
robospace board exec -- ./tools/start_robot.sh rpo default
```

The guest is generic aarch64 Ubuntu. It is not the D-Robotics 6.1.83 realtime kernel and not a BPU model. The YAML CPU is `cortex-a55`; if this QEMU build has no such model, `board up` uses `cortex-a72` and `doctor` prints both names. After the serial login prompt, the page console is an Ubuntu TTY: it accepts ordinary commands, Tab completion, arrow keys, Ctrl+C, copy, and paste. The page sets that TTY to the console size, so `vi` shows the file in the visible pane. Ubuntu cloud images ship a 2.2 GiB disk; `board up` grows that qcow2 to 16 GiB and the guest expands `/`, so ROS 2 Humble and `roboparty_deploy` fit. Guest git uses HTTP/1.1, so `git clone https://gitee.com/bangeek/roboparty_deploy.git` follows the same steps as a real RDK X5. Gitee returns 400 when the client advertises HTTP/2. The guest turns off unattended-upgrades, so installing packages with `apt` follows the same commands as a real RDK X5. Boot adds the ROS 2 Humble apt source, so packages such as `ros-humble-joy` install with `apt`. Start stops a leftover QEMU that still holds the cloud image, so a killed `serve` does not leave `qemu-img info` unable to open the qcow2.

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🌐 HTTP API

axum serves the UI and these routes:

| Route | Role |
|---|---|
| `GET /api/health` | Liveness. `ok` is false when the circuit backend is `ngspice-error`. The backend name stays `ngspice-error`; the ngspice log goes in `message`. |
| `GET /api/session` | One-time token for mutating routes. |
| `GET /api/scene` | Boards, connectors, robot and CAN map. |
| `GET /api/snapshot` | Latest joints, rails, currents, guest phase, SSH address, pause flag and IMU sample. |
| `GET /api/deck` | Elaborated SPICE deck. |
| `GET /api/stream` | WebSocket snapshot stream, about 30 Hz. Serial text is sent when it changes. |
| `POST /api/board` | Guest `up` / `down` / `exec` / serial / resize, plus `pause` / `resume`. Requires `X-Robospace-Token`. |
| `POST /api/joy` | One Xbox pad frame from the page Gamepad API. Requires `X-Robospace-Token`. |
| `GET /api/depth` | Latest 480×270 Z16 depth frame. Snapshot JSON does not carry the frame. |
| `GET /api/assets/{*path}` | Cached meshes, MJCF, URDF and PCB STEP. |

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🛡️ Limits

- Not the D-Robotics 6.1.83 realtime kernel and not a BPU model. The guest is generic aarch64 Ubuntu.
- Averaged circuit: resistors, inductors on windings, ideal sources. No switched MOSFET netlist and no PCB copper.
- Motor windings are optional YAML. When a winding is bound to a joint, MuJoCo torque is `N · Kt · I` from ngspice. The default decks do not include windings, so joint torque comes from the CAN command or the hold PD.
- With the description bundle cached, the 3D view draws the pinned STL meshes on the MJCF body frames. `assets fetch roboto-origin` also stores the appearance head STLs and the V2.0 head STEP files. Those overlay meshes stay out of git. If any of that bundle is missing, the view falls back to a partial or approximate skeleton and says that `robospace assets fetch roboto-origin` is needed. Each motor carries a status LED: red disabled, green enabled, blinking red on undervoltage. Circuit 2D/3D keep the three existing modules and only mark D435i status on RDK `USB3 3`.
- `robospace assets fetch boards` stores the official RDK X5 and tri-in-one PCB models. The circuit 2D view is a board top view; the 3D view uses studio lighting. With the cache, 3D draws those models. RDK sockets that are already in the STEP are not covered by a second box; HDMI, the four USB 3 ports, and the tri-in-one connectors still get stand-in bodies because that STEP does not contain them. Without the cache the board body stays a box, the connectors stay in place, and the page says that `robospace assets fetch boards` is needed. The battery stays a box. Those coordinates are view placement, not a fabrication drawing. Wires between the RDK X5 and the tri-in-one board leave each connector and follow a polyline around the board outlines. Each wire keeps its own lane. The diagram does not caption wire names or currents. Connector names sit next to their connectors with an even gap, aligned with that connector. When two names would overlap, the view staggers them vertically, and a long name can wrap onto two lines.

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 📚 Documentation

| Document | Purpose |
|---|---|
| [`README.md`](./README.md) | English page. |
| [`README_cn.md`](./README_cn.md) | Simplified Chinese page. |
| [`screenshots/`](./screenshots/) | Web UI captures. |
| [`releasenotes.md`](./releasenotes.md) | Delivered capabilities and known limits. |
| [`releasenotes_cn.md`](./releasenotes_cn.md) | Simplified Chinese release notes. |
| [`arch.png`](./arch.png) | English architecture diagram. |
| [`arch_cn.png`](./arch_cn.png) | Chinese architecture diagram. |
| [`dataflow.png`](./dataflow.png) | English data-flow diagram. |
| [`dataflow_cn.png`](./dataflow_cn.png) | Chinese data-flow diagram. |
| [`AGENTS.md`](./AGENTS.md) | Engineering entry, layout and conventions. |
| [`requirements.md`](./requirements.md) | Functional requirements and acceptance. |
| [`task.md`](./task.md) | Implementation checklist. |
| [`configs/default.yaml`](./configs/default.yaml) | Default system deck. |
| [`Dockerfile`](./Dockerfile) | Multi-stage image for the Vue UI, `robospace serve`, ngspice, MuJoCo and the QEMU guest. |
| [`docker-compose.yml`](./docker-compose.yml) | Container serve, cache volume and loopback ports. |
| [`.github/workflows/ci.yml`](./.github/workflows/ci.yml) | Format, lint, tests, coverage, web, e2e and desktop gates. |
| [`.github/workflows/release.yml`](./.github/workflows/release.yml) | CLI archives, desktop installers and linux/amd64 images. |

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 📝 License

MIT. See [LICENSE](./LICENSE).

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🤝 Engineering conventions

This repository follows the Harness Engineering philosophy: the repository is the agent's context, and the documents that govern it are versioned alongside the code.

- [`AGENTS.md`](./AGENTS.md) — agent engineering context entry and directory index
- [`requirements.md`](./requirements.md) — requirements spec (feature boundaries / exceptions / acceptance criteria), human-review-gated before implementation
- [`task.md`](./task.md) — implementation task checklist
- The host does not embed ROS or ONNX.
- Meshes and the Ubuntu image stay out of git.
- Circuit values carry a `source`. Schematic coordinates are not fabrication dimensions.
- After a motor is enabled and a board MIT command arrives, the built-in PD no longer contends for that joint.
- Joint maps for `can0`–`can3` are written in the RDK X5 `guest.can` and the tri-in-one board `can`. Commands enter a joint by `(channel, can_id)`. Feedback returns on that motor channel's Master ID.

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

---

<div align="center">

Copyright © 2026 [roboflare][org]. <br/>
This project is [MIT](./LICENSE) licensed.

</div>

<!-- LINK GROUP -->

[org]: https://github.com/roboflare
[release-shield]: https://img.shields.io/github/v/release/roboflare/robospace?style=flat-square&labelColor=black&color=555
[release-link]: https://github.com/roboflare/robospace/releases
[ci-shield]: https://img.shields.io/github/actions/workflow/status/roboflare/robospace/ci.yml?style=flat-square&labelColor=black&color=555
[ci-link]: https://github.com/roboflare/robospace/actions/workflows/ci.yml
[language-shield]: https://img.shields.io/badge/language-Rust-555?style=flat-square&labelColor=black
[language-link]: ./Cargo.toml
[license-shield]: https://img.shields.io/github/license/roboflare/robospace?style=flat-square&labelColor=black&color=555
[license-link]: ./LICENSE
[lastcommit-shield]: https://img.shields.io/github/last-commit/roboflare/robospace?style=flat-square&labelColor=black&color=555
[lastcommit-link]: https://github.com/roboflare/robospace/commits/main
