# robospace

This note describes the simulator's delivered capabilities and current limits.

[English](./releasenotes.md) · [简体中文](./releasenotes_cn.md)

## Highlights

- The host runs an ngspice netlist and a MuJoCo plant. The motion program runs inside a simulated RDK X5: QEMU `virt` with Ubuntu 22.04, `can0`–`can3`, a HIPNUC serial port, and a virtual Xbox pad.
- The host does not link ROS or ONNX. Those stay in the guest, the same place they run on the real board.
- The default deck shows the D-Robotics RDK X5 and the ROBOTO ORIGIN tri-in-one board together. A 48 V pack feeds the tri-in-one board, the rear switch is closed, Type-C 5 V feeds the RDK, and USB2CAN lands on one RDK USB 3 port. The HiPNUC IMU USB plug is recorded on RDK `usb3_2`. The optional D435i USB plug is recorded on RDK `usb3_3`.
- `can0`–`can3` bind every ROBOTO ORIGIN motor. Commands match bus and CAN ID. Feedback returns on that motor's bus with Master ID = CAN ID + 16.
- The same Vue UI opens in the browser, in the Tauri desktop window, and from the compose image.

## Features

**Circuit.** Boards are YAML modules. A system file lists modules, ideal feeds, and links. Power links run `power_out` to `power_in` through a wire resistance. A power input cannot be ideal-fed and linked at the same time. An ideal feed cannot drive a converter-backed `power_out`. Voltage mismatch, a floating `power_in`, or an unknown port refuses to start. libngspice solves the operating point. Without that library the plant still steps, voltages stay empty, and `doctor` says so. Optional windings turn joint torque into `N · Kt · I`. The default decks omit windings.

**Motion.** ROBOTO ORIGIN is fixed-base, 23 hinges from `rpo_description` `mjcf/rpo.xml` at commit `9634c8b357255fac0e9f9ba5f0486ccb04cc7019`. Files are checked by SHA-256 and stay out of git. With the cache, the 3D view draws the pinned STL meshes. Without it, the view is an approximate skeleton and says so. Motors power up disabled. Until a joint is enabled and the guest sends a Damiao MIT frame, a joint PD hold keeps the default pose. After open, the knees stay near that pose. Disable returns that joint to hold. If the tri-in-one switched 48 V rail is known and near 0 V, motors report undervoltage. Feedback frames use the Master ID; D6/D7 carry a thermal-model temperature. The plant IMU on `base_link` feeds HIPNUC HI91 at 500 Hz. Without meshes the sample is a rest pose. Circuit 2D/3D mark IMU status beside RDK `USB3 2` and D435i status beside RDK `USB3 3`. The circuit views do not add a camera module. Motion 2D/3D mark the IMU, the overlaid head and the D435i. The motion panel shows the live IMU sample and a 480×270 depth preview. The pinned `rpo.xml` stays the headless 23-DoF model. Head shells and V2.0 head STEP files come from `assets fetch roboto-origin`.

**Guest.** `board fetch` downloads the aarch64 Ubuntu 22.04 cloud image. `board up` grows that qcow2 to 16 GiB, then boots QEMU `virt`. The guest expands `/` so ROS 2 Humble and `roboparty_deploy` fit. The configured CPU is `cortex-a55`; when the installed QEMU lacks that model the command uses `cortex-a72`. QEMU attaches four Kvaser PCI CAN controllers. cloud-init installs `linux-modules-extra` for the running kernel, then brings up kind `can` interfaces `can0`–`can3` at `can_bitrate`, plus `/dev/ttyUSB0` and a virtual Xbox pad, and bridges them to the host. `ip -details link show type can` and `ip -details -statistics link show type can` list those four interfaces. Guest git uses HTTP/1.1, so `git clone https://gitee.com/bangeek/roboparty_deploy.git` succeeds. The guest turns off unattended-upgrades, so `apt` in the guest does not wait on the dpkg lock. cloud-init adds the ROS 2 Humble apt source, so `sudo apt install -y ros-humble-joy` finds the package. Start stops a leftover QEMU that still holds the cloud image. After a guest reboot, `robospace-guest.service` brings those interfaces back. After the serial login prompt, the page signs in as `ubuntu` and the circuit console is an Ubuntu TTY. It accepts ordinary commands, Tab completion, arrow keys, Ctrl+C, copy, and paste. The page sets the guest serial TTY to the console rows and columns, so `vi` draws the file in the visible pane. The serial pane stays pinned to the latest output. After `./tools/start_robot.sh`, an XInput pad on the operator computer uses the official button map.

**Web and desktop.** The page opens in English. The header shows the RoboFlare mark and RoboSpace; a language menu switches to 中文 and the browser keeps that choice. One header button toggles guest Start and Stop. Pause and Resume freeze and continue the plant and the guest. Circuit 2D is a board top view; circuit 3D uses studio lighting. Both views place connectors from the same board coordinates. Wires between the RDK X5 and the tri-in-one board follow polylines around the outlines, keep their own lanes, and carry no captions. Connector names sit next to their sockets with an even gap. With `assets fetch boards`, 3D draws the official PCB models. Power connector labels on the circuit 2D view show that port's rail voltage. The RDK `USB3 2` label shows IMU USB status. The RDK `USB3 3` label shows D435i status: online, unpowered, or no model. The motion panel lists every motor with bus, CAN ID, Master ID, live position, velocity, torque, owner (`hold` or `board`), and winding current when a winding is bound. It also shows the IMU sample, gamepad connection, source and the official button map. Motion 2D/3D mark the IMU. The ROBOTO ORIGIN 3D view draws a status LED on each motor: red when disabled, green when enabled, blinking red on a fault. `robospace-desktop` opens that same UI on a local axum server.

**CLI and HTTP.** `run`, `serve`, `doctor`, `elaborate`, `assets fetch`, and `board fetch|up|exec`. `serve` listens on `127.0.0.1:8770` by default. CAN, IMU and joy bridges bind loopback unless `--bridge-host` is set. The server exposes `/api/health`, `/api/session`, `/api/scene`, `/api/snapshot`, `/api/deck`, `/api/board`, `/api/joy`, `/api/depth`, `/api/assets/{*path}`, and a WebSocket `/api/stream`. Snapshot JSON does not carry the depth frame. Mutating routes require `X-Robospace-Token`. The circuit panel shows the guest SSH address. `board exec` returns the remote exit code.

**Container.** The image builds the Vue UI and `robospace`, then ships libngspice, QEMU, and the guest firmware. Meshes, PCB STEP files, and the Ubuntu image stay on a cache volume. Compose publishes the UI and guest SSH on loopback by default.

**Quality.** Workspace unit tests run serially. CI fails unless every Rust source line is executed, builds the web UI, runs the Playwright suite against four `serve` processes, compiles the desktop shell on Linux, and checks that the compose image answers `/api/health` with `ok`.

## Getting started

```bash
cargo build --release
./target/release/robospace doctor
./target/release/robospace serve --port 8770
```

```bash
npm --prefix web install
npm --prefix web run build
```

```bash
robospace assets fetch roboto-origin
robospace assets fetch boards
robospace board fetch
robospace board up
```

```bash
docker compose up --build
```

Host packages: `libngspice0`, `qemu-system-arm`, `qemu-utils`, `qemu-efi-aarch64`, `cloud-image-utils`, `openssh-client`. Downloads honour `HTTPS_PROXY` or `HTTP_PROXY`. Loopback stays off the proxy.

## Packages and deployment

- CLI archives: linux x86_64.
- Desktop installers: Ubuntu `.deb`.
- Container image `roboflare/robospace` on DockerHub, `ghcr.io/roboflare/robospace`, and `quay.io/roboflare/robospace`, tagged with the release and `latest`. The published image is linux/amd64.

## Known limitations

- The guest is generic aarch64 Ubuntu, not the vendor 6.1.83 realtime kernel, and not a BPU model.
- The circuit is a lumped average model: resistors, inductors on windings, ideal sources. No switched MOSFET netlist and no PCB copper.
- Default decks have no windings, so joint torque comes from the CAN command or the hold PD.
- Board coordinates are view placement, not a fabrication drawing. The battery stays a box. The tri-in-one STEP is a bare board, so those connectors stay stand-in bodies.
- No recording, bench, or robot-side agent.
- WSL2 often has no `vcan`. The guest relay uses a TCP socket and the program still opens `can0`.

## Assets and licensing

- Repository code is MIT.
- `rpo_description` meshes and the official PCB models are downloaded, not vendored.
- The Ubuntu cloud image is downloaded by `board fetch`.

## Versions

### Unreleased

Changes after `v0.5.0`, including the current tree:

- Overlay the ROBOTO ORIGIN head and D435i on the torso without changing the pinned 23-DoF `rpo.xml`. Mark the camera on RDK `USB3 3`. Simulate 480×270 Z16 depth, preview it on the page, and let the guest publish `/camera/camera/depth/image_rect_raw` when ROS 2 is present. Skip the unmodified RealSense `start_camera.sh` wait; launch `depth.launch.py start_camera:=false` against the existing topic.
- Grow the Ubuntu cloud qcow2 to 16 GiB so ROS 2 Humble and `roboparty_deploy` fit. The guest then expands `/`.
- After login, keep the serial console as an Ubuntu TTY with copy, paste, Tab completion, arrow keys, and Ctrl+C.
- Install `linux-modules-extra` in the guest and create `can0`–`can3`. The pad relay writes native `input_event` records to uinput. `robospace-guest.service` restores the bridges after a reboot.
- Attach four Kvaser PCI CAN controllers in QEMU so guest `can0`–`can3` are kind `can`. `ip -details link show type can` and `ip -details -statistics link show type can` list those four interfaces.
- Keep guest git on HTTP/1.1 so Gitee does not reject `roboparty_deploy` clones with HTTP 400 after an HTTP/2 advertisement.
- Turn off guest unattended-upgrades and apt daily timers so `apt` in the guest does not fail with `Could not get lock /var/lib/dpkg/lock-frontend`.
- Add the ROS 2 Humble apt source in the guest so `sudo apt install -y ros-humble-joy` does not fail with `Unable to locate package`.
- Stop a leftover guest QEMU on Start so `qemu-img info` can open the cloud image after `serve` is killed.
- Pause and Resume freeze and continue the plant and the guest. The header start button says Start.
- Add web UI screenshots in `screenshots/`.
- Build the compose image on the engine default network so `docker compose up --build` works on Compose 5.1 with Buildx that requires the `network.host` entitlement. A host loopback proxy still uses `docker build --network=host`.
- Drop the circuit panel list of rail voltages and link currents. Power connector labels still show rail voltage, and the snapshot still carries rails and currents.

### v0.5.0 — 2026-12-25

- Drop the linux arm64 CLI archive from release. CLI archives stay linux x86_64.
- Publish the container image for linux/amd64.

### v0.4.0 — 2026-12-25

- Show each ROBOTO ORIGIN motor LED in the 3D view: red when disabled, green when enabled, blinking red on a fault.
- Bridge an XInput pad into the guest as a virtual Xbox controller so `joy_node` and `start_robot.sh` can drive ROBOTO ORIGIN.
- Drop Windows and macOS from CI and release. Publish Linux CLI archives and the Ubuntu `.deb`. Compile the desktop shell on Linux in CI.

### v0.3.0 — 2026-12-25

- Place every RDK X5 and tri-in-one connector on the board. Draw both boards as a top view and a studio 3D scene.
- Bind `can0`–`can3` to every ROBOTO ORIGIN motor, with CAN ID and Master ID on each joint.
- Show live rail voltages, link currents, and motor state while the plant runs.
- Route board wires around outlines. Keep connector labels next to their sockets, aligned, with an even gap.
- Brand the header as RoboSpace. Toggle guest start and stop with one button.
- Keep the serial log pinned to the latest boot output. After login, open an Ubuntu shell on that console.
- Add architecture and data-flow diagrams.
- Ship a compose image for `serve`, ngspice, MuJoCo, and the QEMU guest.
- Add CI for serial unit tests, a 100% line-coverage gate, Playwright e2e, and desktop compiles. Add a release workflow for CLI archives, desktop installers, and multi-arch images.

### v0.2.0 — 2026-12-17

- Draw the official RDK X5 and tri-in-one PCB models after `assets fetch boards`.
- Pass KVM and TCG as separate QEMU accelerators. Fall back to a CPU model the installed QEMU actually has.
- Keep the 3D canvas and the circuit diagram from enlarging the page.

### v0.1.0 — 2026-12-17

- Circuit simulation and MuJoCo motion for ROBOTO ORIGIN on a simulated RDK X5.
- Cover every Rust crate line in the workspace at that tag. Exercise the live web UI for the default board and the tri-in-one link.
- Open the Vue UI in a Tauri system WebView.
- Draw the pinned ROBOTO ORIGIN meshes. Download pinned assets through `HTTPS_PROXY`.
- Show the RDK X5 and the tri-in-one board together. Open the UI in English and switch to Chinese.
