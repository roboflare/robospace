# robospace

Circuit simulation and MuJoCo motion for RoboParty ROBOTO ORIGIN.

The host process runs an ngspice netlist and a MuJoCo plant. The motion program runs inside a simulated RDK X5: a QEMU `virt` guest with Ubuntu 22.04, `can0`–`can3`, and a HIPNUC serial port. The host does not link ROS or ONNX. Those stay in the guest, the same place they run on the real board.

[English](./README.md) · [简体中文](./README_cn.md)

## What runs by default

- Electrical / circuit: D-Robotics RDK X5 and the ROBOTO ORIGIN tri-in-one board together. A 48 V pack feeds the tri-in-one board. The rear switch is closed, Type-C 5 V feeds the RDK X5, and USB2CAN lands on one RDK USB 3 port. The ideal 5 V source is not in this deck.
- Motion: ROBOTO ORIGIN, fixed base, 23 hinges from `rpo_description` `mjcf/rpo.xml` at commit `9634c8b357255fac0e9f9ba5f0486ccb04cc7019`.
- Until the guest sends a Damiao MIT frame, a joint PD hold keeps the default pose. The first CAN command for a joint takes that joint over.
- `can0` is the left leg, `can1` the right leg and waist, `can2` the left arm, `can3` the right arm. [`configs/robots/roboto_origin.yaml`](configs/robots/roboto_origin.yaml) lists each motor CAN ID; Master ID is CAN ID + 16. Commands are matched by bus and CAN ID. Feedback returns on that motor's bus with the Master ID.
- While the plant is running, the circuit panel lists each board rail voltage and each link current. The motion panel lists every motor with its bus, CAN ID, Master ID, live position, velocity, torque, owner (`hold` or `board`), and winding current when a winding is bound.

## Extend the circuit

Boards are YAML modules. A system file lists modules, ideal feeds, and links. The default system, and [`configs/examples/rdk_x5_tri_one.yaml`](configs/examples/rdk_x5_tri_one.yaml), connect the boards like this:

- 48 V pack to `tri_one.xt60_in`
- `tri_one.usbc_5v` to `rdk_x5.usbc_power` (the ideal 5 V feed is removed)
- a closed rear-switch link on the tri-in-one board, so the 5 V rail and the XT30 plugs are live
- `tri_one.usbc_can` to `rdk_x5.usb3_1`, so `can0`–`can3` leave through that board. The tri-in-one `can` map and the RDK X5 `guest.can` map both assign every motor; they must match.

A power input cannot be ideal-fed and linked at the same time. Power links must be `power_out` to `power_in` at compatible voltages.

## Commands

```bash
cargo build --release
./target/release/robospace doctor
./target/release/robospace elaborate
./target/release/robospace run --duration 2
./target/release/robospace serve --port 8770
```

The web UI is `web/`. It opens in English. The header shows the RoboFlare mark and RoboSpace, and a language menu switches between English and 中文. The browser keeps that choice. Build it once so `serve` can host it:

```bash
npm --prefix web install
npm --prefix web run build
```

During development, `npm --prefix web run dev` proxies `/api` to port 8770.

The desktop app is a Tauri window around that same UI. It binds the server on `127.0.0.1` and opens the page there:

```bash
cargo run -p robospace-desktop
```

Installers are Ubuntu `.deb`, Windows `.msi`, and macOS `.dmg`. Build the one for the machine you are on:

```bash
cargo install tauri-cli --version "^2" --locked
cargo tauri build --config crates/desktop/tauri.conf.json
```

Ubuntu needs `libwebkit2gtk-4.1-dev`, `libgtk-3-dev`, and `patchelf`. Windows uses WebView2. macOS uses WKWebView. A `.msi` or `.dmg` is produced on that operating system; this repo's config lists all three targets.

Assets and the guest image are downloaded, not vendored:

```bash
robospace assets fetch roboto-origin
robospace assets fetch boards
robospace board fetch
robospace board up
robospace board exec -- ./tools/start_robot.sh rpo default
```

Those downloads use `HTTPS_PROXY` or `HTTP_PROXY` when one is set. Loopback is not sent through the proxy.

`board exec` SSHes into the guest. Installing `roboparty_deploy`, ROS 2 Humble, and the policy weights is the same job as on a real RDK X5. The cloud-init seed creates `can0`–`can3` and `/dev/ttyUSB0` and bridges them to the host.

After the guest kernel reaches the serial login prompt, the page signs in as `ubuntu` and the circuit panel console accepts commands. Click that pane to type, or run the motion program from the shell.

## Host packages

```bash
sudo apt install libngspice0 qemu-system-arm qemu-efi-aarch64 cloud-image-utils openssh-client
```

Without libngspice the deck still elaborates and the plant still steps; voltages stay empty and `doctor` says so. Without QEMU, inject CAN frames into the bridge to drive joints. WSL2 often has no `vcan`; the guest relay uses a TCP socket and the program still opens `can0`.

## Limits

- Not the vendor 6.1.83 realtime kernel and not a BPU model. The guest is generic aarch64 Ubuntu.
- Averaged circuit: resistors, capacitors are optional, inductors on windings, ideal sources. No switched MOSFET netlist and no PCB copper.
- Motor windings are optional YAML. When a winding is bound to a joint, MuJoCo torque is `N · Kt · I` from ngspice. The default decks do not include windings, so joint torque comes from the CAN command or the hold PD.
- With the description bundle cached, the 3D view draws the pinned STL meshes on the MJCF body frames. If that bundle is missing, the view is an approximate skeleton and says so.
- `robospace assets fetch boards` stores the official RDK X5 and tri-in-one PCB models. The circuit 2D view is a board top view; the 3D view uses studio lighting. With the cache, 3D draws those models. RDK sockets that are already in the STEP are not covered by a second box; HDMI, the four USB 3 ports, and the tri-in-one connectors still get stand-in bodies because that STEP does not contain them. Without the cache the board body stays a box, the connectors stay in place, and the page says so. The battery stays a box. Those coordinates are view placement, not a fabrication drawing. Wires between the RDK X5 and the tri-in-one board leave each connector and follow a polyline around the board outlines. Each wire keeps its own lane. The diagram does not caption the wires; link current stays in the status area. Connector names sit next to their connectors with an even gap, aligned with that connector. When two names would overlap, the view staggers them or wraps a long name onto two lines.
