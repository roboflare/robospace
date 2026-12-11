# robospace

Hardware-in-the-loop simulator for the RoboParty **RPO** humanoid: MuJoCo physics,
the deploy stack's own ONNX policies, a browser UI, a desktop UI, and an optional
ROS 2 bridge over zenoh. One binary, no ROS installation required.

**English** | [中文](#中文)

---

## English

### What it is

`robospace` runs the same artefacts the robot runs — the pinned URDF/MJCF, the
deploy stack's `robot.yaml`, its policy specs and ONNX models — inside MuJoCo,
and exposes the result through three front ends that all drive one engine:

* `robospace gui` — native window (egui + wgpu),
* `robospace serve` — headless engine plus the web UI and HTTP/WebSocket API,
* `robospace sim up` — simulated hardware (vcan, PTY, TCP relay) for an
  external deploy stack.

It is a **simulator**, not a controller: no walking controller is written by
hand, nothing is trained here, and the robot walks because the upstream policy
walks.

### Quick start

```bash
cargo build --release --features gui,mujoco,policy

# once: download the pinned asset bundle (needs network, see "Licences")
robospace assets fetch rpo

robospace gui                       # desktop
robospace serve --port 8770         # http://127.0.0.1:8770
robospace sim run --scenario walk-straight --duration 20
```

The asset bundle is content-addressed under `~/.cache/robospace/assets/rpo/<sha>`
(`ROBOSPACE_ASSETS_DIR` overrides the root). Every file is verified against a
pinned SHA-256 before use; a policy that changed upstream is rejected instead of
producing numbers nobody can reproduce.

### Architecture

```
                       ┌──────────────── robospace (one binary) ────────────────┐
   CLI (clap) ────────▶│ gui · serve · sim run/up · bench · record · replay     │
                       │                    │                                   │
                       │        ┌───────────┴────────────┐                      │
                       │        ▼                        ▼                      │
                       │  SimHost thread            web API (axum)              │
                       │  snapshot broadcast  ◀──── /api/snapshot, /api/stream   │
                       │  command channel     ◀──── /api/command                │
                       │        │                                               │
                       │        ▼                                               │
                       │  core::Engine ── MuJoCo backend ── RobotModel (URDF)   │
                       │     ├── policy: obs assembly → tract ONNX → targets    │
                       │     ├── fallback chain (official ONNX → stand)         │
                       │     ├── bus: CAN / PTY / TCP relay + hardware model    │
                       │     ├── metrics, odometry, recorder                    │
                       │     └── ros: CDR codec + zenoh session (optional)      │
                       └────────────────────────────────────────────────────────┘
                                   │                        │
                        hardware interfaces        ROS 2 zenoh bridge
                        (vcan, PTY, TCP)           (/odom, /cmd_vel, ...)
```

Crates: `crates/core` (engine, policy, bus, ROS codec), `crates/server`
(HTTP/WebSocket + SPA), `crates/app` (CLI, GUI, entry points), `crates/agent`
(the relay agent that runs on the robot).

### Where the numbers come from

Nothing is tuned to make a demo look good; every parameter is either read from
the pinned bundle or given on the command line.

| Value | Source |
|---|---|
| Link geometry, inertials, meshes | `Roboparty/rpo_description` @ `9634c8b…` (URDF + MJCF), CERN-OHL-W-2.0 |
| Joint order, limits, PD gains, bus ids | the bundle's `robot.yaml`, parsed at load |
| Policy inputs/outputs, scaling, decimation | the deploy stack's spec YAML (`configs/*.yaml`) |
| ONNX weights | `Roboparty/roboparty_inference` @ `49c7872…`, GPL-3.0 |
| Physics rate | `sim.rate_hz`, default 1000 Hz; the policy runs at `dt × decimation` (50 Hz for the official spec) |
| Command clipping / ramp | `clip_cmd` in the spec; `--cmd-ramp` overrides the ramp |
| Unknown quantities (battery charge, capacity) | `NaN` or empty arrays — never a fabricated measurement |

### Commands

| Command | What it does |
|---|---|
| `gui` | desktop window (default when no subcommand is given) |
| `serve` | headless engine, web UI, REST + WebSocket API |
| `sim run` | one scenario to completion, optional recording |
| `sim up` | simulated hardware for an external deploy stack: `--mode topic`, `vcan`, `pty` or `tcp` |
| `bench` | batch runs across velocities × terrains × seeds |
| `record` / `replay` | write and replay `.rosrec` runs |
| `assets fetch/status/dir` | manage the pinned bundle |
| `doctor` / `boards` | environment readiness and board topology |
| `robospace-agent` | separate binary: the relay agent that runs on the robot |

Scenarios: `stand`, `policy-stand`, `walk-straight`, `walk-turn`, `walk-omni`,
`walk-rough`, `walk-stairs`, `walk-cmd-step`, `getup`, `motion-track`,
`walk-can-drop`.

### Web API

| Method | Path | Purpose |
|---|---|---|
| GET | `/api/health` | readiness, asset state, policy source |
| GET | `/api/scene` | links, joints, mesh URLs |
| GET | `/api/terrain` | drawable ground for the current preset |
| GET | `/api/config` | the resolved `robospace.yaml` |
| GET | `/api/snapshot` | latest snapshot, for polling clients |
| GET | `/api/assets/{sha}/{name}` | pinned STL / height field |
| POST | `/api/command` | velocity, terrain, policy, scenario, faults |
| GET | `/api/stream` | 30 Hz snapshot stream |

Authentication is off on loopback and mandatory everywhere else (`--token`).

### ROS 2 over zenoh

The `ros` feature (compiled in for release builds, off by default in a plain
`cargo build`) publishes CDR payloads on the key expressions that
`zenoh-bridge-ros2dds` maps to DDS topics. No ROS installation is needed on the
simulator side. Building it in is `--features gui,mujoco,policy,ros`.

| ROS topic | Type | Direction |
|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | publish |
| `/imu/data` | `sensor_msgs/msg/Imu` | publish |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | publish |
| `/odom` | `nav_msgs/msg/Odometry` | publish |
| `/tf` | `tf2_msgs/msg/TFMessage` | publish |
| `/robospace/telemetry` | `std_msgs/msg/String` (snapshot JSON) | publish |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | subscribe |
| `/joint_commands` | `sensor_msgs/msg/JointState` | subscribe |

The bridge maps `/odom` to the zenoh key `odom`: the leading slash is dropped and
only a bridge namespace is prepended. `rmw_zenoh`'s `rt/` scheme is a different
transport and matches nothing here.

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

`--ros` forces the bridge on, `--no-ros` forces it off; without either, the
`ros.enabled` flag in `robospace.yaml` decides (`true` by default, endpoint
`tcp/127.0.0.1:7447`). A bridge that is not running costs one warning, not a
failed run: the task retries every two seconds.

The bridge creates a DDS publisher for a topic only once a *typed* DDS reader
exists for it, so the first `ros2 topic echo /odom` may answer "does not appear
to be published yet" until some node has subscribed with a known type. The same
discovery delay applies in the other direction: a `ros2 topic pub` that runs for
less than a couple of seconds can end before the bridge has noticed it.

### Fallback policy and licences

Policy resolution order: `--policy` file → `--spec` name → `policy.model` from
the config → the official fallback ONNX → the standing controller. `--no-fallback`
turns the chain into a hard failure, and `policy.fallback.on_error` in
`robospace.yaml` controls the same behaviour for the server.

The code here is MIT. The assets are not:

* `rpo_description` (URDF/MJCF/meshes) is **CERN-OHL-W-2.0**,
* the ONNX policies and motion clips are **GPL-3.0**.

Neither can be vendored into this repository, so both are fetched on first use
and verified against pinned hashes. That means **the first run needs network**;
after `robospace assets fetch rpo` the simulator is fully offline. The bundle
carries a `THIRD_PARTY_NOTICES.md` recording what came from where, and the
fallback ONNX is used as a separate work, not linked into the binary.

### Packaging

```bash
pnpm -C web build                                   # the SPA is embedded by rust-embed
cargo build --release --features gui,mujoco,policy,ros
scripts/package.sh                                  # .deb + .AppImage (Linux), .dmg (macOS)
```

`cargo-dist` (see `dist-workspace.toml`) produces the release archives for
Linux/macOS/Windows, the `.msi`, and the shell/powershell installers; its release
workflow also builds the SPA before `cargo build`. cargo-dist 0.34 has no
installer for `.deb`, `.AppImage` or `.dmg`, so `scripts/package.sh` builds those
from the already published archive, and the release workflow uploads them
(`.github/workflows/package-extra.yml`). `appimagetool` must be on `PATH` for the
AppImage; without an icon the script generates a placeholder one.

### Limitations

* **RPO only.** Other robots, `parkour` and `latent` policies are out of scope.
* **No training and no hand-written locomotion.** The simulator reproduces the
  upstream policy; if it falls, the policy fell.
* **No automatic get-up.** `getup` replays a motion clip; there is no recovery
  controller.
* **Joint limits abort the run.** The deploy stack's own `check_joint_limits`
  stops the engine when the policy drives a joint out of range, which is what
  the robot does too.
* **No `cmd_vel` watchdog.** The last command holds until another one arrives.
* **Odometry is ground truth by default**; `--odom-mode noisy` switches to the
  estimated path.
* **ROS coverage is eight topics.** No services, actions or `tf_static`.
* **One robot per process**, and one engine thread: the web UI, the desktop
  window and the ROS bridge all read the same snapshot stream.
* MuJoCo contacts and the servo model are approximations; passing here is not a
  safety certification.

### Development

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --features mujoco -- -D warnings
cargo test --workspace --features mujoco
cargo test --workspace --features mujoco,ros
cargo test -p robospace --test e2e
cargo test -p robospace-agent --test e2e
pnpm -C web test && pnpm -C web build
pnpm -C web test:e2e
```

The `e2e` suites spawn the compiled binaries: `serve` on an ephemeral port with
its HTTP and WebSocket API, `sim up` over a PTY and the TCP relay, `record` then
`replay`, `bench`, `doctor`, the agent's `--loopback`, and the desktop window,
which renders forty frames and writes a PNG (`ROBOSPACE_GUI_SCREENSHOT`). The
window test needs a display; headless machines run it under `xvfb-run -a` with
a software Vulkan driver, as CI does. `web/e2e` then drives Chromium with
Playwright against the real server and the built bundle. All of them need the
pinned bundle (`robospace assets fetch rpo`) and skip with a message when it is
absent; `ROBOSPACE_E2E_REQUIRED=1` makes a missing bundle fail instead, as CI
does.

---

## 中文

### 这是什么

`robospace` 是 RoboParty **RPO** 人形机器人的硬件在环仿真器：把机器人上跑的
同一批产物（固定版本的 URDF/MJCF、部署栈的 `robot.yaml`、策略 spec 与 ONNX
模型）放进 MuJoCo 里运行，并用三个前端驱动同一个引擎：

* `robospace gui` —— 原生窗口（egui + wgpu）；
* `robospace serve` —— 无界面引擎 + 网页 UI + HTTP/WebSocket 接口；
* `robospace sim up` —— 为外部部署栈提供模拟硬件（vcan、PTY、TCP 中继）。

它是**仿真器**，不是控制器：不手写行走控制器、不训练，机器人能走是因为上游策略
能走。

### 快速开始

```bash
cargo build --release --features gui,mujoco,policy

# 只需一次：下载固定版本的资产包（需要联网，见“许可”）
robospace assets fetch rpo

robospace gui                       # 桌面端
robospace serve --port 8770         # http://127.0.0.1:8770
robospace sim run --scenario walk-straight --duration 20
```

资产包按内容寻址存放在 `~/.cache/robospace/assets/rpo/<sha>`（可用
`ROBOSPACE_ASSETS_DIR` 改变根目录）。每个文件在使用前都按固定的 SHA-256 校验，
上游悄悄改过的策略会被拒绝，而不是产出一份没人能复现的数字。

### 架构

```
                       ┌──────────────── robospace（单个二进制）────────────────┐
   CLI（clap）────────▶│ gui · serve · sim run/up · bench · record · replay      │
                       │                    │                                    │
                       │        ┌───────────┴────────────┐                       │
                       │        ▼                        ▼                       │
                       │  SimHost 线程              网页 API（axum）             │
                       │  快照广播        ◀──────── /api/snapshot、/api/stream    │
                       │  命令通道        ◀──────── /api/command                  │
                       │        │                                                │
                       │        ▼                                                │
                       │  core::Engine ── MuJoCo 后端 ── RobotModel（URDF）        │
                       │     ├── policy：观测组装 → tract ONNX → 关节目标          │
                       │     ├── 兜底链（官方 ONNX → 站立控制器）                  │
                       │     ├── bus：CAN / PTY / TCP 中继 + 硬件模型              │
                       │     ├── 指标、里程计、录制                                │
                       │     └── ros：CDR 编解码 + zenoh 会话（可选）              │
                       └─────────────────────────────────────────────────────────┘
                                   │                        │
                            硬件接口（vcan/PTY/TCP）   ROS 2 zenoh 桥
                                                      （/odom、/cmd_vel 等）
```

四个 crate：`crates/core`（引擎、策略、总线、ROS 编解码）、`crates/server`
（HTTP/WebSocket + SPA）、`crates/app`（CLI、GUI、入口）、`crates/agent`
（跑在机器人上的中继代理）。

### 参数从哪来

没有任何参数是为了让演示好看而调的，全部来自固定版本的资产包或命令行：

| 数值 | 来源 |
|---|---|
| 连杆几何、惯量、网格 | `Roboparty/rpo_description` @ `9634c8b…`（URDF + MJCF），CERN-OHL-W-2.0 |
| 关节顺序、限位、PD 增益、总线 id | 资产包里的 `robot.yaml`，加载时解析 |
| 策略输入输出、缩放、抽帧 | 部署栈的 spec YAML（`configs/*.yaml`） |
| ONNX 权重 | `Roboparty/roboparty_inference` @ `49c7872…`，GPL-3.0 |
| 物理频率 | `sim.rate_hz`，默认 1000 Hz；策略按 `dt × 抽帧` 运行（官方 spec 为 50 Hz） |
| 指令裁剪 / 斜坡 | spec 中的 `clip_cmd`；`--cmd-ramp` 覆盖斜坡时间 |
| 未知量（电池电量、容量） | 填 `NaN` 或空数组，绝不编造测量值 |

### 命令

| 命令 | 作用 |
|---|---|
| `gui` | 桌面窗口（不写子命令时的默认值） |
| `serve` | 无界面引擎、网页 UI、REST + WebSocket 接口 |
| `sim run` | 跑完一个场景，可顺带录制 |
| `sim up` | 为外部部署栈模拟硬件：`--mode topic`、`vcan`、`pty`、`tcp` |
| `bench` | 跨速度 × 地形 × 种子的批量运行 |
| `record` / `replay` | 写读 `.rosrec` 记录 |
| `assets fetch/status/dir` | 管理固定版本资产包 |
| `doctor` / `boards` | 环境自检与板卡拓扑 |
| `robospace-agent` | 独立二进制：跑在机器人上的中继代理 |

场景：`stand`、`policy-stand`、`walk-straight`、`walk-turn`、`walk-omni`、
`walk-rough`、`walk-stairs`、`walk-cmd-step`、`getup`、`motion-track`、
`walk-can-drop`。

### 网页接口

| 方法 | 路径 | 用途 |
|---|---|---|
| GET | `/api/health` | 就绪状态、资产状态、策略来源 |
| GET | `/api/scene` | 连杆、关节与网格 URL |
| GET | `/api/terrain` | 当前地形预设的可绘制地面 |
| GET | `/api/config` | 解析后的 `robospace.yaml` |
| GET | `/api/snapshot` | 最新快照，供轮询客户端使用 |
| GET | `/api/assets/{sha}/{name}` | 固定版本的 STL / 高度场 |
| POST | `/api/command` | 速度、地形、策略、场景、故障 |
| GET | `/api/stream` | 30 Hz 快照流 |

回环地址上不校验身份，其他地址必须带 `--token`。

### 通过 zenoh 接 ROS 2

`ros` 特性（发布构建已编入，普通 `cargo build` 默认关闭）把 CDR 负载发到
`zenoh-bridge-ros2dds` 会映射成 DDS 话题的 key 表达式上，仿真器这边不需要装
ROS。自行构建时用 `--features gui,mujoco,policy,ros`。

| ROS 话题 | 类型 | 方向 |
|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | 发布 |
| `/imu/data` | `sensor_msgs/msg/Imu` | 发布 |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | 发布 |
| `/odom` | `nav_msgs/msg/Odometry` | 发布 |
| `/tf` | `tf2_msgs/msg/TFMessage` | 发布 |
| `/robospace/telemetry` | `std_msgs/msg/String`（快照 JSON） | 发布 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 订阅 |
| `/joint_commands` | `sensor_msgs/msg/JointState` | 订阅 |

桥把 `/odom` 映射成 zenoh key `odom`：去掉前导斜杠，只会再加桥自己配置的
namespace。`rmw_zenoh` 的 `rt/` 方案属于另一套传输，在这里匹配不到任何路由。

```bash
# 1. 桥的路由器（1.10.2 与本仓库客户端版本一致）。
#    ROS_DISTRO 必须给：不给时桥会按 iron 解析，humble 的发现信息会解析失败。
docker run -d --name zenoh --network host -e ROS_DISTRO=humble \
  eclipse/zenoh-bridge-ros2dds:1.10.2

# 2. ROS 2 工具，同一 host 网络
docker run -it --rm --network host --name ros ros:humble
  source /opt/ros/humble/setup.bash && ros2 topic echo /odom --once --no-daemon

# 3. 仿真器
robospace serve --ros --port 8770
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" -r 10
```

`--ros` 强制开启，`--no-ros` 强制关闭；都不给时由 `robospace.yaml` 的
`ros.enabled` 决定（默认 `true`，端点 `tcp/127.0.0.1:7447`）。桥没启动只会有
一条警告，不会让整个运行失败：任务每两秒重试一次。

桥只有在发现某个话题存在**带类型的** DDS 订阅者之后才会为它创建 DDS 发布者，
所以第一次 `ros2 topic echo /odom` 可能提示“does not appear to be published
yet”，直到有节点以已知类型订阅过它。反方向也有同样的发现延迟：只跑一两秒的
`ros2 topic pub` 可能在桥发现它之前就结束了。

### 兜底策略与许可

策略解析顺序：`--policy` 文件 → `--spec` 名字 → 配置里的 `policy.model` →
官方兜底 ONNX → 站立控制器。`--no-fallback` 把这条链变成硬失败；
`robospace.yaml` 里的 `policy.fallback.on_error` 对服务端起同样作用。

本仓库代码是 MIT，资产不是：

* `rpo_description`（URDF/MJCF/网格）是 **CERN-OHL-W-2.0**；
* ONNX 策略与动作片段是 **GPL-3.0**。

两者都不能 vendor 进这个仓库，因此首次使用时下载并按固定哈希校验。也就是说
**第一次运行需要联网**；执行过 `robospace assets fetch rpo` 之后即可完全离线。
资产包里带 `THIRD_PARTY_NOTICES.md` 记录来源，兜底 ONNX 作为独立作品使用，不会
链接进二进制。

### 打包

```bash
pnpm -C web build                                   # SPA 由 rust-embed 打包进二进制
cargo build --release --features gui,mujoco,policy,ros
scripts/package.sh                                  # Linux: .deb + .AppImage；macOS: .dmg
```

`cargo-dist`（配置见 `dist-workspace.toml`）产出 Linux/macOS/Windows 的发布压缩
包、`.msi` 以及 shell/powershell 安装脚本，它的发布工作流也会先构建 SPA 再
`cargo build`。cargo-dist 0.34 没有 `.deb`、`.AppImage`、`.dmg` 的安装器，所以由
`scripts/package.sh` 从已发布的压缩包里取出二进制来生成，发布工作流负责上传
（`.github/workflows/package-extra.yml`）。AppImage 需要 `appimagetool` 在
`PATH` 上；没有图标时脚本会生成一个占位图标。

### 局限

* **只支持 RPO**；其他机器人、`parkour` 与 `latent` 策略不在范围内。
* **不训练、不手写行走控制器**：仿真器复现上游策略，倒了就是策略倒了。
* **没有自动起身**：`getup` 回放动作片段，没有恢复控制器。
* **关节越界会中止运行**：部署栈自己的 `check_joint_limits` 在策略把关节推出
  范围时停下引擎，机器人上也是这样。
* **没有 `cmd_vel` 看门狗**：最后一条指令会一直保持到新指令到达。
* **里程计默认是真值**；`--odom-mode noisy` 切到估计路径。
* **ROS 只有八个话题**：没有服务、动作和 `tf_static`。
* **一个进程一台机器人**，一个引擎线程：网页、桌面窗口与 ROS 桥读的是同一份
  快照流。
* MuJoCo 的接触与舵机模型都是近似；在这里通过不代表安全认证。

### 开发

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --features mujoco -- -D warnings
cargo test --workspace --features mujoco
cargo test --workspace --features mujoco,ros
cargo test -p robospace --test e2e
cargo test -p robospace-agent --test e2e
pnpm -C web test && pnpm -C web build
pnpm -C web test:e2e
```

`e2e` 测试会启动编译好的二进制：在随机端口上跑 `serve` 并访问它的 HTTP 与
WebSocket 接口，用 PTY 和 TCP 中继跑 `sim up`，跑 `record` 后 `replay`，以及
`bench`、`doctor`、agent 的 `--loopback`，还有桌面窗口——它渲染 40 帧后写出
PNG（`ROBOSPACE_GUI_SCREENSHOT`）。窗口测试需要显示环境；无头机器用
`xvfb-run -a` 加软件 Vulkan 驱动运行，CI 就是这样做的。`web/e2e` 则用
Playwright 驱动 Chromium，访问真实的服务器和构建好的前端包。它们都需要已下载
的资产包（`robospace assets fetch rpo`），缺失时会打印说明并跳过；设置
`ROBOSPACE_E2E_REQUIRED=1` 会把跳过变成失败，CI 就是这样做的。
