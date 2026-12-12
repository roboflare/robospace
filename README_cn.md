<div align="center">
<a name="readme-top"></a>

# robospace

**RoboParty RPO 人形机器人的硬件在环仿真器**

把机器人上跑的同一批固定版本产物 —— URDF/MJCF、`robot.yaml`、<br/>
策略 spec 与 ONNX 权重 —— 放进 MuJoCo 运行，并由<br/>
三个前端驱动同一个引擎：原生 **egui/wgpu** 窗口、带<br/>
**HTTP/WebSocket 接口**的网页 UI，以及为外部部署栈提供的<br/>
**模拟硬件**。可选的 **ROS 2 over zenoh** 桥不需要在<br/>
仿真端安装 ROS。

[English](./README.md) · [简体中文](./README_cn.md) · [Releases](https://github.com/roboflare/robospace/releases)

[![][release-shield]][release-link] [![][language-shield]][language-link] [![][license-shield]][license-link] [![][lastcommit-shield]][lastcommit-link]
<br/>
</div>

<details>
<summary><kbd>目录</kbd></summary>

#### 目录

**上手**

- [✨ 功能](#-功能)
- [🏗️ 架构](#-架构)
- [📸 截图](#-截图)
- [🧩 模块](#-模块)
- [🚀 快速开始](#-快速开始)

**命令与接口**

- [🧰 命令行](#-命令行)
- [🌐 网页接口](#-网页接口)
- [🔌 通过 zenoh 接 ROS 2](#-通过-zenoh-接-ros-2)

**仿真内部**

- [🎯 场景](#-场景)
- [📐 参数与来源](#-参数与来源)
- [🔁 兜底策略与许可](#-兜底策略与许可)

**构建与验证**

- [🛳 打包与发布](#-打包与发布)
- [⚠️ 局限](#-局限)
- [🔨 开发](#-开发)

**项目**

- [📚 项目资源](#-项目资源)
- [📝 许可证](#-许可证)
- [🤝 工程约定](#-工程约定)

</details>

## ✨ 功能

`robospace` 复现部署流程，而不是捏一个好看的演示步态：每个参数都来自固定版本的资产包或命令行。

- 🧱 **一个引擎，三个前端** —— `robospace gui`、`robospace serve` 与 `robospace sim up` 驱动同一个核心；桌面窗口、网页 UI 与 ROS 桥读同一份快照流。
- 📌 **固定版本、逐文件校验的资产** —— URDF/MJCF、网格、`robot.yaml`、spec YAML、ONNX 权重与动作片段都从固定上游提交下载，使用前按 SHA-256 校验。
- 🧠 **跑上游策略，不手写步态** —— 观测按部署 spec 组装，推理经 tract-onnx 按 `dt × decimation` 执行，关节指令经过项目自己的裁剪与限位检查。
- 🚌 **模拟硬件** —— `sim up` 提供 topic 模式以及 `vcan`、`pty`、`tcp` 三种传输，让外部部署栈或独立的 `robospace-agent` 像面对真机一样与仿真器通信。
- 🌐 **网页 UI 与接口** —— axum 服务内嵌 Vue SPA，提供八个 REST/WebSocket 端点；快照默认以 30 Hz 广播。
- 🔌 **不装 ROS 也能接 ROS 2** —— CDR 负载发到 `zenoh-bridge-ros2dds` 映射成 DDS 话题的 key 表达式上；共八个话题，仿真端无需安装 ROS。
- 📊 **批量运行与录制** —— `bench` 按速度 × 地形 × 种子批量扫描并可用期望文件校验；`record`/`replay` 写入与回放 `.rosrec` 运行记录。
- 🛡️ **未知量如实呈现** —— 资产包没有提供的量（例如电量与电池容量）填 `NaN` 或空数组，绝不编造测量值。

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🏗️ 架构

单个 `robospace` 二进制承载所有入口。`crates/core` 拥有引擎、场景、策略、硬件总线与协议编解码，且不依赖 GUI 与异步运行时，因此同一份代码能交叉编译到机器人上的 RDK X5；网页服务与桌面外壳只是它上面的薄层。

### 技术栈

![robospace 架构图](./arch_cn.png)

图中展示了单一二进制入口、三个前端、`robospace-core` 及其 MuJoCo、策略、兜底、总线和 ROS 子系统，以及外围的硬件与 ROS 2 接口。

### 数据流

![robospace 数据流图](./dataflow_cn.png)

图中展示了命令从网页 / CLI / ROS 经裁剪 + 斜坡进入策略与总线 / 电机，以及每次引擎 tick 向前端和录制器分发一份快照；右侧虚线是回到策略的观测路径。

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 📸 截图

桌面外壳把实时仿真、策略状态、电源 / CAN 遥测和步态指标集中展示在一个窗口中：

![robospace 桌面端 —— 平地站立](screenshots/01_Desktop_stand.png)

<details>
<summary><kbd>全部 4 个桌面视图 · screenshots/</kbd></summary>

| # | 视图 | PNG |
| --- | --- | --- |
| 01 | 平地站立 | [PNG](screenshots/01_Desktop_stand.png) |
| 02 | 使用官方兜底策略直行 | [PNG](screenshots/02_Desktop_walk_straight.png) |
| 03 | 带速度指令的转向 | [PNG](screenshots/03_Desktop_walk_turn.png) |
| 04 | 楼梯地形站立 | [PNG](screenshots/04_Desktop_stairs.png) |

</details>

所有截图位于 [`screenshots/`](screenshots/)，由 `robospace gui` 原生回读生成，尺寸为 1360×860。行走视图使用 MuJoCo 后端，需先执行 `cargo build -p robospace --features mujoco`：

```bash
# 站立 / 楼梯（kinematic）
xvfb-run -a env ROBOSPACE_GUI_SCREENSHOT=screenshots/01_Desktop_stand.png \
  RUST_LOG=error ./target/debug/robospace gui \
  --scenario stand --backend kinematic --no-ros --seed 1

# 直行 / 转向（MuJoCo，使用物理 base 姿态）
xvfb-run -a env ROBOSPACE_GUI_SCREENSHOT=screenshots/02_Desktop_walk_straight.png \
  RUST_LOG=error ./target/debug/robospace gui \
  --scenario walk-straight --backend mujoco --no-ros --seed 1
```

其他视图替换 `--scenario` / `--terrain` 即可；需要时可用 `ROBOSPACE_GUI_DRIVE_VX=<m/s>` 预置速度指令。

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🧩 模块

| 模块 | 说明 |
|------|------|
| **robospace-core** | 引擎、场景、策略运行与兜底、总线/设备、配置、指标、录制与 ROS CDR 编解码；不依赖 GUI 与异步运行时。 |
| **robospace-server** | axum HTTP/WebSocket 服务、令牌鉴权与内嵌的 Vue SPA（`rust-embed`）。 |
| **robospace** | `crates/app` 二进制：clap CLI、egui/wgpu 桌面窗口与所有入口。 |
| **robospace-agent** | 独立二进制：跑在机器人上的中继代理，把真实 RDK X5 的 CAN/IMU 栈接到仿真器（`--loopback` 供本地测试）。 |
| **web** | Vue 3 + TypeScript + Three.js SPA；构建时嵌入二进制。 |
| **bench** | `bench --expectations` 使用的基准期望配置。 |

> **构建边界：** 普通 `cargo build` 不启用 `mujoco` 与 `ros` 特性；发布构建与 CI 会启用。`policy` 是 core 的默认特性；`robospace-agent` 构建 core 时关闭默认特性。

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🚀 快速开始

```bash
cargo build --release --features gui,mujoco,policy

# 只需一次：下载固定版本的资产包（需要联网，见“兜底策略与许可”）
robospace assets fetch rpo

robospace gui  # 桌面窗口
robospace serve --port 8770  # http://127.0.0.1:8770
robospace sim run --scenario walk-straight --duration 20
```

Linux 上资产包缓存在 `~/.cache/robospace/assets/rpo/55551badd6a9`（目录名是这批固定版本文件的稳定标识；`ROBOSPACE_ASSETS_DIR` 可改变根目录）。每个文件在使用前都按固定的 SHA-256 校验，上游悄悄改过的策略会被拒绝，而不是产出一份没人能复现的数字。下载完成后即可完全离线运行。

如果二进制不在 `PATH` 中，可在上面的命令前加 `cargo run --release -p robospace --`。

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🧰 命令行

全局参数：`--config <PATH>` 选择 `robospace.yaml`（否则按顺序查找 `robospace.yaml` 与 `config/robospace.yaml`），`--json` 把输出切换为 JSON。

| 命令 | 作用 |
|------|------|
| `gui` | 桌面窗口，不写子命令时的默认值；接受 `serve` 的仿真选项，但没有网页监听参数。 |
| `serve` | 无界面引擎、内嵌网页 UI、REST + WebSocket 接口；`--host`、`--port`（8770）、`--token`、`--web-dir`、`--publish-hz`（30）。 |
| `sim run` | 跑完一个场景；`--scenario`、`--policy`、`--spec`、`--duration`、`--terrain`、`--cmd-vel`、`--seed`、`--no-fallback` 及物理/执行器覆盖参数。 |
| `sim up` | 为外部部署栈模拟硬件：`--mode topic\|vcan\|pty\|tcp`、`--bind`（127.0.0.1:8771）、`--can`、`--bitrate`。 |
| `bench` | 按速度 × 地形 × 种子扫描；`--expectations` 用期望配置校验结果，`--out`/`--csv` 写出报告。 |
| `record <path>` / `replay <path>` | 写入与回放 `.rosrec`；`replay --trace` 还会打印逐步轨迹。 |
| `assets fetch/status/dir` | 下载、检查或定位资产包；`fetch` 支持 `--models default\|all\|none`、`--motions` 与 `--force`。 |
| `doctor [--strict]` / `boards` | 环境自检与板卡拓扑。 |
| `robospace-agent` | 独立二进制：跑在机器人上的中继代理，支持 `--host`、`--can`、`--imu`、`--baud`、`--loopback`。 |

`--ros` 强制为 `gui` 和 `serve` 打开桥，`--no-ros` 强制关闭；两者都不给时由 `robospace.yaml` 的 `ros.enabled` 决定。

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🌐 网页接口

| 方法 | 路径 | 用途 |
|------|------|------|
| GET | `/api/health` | 就绪状态、资产状态、策略来源 |
| GET | `/api/scene` | 连杆、关节与网格 URL |
| GET | `/api/terrain` | 当前地形预设的可绘制地面 |
| GET | `/api/config` | 解析后的 `robospace.yaml` |
| GET | `/api/snapshot` | 最新快照，供轮询客户端使用 |
| GET | `/api/assets/{sha}/{name}` | 固定版本的 STL / 高度场（会再次校验哈希） |
| POST | `/api/command` | 速度、地形、策略、场景、故障 |
| GET | `/api/stream` | WebSocket 快照流（30 Hz） |

回环地址上不校验身份，其他地址必须带 `--token`：REST 用 `Authorization: Bearer <token>`，WebSocket 用 `?token=`（浏览器无法设置握手头）。静态文件与 SPA 是公开的。

```bash
robospace serve --host 0.0.0.0 --port 8770 --token "$ROBOSPACE_TOKEN"
curl -H "Authorization: Bearer $ROBOSPACE_TOKEN" http://127.0.0.1:8770/api/health
```

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🔌 通过 zenoh 接 ROS 2

`ros` 特性（发布构建已编入，普通 `cargo build` 默认关闭）把 CDR 负载发到 `zenoh-bridge-ros2dds` 会映射成 DDS 话题的 key 表达式上，仿真器这边不需要装 ROS。自行构建时用 `--features gui,mujoco,policy,ros`。

| ROS 话题 | 类型 | 方向 |
|----------|------|------|
| `/joint_states` | `sensor_msgs/msg/JointState` | 发布 |
| `/imu/data` | `sensor_msgs/msg/Imu` | 发布 |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | 发布 |
| `/odom` | `nav_msgs/msg/Odometry` | 发布 |
| `/tf` | `tf2_msgs/msg/TFMessage` | 发布 |
| `/robospace/telemetry` | `std_msgs/msg/String`（快照 JSON） | 发布 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 订阅 |
| `/joint_commands` | `sensor_msgs/msg/JointState` | 订阅 |

```bash
# 1. 桥的路由器（1.10.2 与本仓库客户端版本一致）。
#    ROS_DISTRO 必须给：不给时桥会按 iron 解析，从而错误解析
#    humble 的发现信息。
docker run -d --name zenoh --network host -e ROS_DISTRO=humble \
  eclipse/zenoh-bridge-ros2dds:1.10.2

# 2. ROS 2 工具，同一 host 网络
docker run -it --rm --network host --name ros ros:humble
  source /opt/ros/humble/setup.bash && ros2 topic echo /odom --once --no-daemon

# 3. 仿真器
robospace serve --ros --port 8770
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" -r 10
```

桥把 `/odom` 映射成 zenoh key `odom`：去掉前导斜杠，只会再加桥自己配置的 namespace。`rmw_zenoh` 的 `rt/` 方案属于另一套传输，在这里匹配不到任何路由。`--ros` / `--no-ros` 都不给时由 `robospace.yaml` 的 `ros.enabled` 决定（默认 `true`，端点 `tcp/127.0.0.1:7447`）。桥没启动只会有一条警告，不会让整个运行失败：任务每两秒重试一次。

桥只有在发现某个话题存在**带类型的** DDS 订阅者之后才会为它创建 DDS 发布者，所以第一次 `ros2 topic echo /odom` 可能提示“does not appear to be published yet”，直到有节点以已知类型订阅过它。反方向也有同样的发现延迟：只跑一两秒的 `ros2 topic pub` 可能在桥发现它之前就结束了。

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🎯 场景

场景以它们复现的部署流程命名。后续阶段才负责的场景会被明确拒绝并指出阶段，而不是悄悄跑一个看起来差不多的东西。名字不区分大小写， `_` 等价于 `-`。

```text
stand · stand-balance · policy-stand · walk-straight · walk-turn · walk-omni
walk-rough · walk-stairs · walk-cmd-step · getup · motion-track · walk-can-drop
```

每个行走场景都自带默认指令与地形，所以 `sim run --scenario walk-turn` 会做符合预期的事；`--cmd-vel` 与 `--terrain` 可以覆盖。`bench` 使用其中的行走子集。

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 📐 参数与来源

没有任何参数是为了让演示好看而调的，全部来自固定版本的资产包或命令行：

| 数值 | 来源 |
|------|------|
| 连杆几何、惯量、网格 | `Roboparty/rpo_description` @ `9634c8b…`（URDF + MJCF），CERN-OHL-W-2.0 |
| 关节顺序、限位、PD 增益、总线 id | 资产包里的 `robot.yaml`，加载时解析 |
| 策略输入输出、缩放、抽帧 | 部署栈的 spec YAML（`configs/*.yaml`） |
| ONNX 权重 | `Roboparty/roboparty_inference` @ `49c7872…`，GPL-3.0 |
| 物理频率 | `sim.rate_hz`，默认 1000 Hz；控制为 `rate_hz / 4`，策略为 `dt × decimation`（官方策略 50 Hz） |
| 指令裁剪 / 斜坡 | spec 中的 `clip_cmd`；`--cmd-ramp` 覆盖斜坡时间 |
| 未知量（电池电量、容量） | 填 `NaN` 或空数组，绝不编造测量值 |

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🔁 兜底策略与许可

策略解析顺序：`--policy` 文件 → `--spec` 名字 → 配置里的 `policy.model` → 官方兜底 ONNX → 站立控制器。`--no-fallback` 把这条链变成硬失败；`robospace.yaml` 里的 `policy.fallback.on_error` 对服务端起同样作用（默认 `stand`，复现实验用 `fail`）。

本仓库代码是 MIT，资产不是：

- `rpo_description`（URDF/MJCF/网格）是 **CERN-OHL-W-2.0**；
- ONNX 策略与动作片段是 **GPL-3.0**。

两者都不能 vendor 进这个仓库，因此首次使用时下载并按固定哈希校验。也就是说 **第一次运行需要联网**；执行过 `robospace assets fetch rpo` 之后即可完全离线。资产包里带 `THIRD_PARTY_NOTICES.md` 记录来源，兜底 ONNX 作为独立作品使用，不会链接进二进制。

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🛳 打包与发布

```bash
pnpm -C web build  # SPA 由 rust-embed 打包进二进制
cargo build --release --features gui,mujoco,policy,ros
scripts/package.sh  # Linux: .deb + .AppImage；macOS: .dmg
```

`cargo-dist`（配置见 [`dist-workspace.toml`](./dist-workspace.toml)）产出 Linux/macOS/Windows 的发布压缩包、`.msi` 以及 shell/powershell 安装脚本，它的发布工作流也会先构建 SPA 再 `cargo build`。cargo-dist 0.34 没有 `.deb`、`.AppImage`、`.dmg` 的安装器，所以由 `scripts/package.sh` 从已发布的压缩包里生成，发布工作流负责上传（`.github/workflows/package-extra.yml`）。AppImage 需要 `PATH` 上有 `appimagetool`；没有图标时脚本会生成占位图标。镜像工作流还会把 `roboflare/robospace` 推到 DockerHub、GHCR 与 Quay。

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## ⚠️ 局限

- **只支持 RPO**；其他机器人、`parkour` 与 `latent` 策略不在范围内。
- **不训练、不手写行走控制器**：仿真器复现上游策略，倒了就是策略倒了。
- **没有自动起身**：`getup` 回放动作片段，没有恢复控制器。
- **关节越界会中止运行**：部署栈自己的 `check_joint_limits` 在策略把关节推出范围时停下引擎，机器人上也是这样。
- **没有 `cmd_vel` 看门狗**：最后一条指令会一直保持到新指令到达。
- **里程计默认是真值**；`--odom-mode noisy` 切到估计路径。
- **ROS 只有八个话题**：没有服务、动作和 `tf_static`。
- **一个进程一台机器人**，一个引擎线程：网页、桌面窗口与 ROS 桥读的是同一份快照流。
- MuJoCo 的接触与舵机模型都是近似；在这里通过不代表安全认证。

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🔨 开发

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

`e2e` 测试会启动编译好的二进制：在随机端口上跑 `serve` 并访问它的 HTTP 与 WebSocket 接口，用 PTY 和 TCP 中继跑 `sim up`，跑 `record` 后 `replay`，以及 `bench`、`doctor`、agent 的 `--loopback`，还有桌面窗口——它渲染 40 帧后写出 PNG（`ROBOSPACE_GUI_SCREENSHOT`）。窗口测试需要显示环境；无头机器用 `xvfb-run -a` 加软件 Vulkan 驱动运行，CI 就是这样做的。`web/e2e` 则用 Playwright 驱动 Chromium，访问真实的服务器和构建好的前端包。它们都需要已下载的资产包（`robospace assets fetch rpo`），缺失时会打印说明并跳过；设置 `ROBOSPACE_E2E_REQUIRED=1` 会把跳过变成失败，CI 就是这样做的。

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 📚 项目资源

| 资源 | 内容 |
|------|------|
| [`Cargo.toml`](./Cargo.toml) | workspace 成员、特性与 lint（`unsafe_code = "forbid"`） |
| [`crates/app/src/main.rs`](./crates/app/src/main.rs) | CLI 定义与所有入口 |
| [`crates/core/src/assets/manifest.rs`](./crates/core/src/assets/manifest.rs) | 固定上游提交、bundle id 与逐文件 SHA-256 |
| [`crates/server/src/routes.rs`](./crates/server/src/routes.rs) | HTTP/WebSocket 路由表与令牌校验 |
| [`crates/core/src/ros/contract.rs`](./crates/core/src/ros/contract.rs) | ROS 话题契约与 zenoh key 映射 |
| [`dist-workspace.toml`](./dist-workspace.toml)、[`scripts/package.sh`](./scripts/package.sh) | 发布压缩包、安装脚本与额外安装包 |
| [`.github/workflows/ci.yml`](./.github/workflows/ci.yml) | 跨平台 CI、e2e、覆盖率与 SPA 检查 |

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 📝 许可证

MIT，见 [LICENSE](./LICENSE)。资产许可见[兜底策略与许可](#-兜底策略与许可)。

<div align="right">

[![][back-to-top]](#readme-top)

</div>

## 🤝 工程约定

本仓库遵循 Harness Engineering：仓库本身即 Agent 的上下文，治理它的文档与代码一同版本化。

- [`AGENTS.md`](./AGENTS.md)：Agent 工程上下文入口与目录索引
- [`requirements.md`](./requirements.md)：需求规格（功能边界 / 异常 / 验收，人审后编码）
- [`task.md`](./task.md)：实施清单

<div align="right">

[![][back-to-top]](#readme-top)

</div>

---

<div align="center">

Copyright © 2026 [roboflare][org]。<br/>
本项目采用 [MIT](./LICENSE) 许可证。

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
