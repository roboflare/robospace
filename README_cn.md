<div align="center">
<a name="readme-top"></a>

# robospace

**RoboParty ROBOTO ORIGIN 的电路仿真与 MuJoCo 运动仿真。**

主机进程跑 ngspice 网表和 MuJoCo 植物模型。运动程序跑在仿真 RDK X5 里：QEMU `virt` 上的 Ubuntu 22.04，带 CAN0–CAN3、HIPNUC 串口和虚拟 Xbox 手柄。CAN 为总线协议标准缩写，全称 Controller Area Network。主机不链接 ROS，也不跑 ONNX。它们留在客人机里，真板上也在那里运行。

[English](./README.md) · **简体中文**

[![][release-shield]][release-link] [![][ci-shield]][ci-link] [![][language-shield]][language-link] [![][license-shield]][license-link] [![][lastcommit-shield]][lastcommit-link]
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

**命令行与部署**

- [🧰 命令行](#-命令行)
- [🔌 扩展电路](#-扩展电路)
- [🛳 部署](#-部署)
- [🐳 Docker](#-docker)
- [🔨 开发](#-开发)
- [✅ CI](#-ci)

**运行时**

- [🧠 CAN 与关节接管](#-can-与关节接管)
- [🐋 客人机](#-客人机)
- [🌐 HTTP API](#-http-api)
- [🛡️ 限制](#-限制)

**信任与治理**

- [📚 文档](#-文档)
- [📝 许可证](#-许可证)
- [🤝 工程约定](#-工程约定)

</details>

## ✨ 功能

`robospace` 让每个操作者走同一套联合仿真形态——展开网表、推进植物模型、再读轨电压和关节——而 YAML 决定场景里有哪些板、馈电和电机：

- 🔌 **默认电气网表** — D-Robotics RDK X5 和 ROBOTO ORIGIN 三合一板同时展示。48 V 电池进三合一板，背面开关闭合，Type-C 5 V 进 RDK X5，USB2CAN 进 RDK 的一个 USB 3 口。这个网表里没有理想 5 V 源。
- 🤖 **ROBOTO ORIGIN 运动** — 固定基座，23 个铰链来自 `rpo_description` 的 `mjcf/rpo.xml`，commit `9634c8b357255fac0e9f9ba5f0486ccb04cc7019`。
- 🧠 **板端 CAN 到达前由 PD 保持** — 电机上电默认失能。关节使能且客人机发来达妙 MIT 帧之前，PD 保持默认姿态。打开后膝关节停在该姿态附近。失能后该关节回到保持。
- 🚌 **四路 CAN** — CAN0 左腿，CAN1 右腿加腰，CAN2 左臂，CAN3 右臂。[`configs/robots/roboto_origin.yaml`](configs/robots/roboto_origin.yaml) 列出每台电机的 CAN ID，Master ID = CAN ID + 16。命令按总线和 CAN ID 匹配。反馈回到该电机所在总线，帧 ID 为 Master ID。
- 📊 **实时面板** — 仿真运行时，电路二维视图的电源接插件旁显示该口所在轨的电压。RDK X5 的 `USB3 2` 旁标出 IMU 连接状态。运动面板列出每台电机的总线、CAN ID、Master ID，以及实时位置、速度、力矩、所有者（`hold` 或 `board`），绕组绑定时还有绕组电流。运动面板还显示仿真 IMU 读数、手柄是否连接、来源和官方按键说明。ROBOTO ORIGIN 二维/三维标出 IMU。ROBOTO ORIGIN 三维视图在每台电机上显示状态指示灯：失能红灯、使能绿灯、故障红灯闪烁。
- 🖥️ **网页与桌面** — `web/` 里是 Vue 3 + Three.js，由 axum 托管。桌面应用是包住同一套界面的 Tauri 窗口，绑在 `127.0.0.1`。页面打开时是英文；语言菜单可在 English 和中文之间切换，选择记在浏览器里。
- 🐋 **仿真 RDK X5** — QEMU `virt` 上的 Ubuntu 22.04，带 CAN0–CAN3、`/dev/ttyUSB0` 和虚拟 Xbox 手柄。安装 `roboparty_deploy`、ROS 2 Humble 和策略权重的步骤与真 RDK X5 相同。运行 `./tools/start_robot.sh` 之后，操作者电脑上的 XInput 手柄按官方按键操作机器人。
- 🎮 **手柄** — 页面读取 Gamepad API，把帧发到 `/api/joy`。本机 Linux 若有 `/dev/input/js*` 且页面未在上报，主机直接读。客人机中继创建 `Microsoft X-Box 360 pad`，Humble 的 `joy_node` 走标准映射。USB 手柄不透传进 QEMU。
- 📦 **下载的资产** — 网格、PCB STEP 和 Ubuntu 镜像不进 git。`assets fetch` 和 `board fetch` 把它们拉进缓存。设置了 `HTTPS_PROXY` 或 `HTTP_PROXY` 时，这些下载会走代理。回环地址不经过代理。
- 🐳 **Compose 镜像** — `roboflare/robospace` 托管同一套界面，跑 ngspice 与 MuJoCo，并可启动 QEMU 客人机。网格、STEP 和 Ubuntu 镜像留在缓存卷。
- ✅ **CI** — GitHub Actions 跑格式检查、lint、串行单测、行覆盖率 100% 门槛、Vue 构建、Playwright e2e，以及 Linux 上的桌面编译。

> **主机边界：** 主机进程不链接 ROS，也不跑 ONNX。它们留在客人机里。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🏗️ 架构

三个前端共用一个引擎：`robospace` 命令行、Vue 网页和 `robospace-desktop`。`serve` 与桌面壳打开 axum；`run`、`doctor` 和 `board` 直接调用 `robospace-core`。引擎展开 YAML，推进 ngspice 与 MuJoCo，桥接 CAN、IMU 与手柄，并规划 QEMU 客人机。

### 技术栈

![robospace 架构](./arch_cn.png)

图中是命令行、网页和桌面，下面是 axum 与 `robospace-core`。引擎驱动 ngspice（`crates/spice`）、MuJoCo 植物模型、CAN/IMU/手柄桥和 QEMU 客人机。默认系统是 48 V 电池、三合一板、Type-C 5 V 进 RDK X5、USB2CAN、ROBOTO ORIGIN，以及板端 CAN 到达前的 PD 保持。引擎时钟 500 Hz，控制 250 Hz，快照约 30 Hz。钉住的 MJCF 步长是 0.005 s。ROS 2 与 ONNX 留在客人机。客人机还能看到 `/dev/input/js0` 上的虚拟 Xbox 手柄。

### 数据流

一次运行从系统 YAML 开始，展开 SPICE 网表和 CAN 映射，再推进引擎。保持 PD 拥有每个关节，直到该电机使能且达妙 MIT 帧到达。快照分发给网页/桌面界面和命令行 `run`。

![robospace 数据流](./dataflow_cn.png)

YAML 列出板卡、48 V 馈电、电源与数据连线，以及 23 台电机的 CAN ID 与 Master ID。展开网表检查电源规则，生成 SPICE 网表和场景接插件，并要求两块板的 CAN 映射必须一致。引擎以默认姿态打开，所有者为 `hold`。QEMU 客人机看到 Ubuntu、CAN0–CAN3、`/dev/ttyUSB0` 和虚拟 Xbox 手柄；ROS 2、ONNX、`joy_node` 与推理留在这里。手柄帧来自页面 Gamepad API 或本机 `/dev/input/js*`，进入主机 TCP 8774 手柄桥，再送到客人机手柄。CAN 桥在电机使能后按 `(channel, can_id)` 匹配达妙 MIT 帧，并把所有者设为 `board`。三维视图按达妙 ERR 半字节显示每台电机的指示灯。引擎 tick 以 500 Hz 引擎时钟施加保持或 MIT 力矩，读取 ngspice 轨电压，按 Master ID 回传反馈，按 500 Hz 从植物模型 IMU 发出 HIPNUC HI91，并下发当前手柄帧。IMU 的 USB 记在 RDK `usb3_2`。可选 D435i 的 USB 记在 RDK `usb3_3`。主机按官方躯干相机位姿射线出 480×270 Z16 深度。快照携带关节、轨电压、连线电流、客人机阶段、串口尾部、SSH、手柄状态、IMU 状态和相机状态，`/api/stream` 约 30 Hz 推送。`GET /api/depth` 返回最新深度帧。网页/桌面显示电路视图、电机表、串口控制台和手柄状态。命令行 `run` 在指定时长后输出 JSON 摘要。CAN0 左腿，CAN1 右腿加腰，CAN2 左臂，CAN3 右臂。Master ID = CAN ID + 16。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 📸 截图

网页把实时电路、ROBOTO ORIGIN、电机状态和 Ubuntu 控制台放在同一页：

![robospace 网页 —— 默认总览](screenshots/01_Web_overview.png)

<details>
<summary><kbd>全部 5 个网页视图 · screenshots/</kbd></summary>

| # | 视图 | PNG |
| --- | --- | --- |
| 01 | 默认总览：电路 2D、运动 3D、客人机控制台 | [PNG](screenshots/01_Web_overview.png) |
| 02 | 电路 3D，官方 PCB 模型 | [PNG](screenshots/02_Web_circuit_3d.png) |
| 03 | 运动 2D | [PNG](screenshots/03_Web_motion_2d.png) |
| 04 | 中文界面 | [PNG](screenshots/04_Web_zh.png) |
| 05 | 背面开关断开：5 V 和 XT30 为 0 V | [PNG](screenshots/05_Web_switch_open.png) |

</details>

所有截图位于 [`screenshots/`](screenshots/)，是 `robospace serve` 的 1440×900 Chromium 截图。视图 01–04 在执行 `assets fetch roboto-origin` 和 `assets fetch boards` 之后使用默认网表。视图 05 使用 [`configs/examples/tri_one_switch_open.yaml`](configs/examples/tri_one_switch_open.yaml)。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🧩 模块

| 模块 | 说明 |
|---|---|
| **`configs/default.yaml`** | RDK X5 与三合一板一起展示，运动指向 ROBOTO ORIGIN。 |
| **`configs/examples/rdk_x5_tri_one.yaml`** | 电池、三合一板、RDK X5 的电源和 USB-CAN 互连。 |
| **`configs/boards/`** | 板卡 YAML 模块。 |
| **`configs/robots/roboto_origin.yaml`** | 模型指针、PD 保持、CAN/IMU/手柄端口、IMU 接到 RDK `usb3_2`、D435i 接到 RDK `usb3_3`、每台电机的 CAN ID 与 Master ID。 |
| **`configs/robots/roboto_origin_visual.yaml`** | 躯干上的头壳、V2.0 头部 STEP 和官方 D435i 安装位。钉住的 `rpo.xml` 保持不变。 |
| **`configs/guest/`** | 客人机里的 CAN、串口中继、虚拟 Xbox 手柄与深度中继。 |
| **`crates/spice`** | libngspice。唯一允许 `unsafe` 的 crate。 |
| **`crates/core`** | YAML、网表、MuJoCo/运动学、CAN、手柄、QEMU 计划。 |
| **`crates/server`** | axum HTTP、WebSocket 快照流和静态网页。 |
| **`crates/app`** | `robospace` 二进制。 |
| **`crates/desktop`** | Tauri 桌面壳，`robospace-desktop`。窗口打开本机 axum。 |
| **`web/`** | Vue 3 + Three.js 电路与运动视图。 |
| **`Dockerfile` / `docker-compose.yml`** | 多阶段镜像，用于 `serve`、ngspice、MuJoCo 和 QEMU 客人机。缓存卷保存网格、STEP 和 Ubuntu 镜像。 |
| **`.github/workflows/ci.yml`** | 格式、lint、串行测试、行覆盖率 100%、网页构建、Playwright e2e、桌面编译。 |
| **`.github/workflows/release.yml`** | CLI 归档、桌面安装包，以及 DockerHub、GHCR 和 Quay 上的 linux/amd64 镜像。 |

> **所有权边界：** 电机使能且板端 MIT 命令到达后，内置 PD 不再抢该关节。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🚀 快速开始

```bash
# 1. 主机软件包
sudo apt install libngspice0 qemu-system-arm qemu-utils qemu-efi-aarch64 cloud-image-utils openssh-client

# 2. 构建
cargo build --release

# 3. 检查主机、打印网表、推进一次
./target/release/robospace doctor
./target/release/robospace elaborate
./target/release/robospace run --duration 2

# 4. 构建一次网页，再启动服务
npm --prefix web install
npm --prefix web run build
./target/release/robospace serve --port 8770

# 5. 拉取网格、PCB 模型和客人机镜像
./target/release/robospace assets fetch roboto-origin
./target/release/robospace assets fetch boards
./target/release/robospace board fetch
./target/release/robospace board up

# 或者用 compose 镜像托管
docker compose up --build
```

> 没有 libngspice 时网表仍能展开，植物模型仍能走；电压是空的，`doctor` 会说明。没有 QEMU 时，往 CAN 桥注入帧也能驱动关节。WSL2 常常没有 `vcan`；客人机中继走 TCP，程序打开的仍是 CAN0 接口 `can0`。
>
> 开发时 `npm --prefix web run dev` 把 `/api` 代理到 8770。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🧰 命令行

`robospace` 二进制负责展开网表、推进植物模型、托管界面，并管理资产与客人机。`--config` 选择系统 YAML；默认是 [`configs/default.yaml`](configs/default.yaml)。

```bash
# 检查与推进
robospace doctor
robospace elaborate
robospace run --duration 2

# 托管网页（默认回环）
robospace serve --port 8770
robospace serve --host 127.0.0.1 --port 8770

# 资产（不入库）
robospace assets fetch roboto-origin
robospace assets fetch boards

# 仿真 RDK X5
robospace board fetch
robospace board up
robospace board exec -- ./tools/start_robot.sh rpo default

# 包住同一套界面的桌面窗口
cargo run -p robospace-desktop
```

> `board exec` 通过 SSH 进客人机。客人机内核走到串口登录提示后，页面以 `ubuntu` 登录，电路面板里的控制台是 Ubuntu TTY。点一下该区域即可打字，Ctrl+V 或 Ctrl+Shift+V 粘贴，选中后 Ctrl+Shift+C 复制，并可运行 `ls`、`cd`、Tab 补全、方向键历史和 Ctrl+C 等常规命令。页面把客人机串口 TTY 设成控制台的行列数，因此 `vi` 这类全屏编辑器会在可见区域里画出文件。也可以在这个 shell 里启动运动程序。
>
> 命令行的 `serve --host` 留在回环。容器镜像传入 `0.0.0.0`。CAN、IMU、手柄和深度桥留在 `--bridge-host`，默认 `127.0.0.1`。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🔌 扩展电路

板卡是 YAML 模块。系统文件列出模块、理想馈电和连线。默认系统和 [`configs/examples/rdk_x5_tri_one.yaml`](configs/examples/rdk_x5_tri_one.yaml) 的接法是：

- 48 V 电池接到 `tri_one.xt60_in`
- `tri_one.usbc_5v` 接到 `rdk_x5.usbc_power`（理想 5 V 馈电去掉）
- 三合一板背面开关用一条闭合连线接通，5 V 和 XT30 才有输出
- `tri_one.usbc_can` 接到 `rdk_x5.usb3_1`，于是 CAN0–CAN3 从这块板引出。三合一板的 `can` 与 RDK X5 的 `guest.can` 都关联全部电机，两份映射必须一致。

同一个电源输入不能既被理想源喂、又被连线驱动。已有调压器或电源输入的轨，不能再在对应 `power_out` 上加理想源。电源连线必须是 `power_out` 到 `power_in`，电压要相容。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🛳 部署

同一套界面由 `robospace serve`、Tauri 桌面窗口和 compose 镜像 `roboflare/robospace` 提供。网格、PCB STEP 和 Ubuntu 镜像留在 `~/.cache/robospace`。

### 1. 主机软件包

```bash
sudo apt install libngspice0 qemu-system-arm qemu-utils qemu-efi-aarch64 cloud-image-utils openssh-client
```

### 2. 网页

网页在 `web/`。打开时是英文。页头左侧是 RoboFlare 标志和 RoboSpace，语言菜单可在 English 和中文之间切换，选择记在浏览器里。页头一个按钮切换客人机启动和关闭。暂停会停住电路时间、运动和客人机；继续从暂停处接着跑。构建一次后由 `serve` 托管：

```bash
npm --prefix web install
npm --prefix web run build
./target/release/robospace serve --port 8770
```

### 3. 桌面

桌面应用是包住同一套界面的 Tauri 窗口。它在 `127.0.0.1` 上启动服务再打开页面：

```bash
cargo run -p robospace-desktop
```

安装包是 Ubuntu `.deb`。在 Ubuntu 上打包：

```bash
cargo install tauri-cli --version "^2" --locked
cargo tauri build --config crates/desktop/tauri.conf.json
```

Ubuntu 需要 `libwebkit2gtk-4.1-dev`、`libgtk-3-dev` 和 `patchelf`。

### 4. 容器

见 [Docker](#-docker)。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🐳 Docker

镜像构建 Vue 界面和 `robospace`，运行时可以托管页面、跑 ngspice 网表、推进 MuJoCo，并启动 QEMU aarch64 Ubuntu 客人机。网格、PCB STEP 和 Ubuntu 云镜像留在名为 `robospace-cache` 的卷上，挂到容器内的 `/home/robospace/.cache/robospace`。容器听 `0.0.0.0:8770`。compose 默认把该端口和客人机 SSH `2222` 发布在宿主机回环。

两种等价构建共用镜像名 `roboflare/robospace`。构建参数可以来自 shell，也可以来自本地 `.env`：

```bash
# 镜像构建可选镜像源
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

| 构建参数 | 默认值 | 作用 |
|---|---|---|
| `BUILD_PROXY` | 空 | 构建期间 apt、cargo、git 和 npm 使用的 HTTP(S) 代理。宿主机回环上的代理需要 `docker build --network=host`。Compose 5.7+ 可为这条路径设置 `BUILD_NETWORK=host`。 |
| `CARGO_MIRROR` | 空 | crates.io 稀疏索引镜像。为空时走 `index.crates.io`。 |
| `APT_MIRROR` | `mirrors.aliyun.com` | apt 归档主机。 |
| `NPM_REGISTRY` | `https://registry.npmmirror.com` | 网页构建使用的 npm registry。为空时走 `registry.npmjs.org`。 |

然后打开 `http://127.0.0.1:8770`。可用 `ROBOSPACE_BIND_HOST`、`ROBOSPACE_PORT` 和 `ROBOSPACE_SSH_PORT` 改绑定。容器内下载资产时，若设置了 `ROBOSPACE_HTTP_PROXY` / `ROBOSPACE_HTTPS_PROXY` 会走代理。compose 不把宿主机 shell 的 `HTTP_PROXY` 送进容器，因为回环代理地址在容器里会指向容器自己。

```bash
docker compose exec robospace robospace assets fetch roboto-origin
docker compose exec robospace robospace assets fetch boards
docker compose exec robospace robospace board fetch
```

镜像缓存就绪后，页面可以启动客人机。宿主机 SSH 进客人机走已发布的 `2222` 端口；容器内的 `board exec` 访问 `127.0.0.1:2222`。镜像健康检查是 `GET /api/health`。compose 不把 `/dev/kvm` 传入容器，因此客人机走 TCG，除非另行加上该设备。

已发布标签是 `roboflare/robospace`、`ghcr.io/roboflare/robospace` 和 `quay.io/roboflare/robospace`，各自带版本标签和 `latest`。发布镜像是 linux/amd64：

```bash
docker pull roboflare/robospace:latest
docker compose up
```

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🔨 开发

| 目标 | 作用 |
|---|---|
| `cargo test -p robospace-core` | 核心单测。 |
| `cargo test -p robospace-core --features mujoco` | 带 MuJoCo 后端的核心测试。 |
| `cargo test --workspace -- --test-threads=1` | workspace 测试，单线程。 |
| `cargo llvm-cov --workspace --all-features --fail-under-lines 100 -- --test-threads=1` | 行覆盖率门槛。 |
| `cargo clippy --workspace --all-targets -- -D warnings` | 警告即错误的 lint。 |
| `npm --prefix web run build` | 构建 Vue 界面。 |
| `npm --prefix web run test:e2e` | 针对 `robospace serve` 的 Playwright 套件。 |
| `cargo run -p robospace-desktop` | 打开桌面壳。 |
| `docker compose up --build` | 构建并托管 compose 镜像。 |

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## ✅ CI

[`.github/workflows/ci.yml`](.github/workflows/ci.yml) 在推送到 `main`、拉取请求和 `workflow_dispatch` 时运行。

| 作业 | 检查内容 |
|---|---|
| `test` | 先构建 Vue 界面，再跑 `cargo fmt --check`，警告即错误的 clippy（含 MuJoCo feature），然后 `cargo test --workspace` 与 `--all-features`，都带 `--test-threads=1`。Linux 安装 `libngspice0` 和 Tauri 构建库。单测在 Linux 上跑：spice mock 是 `.so`，若干辅助函数也只在 Unix 上可用。 |
| `coverage` | 先测 `cargo llvm-cov --workspace --all-features -- --test-threads=1` 并上传 `lcov.info`，再要求每一行源码都被执行（`--fail-under-lines 100`）。门槛失败时仍上传 lcov 报告。 |
| `web` | `npm --prefix web ci` 和 `npm --prefix web run build`。 |
| `e2e` | Playwright Chromium 针对四套 `robospace serve`：默认网表、三合一示例、背面开关断开、单独 RDK X5。套件还会检查串口控制台。作业跑的命令与本地 `npm --prefix web run test:e2e` 相同。 |
| `desktop` | 在 Ubuntu 上对 `robospace-desktop` 做 clippy 和测试。 |

[`.github/workflows/release.yml`](.github/workflows/release.yml) 在创建 GitHub release 时运行。Linux 构建先做格式检查、lint 和测试。Linux 测试失败时，归档、安装包和镜像都不会发布。

| 交付物 | 发布内容 |
|---|---|
| CLI 归档 | `robospace_<version>_linux_x86_64.tar.gz`。 |
| 桌面安装包 | Ubuntu `.deb`（在 ubuntu-22.04 上构建）。 |
| 容器镜像 | linux/amd64，发布到 DockerHub、GHCR 和 Quay。冒烟作业拉取已发布镜像并检查 `/api/health`。 |

发布镜像构建会清空 `APT_MIRROR`、`NPM_REGISTRY`、`CARGO_MIRROR` 和 `BUILD_PROXY`，让 runner 走公共的 Debian、npm 和 crates.io 端点。DockerHub 与 Quay 需要 `DOCKERHUB_USERNAME` / `DOCKERHUB_TOKEN` 和 `QUAY_USERNAME` / `QUAY_TOKEN`。GHCR 使用 `GITHUB_TOKEN`。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🧠 CAN 与关节接管

CAN 为总线协议标准缩写，全称 Controller Area Network。CAN0–CAN3 的关节映射写在 RDK X5 的 `guest.can` 和三合一板的 `can`。客人机里的 Linux 接口名是 `can0`–`can3`。命令按 `(channel, can_id)` 进关节。反馈回到该电机通道，帧 ID 为 Master ID。

| 总线 | 关节 |
|---|---|
| CAN0 | 左腿 |
| CAN1 | 右腿加腰 |
| CAN2 | 左臂 |
| CAN3 | 右臂 |

默认 CAN ID 为左腿 1–6、右腿 7–12、腰 13、左臂 14–18、右臂 19–23。Master ID = CAN ID + 16。同一条 CAN 上 CAN ID 与 Master ID 各自唯一，Master ID 不得等于同通道任一 CAN ID，范围为 1..=0x7FF。达妙反馈帧 D0 低 4 位只保留 CAN ID 的低半字节，电机 16–23 会与 0–7 重叠；接收端以帧头 Master ID 识别电机。D6/D7 为 MOS 与转子温度，单位 °C，空闲约 35，力矩增大时上升。两份板卡映射必须一致；缺关节、重复关节或未知关节都拒绝启动。

电机上电默认失能（ERR 0，红灯）。使能（`0xFC`）后 ERR 为 1，绿灯。失能（`0xFD`）后回到 ERR 0 和红灯。未使能时忽略 MIT 帧。使能后，某个关节的第一条 MIT 命令把所有者设为 `board`。三合一板 `switched48` 电压已知且接近 0 V 时，全部电机报欠压（ERR 9），指示灯红灯闪烁。清错（`0xFB`）后若电压已恢复，电机保持失能。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🐋 客人机

运动程序跑在 QEMU `virt` 的 aarch64 Ubuntu 22.04 客人机里。QEMU 挂上四块 Kvaser PCI CAN 控制器。cloud-init 种子会为当前内核安装 `linux-modules-extra`，因为云镜像的 `linux-modules` 软件包没有 `kvaser_pci` 驱动，然后拉起 CAN0–CAN3 接口 `can0`–`can3`，比特率取 YAML 的 `can_bitrate`，并创建 `/dev/ttyUSB0` 和虚拟 Xbox 手柄，再桥到主机。这些接口的种类是 `can`，因此 `ip -details link show type can` 和 `ip -details -statistics link show type can` 会列出它们。客人机 git 使用 HTTP/1.1，以便从 Gitee 克隆 `roboparty_deploy`。客人机关闭 unattended-upgrades 和 apt 每日定时器，因此在客人机里执行 `sudo apt update` 和 `sudo apt install` 时不会卡在 `/var/lib/dpkg/lock-frontend`。cloud-init 写入 ROS 2 Humble 的 apt 源，因此 `sudo apt install -y ros-humble-joy` 能找到软件包。客人机重启后，`robospace-guest.service` 会再次拉起这些接口。HIPNUC YAML 波特率为 921600。IMU 的 USB 接到 RDK `usb3_2`。主机每 2 ms 从植物模型 IMU 发出一帧 HI91。RDK `vin5v` 可读且为 0 V 时停发。可选 D435i 记在 RDK `usb3_3`。主机不把 USB 透传进客人机。TCP 8775 桥接 480×270 Z16 帧。客人机已安装 ROS 2 时发布 `/camera/camera/depth/image_rect_raw`。未改过的 `start_camera.sh` 仍会等真实 RealSense。仿真时应跳过 RealSense，对已有深度话题启动 `depth_node`（`depth.launch.py start_camera:=false`）。`vin5v` 为 0 V 时相机掉电并停止出图。运行 `./tools/start_robot.sh` 之后，用操作者电脑上的 XInput 手柄：X 使能/失能，A 复位，B 推理，Y 切换 cmd_vel，LB 切策略，RB 切动作，右摇杆平移，LT/RT 转向。

```bash
robospace board fetch
robospace board up
robospace board exec -- ./tools/start_robot.sh rpo default
```

客人机是通用 aarch64 Ubuntu。它不是 D-Robotics 6.1.83 实时内核，也不是 BPU 模型。YAML 里的 CPU 是 `cortex-a55`；本机 QEMU 没有这个型号时，`board up` 改用 `cortex-a72`，`doctor` 会同时写出这两个名字。串口出现登录提示后，页面控制台是 Ubuntu TTY，可输入常规命令，支持 Tab 补全、方向键、Ctrl+C、复制和粘贴。页面把该 TTY 设成控制台尺寸，因此 `vi` 会在可见区域里显示文件。Ubuntu 云镜像自带 2.2 GiB 盘；`board up` 把该 qcow2 扩到 16 GiB，客人机再撑开 `/`，以便安装 ROS 2 Humble 和 `roboparty_deploy`。客人机 git 使用 HTTP/1.1，因此 `git clone https://gitee.com/bangeek/roboparty_deploy.git` 的步骤与真 RDK X5 相同。Gitee 在客户端声明 HTTP/2 时会返回 400。客人机关闭 unattended-upgrades，因此用 `apt` 装包的步骤与真 RDK X5 相同。客人机启动时写入 ROS 2 Humble 源，`ros-humble-joy` 这类软件包可以直接用 `apt` 安装。Start 会停掉仍占着云镜像的残留 QEMU，因此 `serve` 被杀掉之后，`qemu-img info` 仍能打开该 qcow2。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🌐 HTTP API

axum 托管界面和这些路由：

| 路由 | 作用 |
|---|---|
| `GET /api/health` | 存活探针。`ok` 在电路后端为 `ngspice-error` 时为 false。后端名保持 `ngspice-error`，ngspice 日志写在 `message`。 |
| `GET /api/session` | 改写接口使用的一次性令牌。 |
| `GET /api/scene` | 板卡、接插件、机器人和 CAN 映射。 |
| `GET /api/snapshot` | 最新关节、轨电压、电流、客人机阶段、SSH 地址、暂停标志和 IMU 样本。 |
| `GET /api/deck` | 展开后的 SPICE 网表。 |
| `GET /api/stream` | WebSocket 快照流，约 30 Hz。串口文本在变化时才发送。 |
| `POST /api/board` | 客人机 `up` / `down` / `exec` / 串口 / resize，以及 `pause` / `resume`。需要 `X-Robospace-Token`。 |
| `POST /api/joy` | 页面 Gamepad API 上报的一帧 Xbox 手柄。需要 `X-Robospace-Token`。 |
| `GET /api/depth` | 最新 480×270 Z16 深度帧。快照 JSON 不含整帧。 |
| `GET /api/assets/{*path}` | 缓存中的网格、MJCF、URDF 和 PCB STEP。 |

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🛡️ 限制

- 不是 D-Robotics 6.1.83 实时内核，也不是 BPU 模型。客人机是通用 aarch64 Ubuntu。
- 电路是集总平均模型：电阻、绕组上的电感、理想源。没有开关级 MOSFET，也没有 PCB 铜箔。
- 电机绕组是可选 YAML。绕组绑到关节后，MuJoCo 力矩为 ngspice 算出的 `N · Kt · I`。默认网表不含绕组，关节力矩来自 CAN 命令或保持 PD。
- 描述包在缓存里时，三维视图按 MJCF 体坐标系绘制钉住的 STL 网格。`assets fetch roboto-origin` 同时拉取外观头壳 STL 和 V2.0 头部 STEP。这些叠加网格不进 git。缺件时退回部分网格或近似骨架，并说明需要 `robospace assets fetch roboto-origin`。每台电机带状态指示灯：失能红灯、使能绿灯、欠压红灯闪烁。电路 2D/3D 仍是现有三块模块，只在 RDK `USB3 3` 标识 D435i 状态。
- `robospace assets fetch boards` 保存官方 RDK X5 和三合一板 PCB 模型。电路二维是板面俯视，三维是工作室光。有缓存时三维画出这些模型。RDK 的 STEP 里已有的插座不再叠盒子；HDMI、四个 USB 3 和三合一板上的接插件在该 STEP 里没有实体，仍画简易体。没有缓存时板体仍是盒子，接插件位置不变，并说明需要 `robospace assets fetch boards`。电池继续用盒子。这些坐标是视图布置，不是制造尺寸。RDK X5 与三合一板之间的连线从接插件引出后，沿折线绕过板框。各条连线各走各的通道。图上不标注导线名称和电流。接插件名称紧邻各自接插件，并与该接插件对齐，间距均匀；两段文字会重叠时上下错开，长名称可以折成两行。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 📚 文档

| 文档 | 用途 |
|---|---|
| [`README.md`](./README.md) | 英文页。 |
| [`README_cn.md`](./README_cn.md) | 简体中文页。 |
| [`screenshots/`](./screenshots/) | 网页截图。 |
| [`releasenotes.md`](./releasenotes.md) | 已交付能力与已知限制。 |
| [`releasenotes_cn.md`](./releasenotes_cn.md) | 简体中文交付说明。 |
| [`arch.png`](./arch.png) | 英文架构图。 |
| [`arch_cn.png`](./arch_cn.png) | 中文架构图。 |
| [`dataflow.png`](./dataflow.png) | 英文数据流图。 |
| [`dataflow_cn.png`](./dataflow_cn.png) | 中文数据流图。 |
| [`AGENTS.md`](./AGENTS.md) | 工程入口、布局与约定。 |
| [`requirements.md`](./requirements.md) | 功能需求与验收。 |
| [`task.md`](./task.md) | 实施清单。 |
| [`configs/default.yaml`](./configs/default.yaml) | 默认系统网表。 |
| [`Dockerfile`](./Dockerfile) | 多阶段镜像，构建 Vue 界面、`robospace serve`、ngspice、MuJoCo 和 QEMU 客人机。 |
| [`docker-compose.yml`](./docker-compose.yml) | 容器托管、缓存卷和回环端口。 |
| [`.github/workflows/ci.yml`](./.github/workflows/ci.yml) | 格式、lint、测试、覆盖率、网页、e2e 和桌面门禁。 |
| [`.github/workflows/release.yml`](./.github/workflows/release.yml) | CLI 归档、桌面安装包和 linux/amd64 镜像。 |

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 📝 许可证

MIT，详见 [LICENSE](./LICENSE)。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

## 🤝 工程约定

本仓库遵循 Harness Engineering：仓库本身即 Agent 的上下文，治理它的文档与代码一同版本化。

- [`AGENTS.md`](./AGENTS.md)：Agent 工程上下文入口与目录索引
- [`requirements.md`](./requirements.md)：需求规格（功能边界 / 异常 / 验收，人审后编码）
- [`task.md`](./task.md)：实施清单
- 主机不嵌入 ROS 或 ONNX。
- 网格和 Ubuntu 镜像不进 git。
- 电路数值要带 `source`。示意坐标不是制造尺寸。
- 电机使能后，板端 MIT 命令到达，内置 PD 不再抢该关节。
- `can0`–`can3` 的关节映射写在 RDK X5 的 `guest.can` 和三合一板的 `can`。命令按 `(channel, can_id)` 进关节，反馈回到该电机通道的 Master ID。

<p align="right"><a href="#readme-top"><img src="https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square" alt="Back to top"></a></p>

---

<div align="center">

Copyright © 2026 [roboflare][org]. <br/>
This project is [MIT](./LICENSE) licensed.

</div>

<!-- 链接定义 -->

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
