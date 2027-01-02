# robospace

本文说明仿真器当前已交付的能力与限制。

[English](./releasenotes.md) · [简体中文](./releasenotes_cn.md)

## 核心亮点

- 主机跑 ngspice 网表和 MuJoCo 植物模型。运动程序跑在仿真 RDK X5 里：QEMU `virt` 上的 Ubuntu 22.04，带 `can0`–`can3`、HIPNUC 串口和虚拟 Xbox 手柄。
- 主机不链接 ROS，也不跑 ONNX。它们留在客人机里，和真板一样。
- 默认网表同时展示 D-Robotics RDK X5 和 ROBOTO ORIGIN 三合一板。48 V 电池进三合一板，背面开关闭合，Type-C 5 V 进 RDK，USB2CAN 进 RDK 的一个 USB 3 口。HiPNUC IMU 的 USB 记在 RDK `usb3_2`。可选 D435i 的 USB 记在 RDK `usb3_3`。
- `can0`–`can3` 关联 ROBOTO ORIGIN 全部电机。命令按总线和 CAN ID 匹配。反馈回到该电机所在总线，Master ID = CAN ID + 16。
- 同一套 Vue 界面可在浏览器、Tauri 桌面窗口和 compose 镜像里打开。

## 功能

**电路。** 板卡是 YAML 模块。系统文件列出模块、理想馈电和连线。电源连线从 `power_out` 到 `power_in`，中间是导线电阻。同一个电源输入不能既被理想源喂、又被连线驱动。已有调压器的 `power_out` 不能再加理想源。电压不符、悬空 `power_in` 或未知端口都拒绝启动。libngspice 做工作点。没有该库时植物模型仍能走，电压是空的，`doctor` 会说明。可选绕组把关节力矩改成 `N · Kt · I`。默认网表不含绕组。

**运动。** ROBOTO ORIGIN 为固定基座，23 个铰链来自 `rpo_description` 的 `mjcf/rpo.xml`，commit `9634c8b357255fac0e9f9ba5f0486ccb04cc7019`。文件按 SHA-256 校验，不进 git。缓存齐全时三维视图绘制钉住的 STL 网格。缺失时仍是近似骨架，并会标明。电机上电默认失能。关节使能且客人机发来达妙 MIT 帧之前，PD 保持默认姿态。打开后膝关节停在该姿态附近。失能后该关节回到保持。三合一板开关后 48 V 电压已知且接近 0 V 时，电机报欠压。反馈帧使用 Master ID；D6/D7 为热模型温度。`base_link` 上的植物模型 IMU 以 500 Hz 发出 HIPNUC HI91。没有网格时样本为静止姿态。电路 2D/3D 在 RDK `USB3 2` 旁标出 IMU 状态，在 RDK `USB3 3` 旁标出 D435i 状态。电路视图不增加相机模块。运动 2D/3D 标出 IMU、叠加头部和 D435i。运动面板显示实时 IMU 读数和 480×270 深度预览。钉住的 `rpo.xml` 仍是无头 23 自由度模型。头壳和 V2.0 头部 STEP 由 `assets fetch roboto-origin` 拉取。

**客人机。** `board fetch` 下载 aarch64 Ubuntu 22.04 云镜像。`board up` 先把该 qcow2 扩到 16 GiB，再启动 QEMU `virt`。客人机撑开 `/`，以便安装 ROS 2 Humble 和 `roboparty_deploy`。配置里的 CPU 是 `cortex-a55`；本机 QEMU 没有这个型号时改用 `cortex-a72`。QEMU 挂上四块 Kvaser PCI CAN 控制器。cloud-init 安装当前内核的 `linux-modules-extra`，按 `can_bitrate` 拉起种类为 `can` 的 `can0`–`can3`、`/dev/ttyUSB0` 和虚拟 Xbox 手柄，并桥到主机。`ip -details link show type can` 和 `ip -details -statistics link show type can` 列出这四个接口。客人机 git 使用 HTTP/1.1，因此 `git clone https://gitee.com/bangeek/roboparty_deploy.git` 可以完成。客人机关闭 unattended-upgrades，客人机里的 `apt` 不会卡在 dpkg 锁上。cloud-init 写入 ROS 2 Humble 的 apt 源，因此 `sudo apt install -y ros-humble-joy` 能找到软件包。Start 会停掉仍占着云镜像的残留 QEMU。客人机重启后 `robospace-guest.service` 再次拉起这些接口。串口出现登录提示后，页面以 `ubuntu` 登录，电路面板里的控制台是 Ubuntu TTY，可输入常规命令，支持 Tab 补全、方向键、Ctrl+C、复制和粘贴。页面把客人机串口 TTY 设成控制台的行列数，因此 `vi` 会在可见区域里画出文件。串口区域跟随最新输出。运行 `./tools/start_robot.sh` 之后，操作者电脑上的 XInput 手柄按官方按键操作。

**网页与桌面。** 页面打开时是英文。页头是 RoboFlare 标志和 RoboSpace；语言菜单可换成中文，选择记在浏览器里。页头用一个按钮切换仿真板启动和关闭。暂停和继续会停住并恢复植物模型和客人机。电路二维是板面俯视，三维是工作室光。两种视图用同一组板面坐标画接插件。RDK X5 与三合一板之间的连线沿折线绕过板框，各走各的通道，图上不标注导线。接插件名称紧邻各自插座，间距均匀。`assets fetch boards` 之后，三维画出官方 PCB 模型。电路二维视图的电源接插件旁显示该口所在轨的电压。RDK `USB3 2` 旁标出 IMU 连接状态。RDK `USB3 3` 旁标出 D435i 状态：在线、掉电或无模型。运动面板列出每台电机的总线、CAN ID、Master ID，以及实时位置、速度、力矩、所有者（`hold` 或 `board`），绕组绑定时还有绕组电流。运动面板还显示 IMU 读数、手柄是否连接、来源和官方按键说明。运动 2D/3D 标出 IMU。ROBOTO ORIGIN 三维视图在每台电机上显示状态指示灯：失能红灯、使能绿灯、故障红灯闪烁。`robospace-desktop` 在本机 axum 上打开同一套界面。

**命令行与 HTTP。** `run`、`serve`、`doctor`、`elaborate`、`assets fetch`、`board fetch|up|exec`。`serve` 默认听 `127.0.0.1:8770`。CAN、IMU 和手柄桥默认绑回环，可用 `--bridge-host` 改地址。服务提供 `/api/health`、`/api/session`、`/api/scene`、`/api/snapshot`、`/api/deck`、`/api/board`、`/api/joy`、`/api/depth`、`/api/assets/{*path}`，以及 WebSocket `/api/stream`。快照 JSON 不含深度整帧。改写接口需要 `X-Robospace-Token`。电路面板列出客人机 SSH 地址。`board exec` 返回远端退出码。

**容器。** 镜像构建 Vue 界面和 `robospace`，运行时带 libngspice、QEMU 和客人机固件。网格、PCB STEP 和 Ubuntu 镜像留在缓存卷。compose 默认把界面和客人机 SSH 发布在回环地址。

**质量。** workspace 单测串行执行。CI 要求每一行 Rust 源码都被执行，构建网页，对四套 `serve` 进程跑 Playwright，在 Linux 上编译桌面壳，并检查 compose 镜像的 `/api/health` 为 ok。

## 快速开始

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

主机需要 `libngspice0`、`qemu-system-arm`、`qemu-utils`、`qemu-efi-aarch64`、`cloud-image-utils`、`openssh-client`。下载会走 `HTTPS_PROXY` 或 `HTTP_PROXY`。回环地址不经过代理。

## 打包与部署

- CLI 归档：linux x86_64。
- 桌面安装包：Ubuntu `.deb`。
- 容器镜像 `roboflare/robospace` 发布到 DockerHub、`ghcr.io/roboflare/robospace` 和 `quay.io/roboflare/robospace`，标签含版本与 `latest`。发布镜像是 linux/amd64。

## 局限

- 客人机是通用 aarch64 Ubuntu，不是地瓜派 6.1.83 实时内核，也不是 BPU 模型。
- 电路是集总平均模型：电阻、绕组上的电感、理想源。没有开关级 MOSFET，也没有 PCB 铜箔。
- 默认网表不含绕组，关节力矩来自 CAN 命令或保持 PD。
- 板面坐标是视图布置，不是制造尺寸。电池继续用盒子。三合一板 STEP 是裸板，接插件仍画简易体。
- 不做录制、bench、真机 agent。
- WSL2 常常没有 `vcan`。客人机中继走 TCP，程序打开的仍是 `can0`。

## 资产与许可

- 仓库代码为 MIT。
- `rpo_description` 网格和官方 PCB 模型是下载的，不放进仓库。
- Ubuntu 云镜像由 `board fetch` 下载。

## 版本

### 尚未发版

`v0.5.0` 之后、含当前工作区的改动：

- 在躯干上叠加 ROBOTO ORIGIN 头部和 D435i，不改钉住的 23 自由度 `rpo.xml`。相机记在 RDK `USB3 3`。主机仿真 480×270 Z16 深度，页面预览，客人机在已有 ROS 2 时发布 `/camera/camera/depth/image_rect_raw`。不要跑会等待真实 RealSense 的 `start_camera.sh`；对已有深度话题启动 `depth.launch.py start_camera:=false`。
- 把 Ubuntu 云镜像 qcow2 扩到 16 GiB，以便安装 ROS 2 Humble 和 `roboparty_deploy`。客人机再撑开 `/`。
- 登录后，串口控制台保持为 Ubuntu TTY，支持复制、粘贴、Tab 补全、方向键和 Ctrl+C。
- 客人机启动时安装 `linux-modules-extra` 并创建 `can0`–`can3`。手柄中继按本机 `input_event` 长度写入 uinput。重启后由 `robospace-guest.service` 再次拉起桥接。
- QEMU 挂上四块 Kvaser PCI CAN 控制器，客人机里的 `can0`–`can3` 种类为 `can`。`ip -details link show type can` 和 `ip -details -statistics link show type can` 列出这四个接口。
- 客人机 git 使用 HTTP/1.1，避免 Gitee 因 HTTP/2 声明返回 400，从而可以克隆 `roboparty_deploy`。
- 关闭客人机 unattended-upgrades 和 apt 每日定时器，避免客人机 `apt` 因 `Could not get lock /var/lib/dpkg/lock-frontend` 失败。
- 客人机启动时写入 ROS 2 Humble 的 apt 源，避免 `sudo apt install -y ros-humble-joy` 报 `Unable to locate package`。
- Start 时停掉残留的客人机 QEMU，避免 `serve` 被杀掉之后 `qemu-img info` 打不开云镜像。
- 暂停和继续会停住并恢复植物模型和客人机。页头启动按钮改为「启动」。
- 在 `screenshots/` 增加网页截图。
- compose 镜像改走引擎默认网络，使 Compose 5.1 搭配要求 `network.host` 授权的 Buildx 时，`docker compose up --build` 仍能完成。宿主机回环代理仍走 `docker build --network=host`。
- 去掉电路面板里的轨电压和连线电流列表。电源接插件旁仍显示轨电压，快照仍携带轨电压和电流。

### v0.5.0 — 2026-12-25

- 发布流水线去掉 linux arm64 CLI 归档。CLI 归档保留 linux x86_64。
- 容器镜像按 linux/amd64 发布。

### v0.4.0 — 2026-12-25

- 在 ROBOTO ORIGIN 三维视图中显示每台电机的状态指示灯：失能红灯、使能绿灯、故障红灯闪烁。
- 把 XInput 手柄桥进客人机，做成虚拟 Xbox 手柄，让 `joy_node` 和 `start_robot.sh` 能操作 ROBOTO ORIGIN。
- 从 CI 和发布中去掉 Windows 与 macOS。发布 Linux CLI 归档和 Ubuntu `.deb`。CI 在 Linux 上编译桌面壳。

### v0.3.0 — 2026-12-25

- 把 RDK X5 和三合一板的每个接插件放到板面上。两块板按俯视和工作室三维绘制。
- 把 `can0`–`can3` 关联到 ROBOTO ORIGIN 全部电机，每个关节带 CAN ID 和 Master ID。
- 仿真运行时显示轨电压、连线电流和电机状态。
- 连线绕过板框。接插件文字紧邻插座、对齐、间距均匀。
- 页头改为 RoboSpace。用一个按钮切换仿真板启动和关闭。
- 串口日志跟随最新启动输出。登录后，该控制台进入 Ubuntu shell。
- 增加架构图和数据流图。
- 提供 compose 镜像，用于 `serve`、ngspice、MuJoCo 和 QEMU 客人机。
- 增加 CI：串行单测、行覆盖率 100% 门禁、Playwright e2e、桌面编译。增加发布流水线：CLI 归档、桌面安装包、多架构镜像。

### v0.2.0 — 2026-12-17

- `assets fetch boards` 之后绘制官方 RDK X5 和三合一板 PCB 模型。
- QEMU 的 KVM 与 TCG 分成两个加速器参数。本机 QEMU 没有配置的 CPU 型号时改用实际可用的型号。
- 三维画布和电路图不再把页面撑大。

### v0.1.0 — 2026-12-17

- 在仿真 RDK X5 上做 ROBOTO ORIGIN 的电路仿真与 MuJoCo 运动仿真。
- 该标签上 workspace 每一行 Rust 源码都有测试覆盖。用默认板和三合一互连跑通网页界面。
- 用 Tauri 系统 WebView 打开 Vue 界面。
- 绘制钉住的 ROBOTO ORIGIN 网格。固定资产下载走 `HTTPS_PROXY`。
- 同时展示 RDK X5 和三合一板。界面默认英文，可切换中文。
