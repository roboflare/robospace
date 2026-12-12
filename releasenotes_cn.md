# robospace

本文说明仿真器当前已交付的能力与限制。

## Highlights / 核心亮点

- 一个引擎、三个前端：桌面窗口、网页 UI 与 ROS 桥读同一份快照流。
- 上游资产固定提交、使用前按 SHA-256 校验；上游策略改变后不会悄悄改变指标。
- 直接运行上游 ONNX 策略；观测、裁剪与 PD 控制遵循部署 spec，官方兜底策略明确标注来源。
- 模拟硬件提供 topic、`vcan`、PTY 与 TCP 传输，让外部部署栈或 `robospace-agent` 像面对真机一样与仿真器通信。
- axum 服务内嵌 Vue SPA，提供八个 REST/WebSocket 端点与 30 Hz 快照流。
- ROS 2 经 zenoh 接入八个话题，仿真端无需安装 ROS。

## Features / 功能

**仿真核心与资产。** workspace 定义 RPO 机型的共享协议、配置与设备模型：23 个 DM 电机、HIPNUC IMU、48V 电池、RDK X5 功耗预算与三合一板。固定资产包提供 URDF/MJCF、网格、`robot.yaml`、策略 spec、ONNX 权重与动作片段；MuJoCo 以 1 kHz 推进物理，支持平地、粗糙地面与楼梯地形。

**策略与行走。** 观测按部署 spec 组装，并按 `dt × decimation` 送入 tract-onnx。关节目标经 `usd2urdf` 映射、缩放、裁剪后用 PD 跟踪。解析顺序为 `--policy` → `--spec` → `policy.model` → 官方兜底 ONNX → 站立控制器；`--no-fallback` 让缺失或不兼容的候选直接硬失败。`/cmd_vel`、键盘与虚拟摇杆共用同一套裁剪。场景覆盖站立、行走、转向、楼梯、动作跟踪与摔倒；步态指标、`/odom`、`bench` 批量扫描与 `.rosrec` 录制回放构成完整闭环。

**硬件接口。** DM 与 HIPNUC 帧按字节编解码。`sim up` 提供 `topic`、`vcan`、`pty`、`tcp` 四种模式，TCP 中继使用带长度前缀的 postcard 帧，机器人侧由独立的 `robospace-agent` 二进制承担。电机初始化/置零语义与 100 ms 离线看门狗对齐部署栈。

**网页与桌面。** axum 服务内嵌 Vue SPA，提供 health、scene、terrain、config、snapshot、assets、command 与 stream 端点；非 loopback 监听必须使用 `--token`。three.js 视口、板卡拓扑、遥测曲线、步态面板与控制盘复用 CLI 的同一套命令。原生 egui/wgpu 窗口渲染同一仿真，基于足底运动学解算落地基高，并在 `screenshots/` 中留下四张桌面截图：站立、直行、转向与楼梯。

**ROS 2。** CDR 负载发布到 `zenoh-bridge-ros2dds` 映射成 DDS 话题的 key 表达式，共八个话题：`/joint_states`、`/imu/data`、`/battery_state`、`/odom`、`/tf`、`/robospace/telemetry`，并订阅 `/cmd_vel` 与 `/joint_commands`。

**质量与 CI。** 跨平台格式化、lint 与测试任务之外，还有 MuJoCo、端到端、浏览器与覆盖率任务。行覆盖率门禁为 94%，实测约 94–95%。测试覆盖 ROS 桥、GUI 按键优先级、渲染布局、资产校验、PTY/VCAN 错误路径、已编译二进制、桌面窗口渲染与浏览器 SPA。

## Getting started / 快速开始

```bash
cargo build --release --features gui,mujoco,policy
robospace assets fetch rpo
robospace gui
robospace serve --port 8770
robospace sim run --scenario walk-straight --duration 20
```

- 首次拉取需要联网；之后仿真器从校验过的缓存完全离线运行。
- 行走截图使用 MuJoCo 后端；截图前请用 `--features mujoco` 构建。
- 网页 UI 默认只监听 loopback；非 loopback 监听必须加 `--token`。

## Packages & deployment / 打包与部署

```bash
pnpm -C web build
cargo build --release --features gui,mujoco,policy,ros
scripts/package.sh
```

- cargo-dist 按 `dist-workspace.toml` 声明的 target 与 features 产出 Linux/macOS/Windows 归档与安装器，包括 `.msi` 及 shell/powershell 安装脚本。
- `scripts/package.sh` 从已发布归档补出 Linux 的 `.deb`/`.AppImage` 与 macOS 的 `.dmg`。
- 镜像工作流把 `roboflare/robospace` 推送到 DockerHub、GHCR 与 Quay；headless 镜像首次启动拉取并校验资产，非 loopback 监听需要 token。

## Known limitations / 局限

- 仅支持 RPO；其他机型、`parkour` 与 `latent` 策略不在范围内。
- 不训练，也不手写步态：仿真器复现上游策略；它摔倒，就是策略摔倒。
- 没有自动起身；`getup` 只是回放动作片段。
- 关节越界会中止运行，与部署栈的 `check_joint_limits` 一致。
- 没有 `cmd_vel` 看门狗；最后一条指令会一直保持到新指令到达。
- `/odom` 默认是真值；`--odom-mode noisy` 切到估计路径。
- ROS 只覆盖八个话题，没有服务、动作与 `tf_static`。
- 一个进程一台机器人、一个引擎线程；网页、桌面与 ROS 读同一份快照流。
- MuJoCo 的接触与舵机模型都是近似；在这里通过不代表安全认证。
- WSL2 内核不提供 vcan，接口级验证需要在 Ubuntu 主机上进行。

## Assets & licensing / 资产与许可

- 仓库代码为 MIT；资产不是。
- `rpo_description`（URDF/MJCF/网格）为 CERN-OHL-W-2.0；ONNX 策略与动作片段为 GPL-3.0。
- 两类资产都不入库，而是从固定上游提交拉取并按 pin 住的 SHA-256 校验；`THIRD_PARTY_NOTICES.md` 记录来源。
- 兜底 ONNX 作为独立作品使用，不链接进二进制。
