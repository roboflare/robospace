# AGENTS.md

本文件是 `robospace` 仓库的工程上下文入口与目录索引。更新代码前先读 [`README.md`](./README.md) / [`README_cn.md`](./README_cn.md)（中英文必须严格对齐）、[`requirements.md`](./requirements.md) 和 [`task.md`](./task.md)。

## 项目定位

`robospace` 是 RoboParty RPO 的硬件在环仿真器：一个 Rust 二进制、一个 `robospace-core` 引擎，驱动三个前端——egui/wgpu 桌面窗口（`robospace gui`）、内嵌 Vue SPA 的 axum 服务（`robospace serve`）和模拟硬件/ROS 桥（`robospace sim up`）。仿真复现部署链路，不发明步态：参数来自固定版本的资产包或命令行，策略使用上游 ONNX，缺失时走明确标注的官方兜底。

## 工作原则

- `robospace-core` 是唯一事实来源：URDF/MJCF 解析、物理、策略、观测装配、设备模型、遥测与协议编解码都在这里；GUI、Web、录制和 ROS 只消费 `Snapshot` / `Command` / `SceneGraph`。
- 不手写行走控制器；`StandController` 仅用于站立级兜底。首次联网拉取资产后按 SHA-256 校验，缓存命中后完全离线。
- README 中英文保持逐行同构：标题行号、表格、命令块、链接组一致；仅锚点、图片名和翻译按语言变化。
- 工程治理遵循 `requirements.md`（功能边界/异常/验收，人审后再编码）和 `task.md`（实施清单）；不要静默扩大范围到训练、其他机型、`parkour`/`latent` 或 SoC 周期级仿真。

## 目录索引

### 根目录

| 路径 | 内容 |
| --- | --- |
| `Cargo.toml` / `Cargo.lock` / `rust-toolchain.toml` | workspace 成员、features、lint（`unsafe_code = "forbid"`）与工具链 |
| `README.md` / `README_cn.md` | 用户文档、架构图、CLI/API/ROS 契约与限制（必须同步维护） |
| `releasenotes.md` / `releasenotes_cn.md` | 已交付能力与当前限制说明 |
| `dist-workspace.toml` / `scripts/package.sh` / `Dockerfile` / `docker-compose.yml` | cargo-dist 归档与安装器、`.deb`/`.AppImage`/`.dmg`、容器镜像 |
| `.github/workflows/ci.yml` 等 | 跨平台 fmt/clippy/test、MuJoCo、e2e、浏览器、覆盖率与发布流水线 |
| `bench/expectations.yaml` | `bench --expectations` 使用的阈值配置 |
| `packaging/` | 桌面入口与图标资源 |
| `arch*.png` / `dataflow*.png` / `screenshots/` | 架构/数据流图与桌面截图 |

### Rust workspace

| 路径 | 内容 |
| --- | --- |
| `crates/app/src/main.rs` | 唯一二进制入口：clap CLI 与 `gui`/`serve`/`sim`/`bench`/`record`/`replay`/`assets`/`doctor`/`boards` 子命令 |
| `crates/app/src/` | egui/wgpu 桌面壳、状态面板、渲染与控件；`tests/` 为二进制 e2e |
| `crates/core/src/lib.rs`、`config.rs`、`protocol.rs`、`errors.rs` | 共享协议、配置与错误类型 |
| `crates/core/src/assets/manifest.rs` | 固定上游 commit、bundle id `55551badd6a9`、逐文件 SHA-256 与模型/动作清单 |
| `crates/core/src/boards/` | RDK X5 功耗/热预算与三合一板电源树、总线拓扑 |
| `crates/core/src/devices/` | 23 路 DM 电机协议与动力学、HIPNUC IMU 帧、48V 电池模型 |
| `crates/core/src/bus/` | 虚拟 CAN、Linux vcan、PTY、TCP 帧与错误注入 |
| `crates/core/src/sim/` | MuJoCo/运动学引擎、场景、地形、机器人映射与 1kHz 控制回路 |
| `crates/core/src/policy/` | spec 解析、观测装配、tract/ort 推理、PD、运动数据、策略解析与兜底 |
| `crates/core/src/cmd/`、`metrics/`、`bench/`、`record/` | 速度源与限幅、步态/里程指标、批量基准、`.rosrec` 录制回放 |
| `crates/core/src/ros/` | CDR 编解码、话题契约与 zenoh key 映射（`ros/contract.rs` 为权威定义） |
| `crates/server/src/` | axum 路由、WS 广播、token 鉴权、SPA 托管与 ROS 服务驱动 |
| `crates/agent/src/` | 独立 `robospace-agent`：RDK X5 侧 CAN/IMU 到 TCP 的中继，支持 `--loopback` |

### Web

| 路径 | 内容 |
| --- | --- |
| `web/package.json` / `vite.config.ts` / `pnpm-lock.yaml` | Vue 3 + TypeScript + Vite + Three.js + ECharts，pnpm 管理 |
| `web/src/main.ts` / `App.vue` | SPA 入口与布局 |
| `web/src/api/` | REST 与 WebSocket 客户端（断线重连、版本号校验） |
| `web/src/stores/` | Pinia 状态：快照、命令、连接状态与告警 |
| `web/src/components/` | 3D 视口、板卡拓扑、遥测曲线、步态带、控制面板、场景树 |
| `web/src/three/` | three.js 场景、地形与网格加载 |
| `web/dist/`、 `web/e2e/` | 构建产物（由 `rust-embed` 打包）与 Playwright 浏览器测试 |

## 关键契约速查

- 资产：固定 commit `49c7872…`（roboparty_inference）与 `9634c8b…`（rpo_description），逐文件 SHA-256；首次 `robospace assets fetch rpo` 需联网。
- 覆盖：1kHz 物理、250Hz 控制、50Hz 策略；23 个 DM 电机、4 路 CAN、HIPNUC 921600、RDK X5 + 三合一板 48V→5V。
- 策略解析：`--policy` → `--spec` → `policy.model` → 官方兜底 ONNX → `StandController`；`--no-fallback` 将不可用时降级改为硬失败；`Snapshot.policy.source` 必须可追踪。
- Web：`/api/health`、`/api/scene`、`/api/terrain`、`/api/config`、`/api/snapshot`、`/api/assets/{sha}/{name}`、`/api/command`、`/api/stream`（30Hz）；loopback 免 token，非 loopback 必须 `--token`。
- ROS：发布 `/joint_states`、`/imu/data`、`/battery_state`、`/odom`、`/tf`、`/robospace/telemetry`，订阅 `/cmd_vel`、`/joint_commands`；由 `zenoh-bridge-ros2dds` 映射，模拟器侧不安装 ROS。

## 开发入口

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
robospace assets fetch rpo && robospace doctor --strict
```
