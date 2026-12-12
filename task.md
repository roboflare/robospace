# task.md

本文件是 `robospace` 的实施清单，配合 [`requirements.md`](./requirements.md) 使用。状态基于当前仓库（截至 2026-12-12）：`main` 分支相对 `origin/main`  ahead 7 个提交，工作区无已跟踪文件改动；`AGENTS.md`、`requirements.md`、`task.md`、`releasenotes.md`、`releasenotes_cn.md` 为新增文档，提交前需 `git add`。

## P0 工作区与骨架

- [x] Cargo workspace：四个成员 `core` / `app` / `server` / `agent`，edition 2024，`unsafe_code = "forbid"`，features 与 dist profile。
- [x] `protocol.rs`：`Snapshot` / `Command` / `SceneGraph` 共享类型，桌面/Web/录制/agent 共用。
- [x] `config.rs`：`AppConfig` / `RobotConfig` / `PolicySpec` 与 `robospace.yaml` 解析。
- [x] `boards/*.yaml`：RDK X5 与三合一板参数带来源注释，启动时校验拓扑。
- [x] CLI：`gui|serve|sim run|sim up|bench|record|replay|assets|doctor|boards`；全局 `--config` / `--json`。
- [x] CI：三平台 fmt/clippy/test，Web 构建与测试，MuJoCo/e2e/覆盖率作业；行覆盖率门槛 94%。
- [ ] 验收复跑：`cargo run -p robospace -- boards` 与 `doctor --strict`（需先拉取资产）。

## P1 设备 / 总线 / 电源

- [x] `devices/dm_motor.rs`：DM 字节级命令/反馈、`master_id_offset=16`、两型号限幅、动力学与 insta golden 快照。
- [x] `devices/hipnuc_imu.rs`：`5A A5 | len | crc16 | 0x81 | 104B` 编解码。
- [x] `devices/battery.rs`：48V、内阻压降；未知 SOC/容量为 `NaN`。
- [x] `bus/`：虚拟 CAN 时延/负载/错误注入/bus-off，PTY 与 TCP 帧封装。
- [x] `boards/tri_one.rs`：48→5V 效率/8A 限流、支路电流、CAN 通道、风扇。
- [x] `boards/rdk_x5.rs`：基础功耗 + 负载、RC 热模型、85°C 降频、5V brownout。
- [ ] 验收复跑：`cargo test -p robospace-core` 与 golden 快照测试。

## P2 物理与地形

- [x] `assets/manifest.rs`：固定 `49c7872…` / `9634c8b…` commit、bundle `55551badd6a9`、逐文件 SHA-256；`assets fetch/status/dir` 与 `ROBOSPACE_ASSETS_DIR`。
- [x] `sim/robot.rs`：RPO 23 电机 ↔ URDF 关节映射、限幅校验与 `SceneGraph` 生成。
- [x] `sim/mujoco.rs`：MJCF 加载、fixed-base/运动学回退、IMU 导出与噪声/偏置；feature 默认关闭，release/CI 开启。
- [x] `sim/terrain.rs`：`flat` / `rough` / `stairs`，摩擦与坡度覆盖。
- [x] `sim/engine.rs`：1kHz 物理、250Hz 控制、seed/realtime-factor；桌面基座姿态由足端运动学压地。
- [ ] 验收复跑：fixed-base 跟踪误差 < 0.05 rad；三种地形均输出接触点。

## P3 策略、平衡与兜底

- [x] `policy/spec.rs`：观测布局/栈序、`usd2urdf`、`kp/kd`、`clip_cmd`、`act_alpha` 等部署字段解析。
- [x] `policy/obs.rs`：与 `obs_manager.cpp` 对齐的历史栈、`last_action`、`motion_command:46`、中断动作。
- [x] `policy/motion.rs`：`ndarray-npy` 读取 `.npz` 动作片段。
- [x] `policy/runner.rs` + tract 后端：ONNX 绑定、多模型切换；`ort` 为可选 feature。
- [x] `policy/pd.rs`：PD 力矩、位置模式与限幅；越界关节按部署语义中止。
- [x] `policy/fallback.rs`：解析链、维度/置换/SHA-256 校验、来源标注、`--no-fallback` 与 `fallback.on_error=fail`。
- [x] `policy/balance.rs`：`StandController` 仅站立兜底；`gravity_b.z > -0.5` 判摔。
- [ ] 验收复跑：`policy-stand` 20s、`stand-balance` ≥10s、无 `--policy` 走官方兜底、删模型降级、strict 失败退出。

## P4 行走与指标

- [x] `cmd/`：`/cmd_vel`、键盘、虚拟摇杆三源统一限幅与 `--cmd-ramp`。
- [x] `metrics/odometry.rs` + `gait.rs`：`/odom`（真值/noisy）与步态/跟踪指标。
- [x] `bench/`：速度 × 地形 × 种子扫描、expectations 门禁、JSON/CSV 报告记录策略来源与 SHA-256。
- [x] `record/`：`.rosrec` 逐 tick 记录与确定性回放，文件头含策略来源。
- [x] 场景：README 列出的 12 个场景与默认命令/地形；后续阶段场景会明确拒绝而非静默执行。
- [ ] 验收复跑：无策略 `walk-straight` ≥8m；`walk-turn` 偏航误差 <0.15 rad/m；`motion-track` RMSE <0.15 rad；replay 逐 tick 一致。

## P5 Web 服务端 + Vue SPA

- [x] `crates/server`：八个 REST/WS 端点、资产路径白名单、30Hz 广播、token 鉴权、`rust-embed` SPA 与 `--web-dir`。
- [x] `web/src`：REST/WS 客户端、Pinia 状态、Three.js 视口、板卡拓扑、ECharts 曲线、步态面板、控制面板与策略来源角标。
- [x] `serve` headless 启动与桌面「Open Web UI」复用同一服务；WS 指数退避重连。
- [x] Playwright e2e：真实 server + 构建产物驱动浏览器。
- [ ] 验收复跑：浏览器速度盘驱动、WS 30Hz/重连、非 loopback 无 token 拒绝启动。

## P6 原生 egui 界面

- [x] `render/viewport.rs` + `mesh/terrain/camera`：egui_wgpu 回调渲染地形与逐 link STL，轨道相机。
- [x] `ui/controls.rs`、`telemetry_panel.rs`、`board_panel.rs`：关节条、速度盘、策略/地形切换、故障注入、策略来源/降级原因、精简遥测。
- [x] 桌面截图四视图（`screenshots/01..04`）与 `xvfb-run` + `ROBOSPACE_GUI_SCREENSHOT` 流程。
- [ ] 验收复跑：WSLg/Xvfb 起窗口，与 Web 端关节角一致。

## P7 接口级联调

- [x] `bus/vcan.rs`：检测、提示与 4 通道配置生成；WSL2 内核无模块时明确提示。
- [x] `bus/pty.rs`：921600 HIPNUC 帧输出。
- [x] `bus/tcp.rs` + `crates/agent`：长度前缀 postcard、双向转发、`--loopback` 自检。
- [x] `sim up --mode topic|vcan|pty|tcp` 与 `/init_motors`、`/set_zeros`、100ms 离线语义。
- [ ] **待外部主机**：Ubuntu `modprobe vcan` 后用真实 `motors_py` 验证 `init_motor()`；agent loopback 已具备，需按环境复跑。

## P8 ROS zenoh + 打包

- [x] `ros/cdr.rs`、`contract.rs`、`zenoh.rs`：八个话题 CDR golden fixture、key 映射、未启动桥只警告并重试。
- [x] 打包：cargo-dist 归档/安装器 + `scripts/package.sh` 附加包 + 多仓库容器镜像工作流。
- [x] README 双语、架构/数据流图、参数来源、局限、兜底策略说明；releasenotes 双语。
- [ ] **待 ROS 环境**：`zenoh-bridge-ros2dds` + `ros2 topic echo /odom`、`ros2 topic pub /cmd_vel` 联调复跑。

## 本机验证命令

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

cargo run -p robospace -- assets fetch rpo
cargo run -p robospace -- doctor --strict
cargo run -p robospace -- sim run --scenario stand --backend mujoco --json
cargo run -p robospace -- sim run --scenario walk-straight --duration 20 --json
cargo run -p robospace -- sim run --scenario walk-straight --no-fallback --json
cargo run -p robospace -- sim run --scenario walk-turn --cmd-vel "0.4,0,0.5" --json
cargo run -p robospace -- bench --velocities "0.3,0.6" --terrains flat,rough --seeds 5 --json bench.json
cargo run -p robospace -- record run.rosrec --scenario walk-straight
cargo run -p robospace -- replay run.rosrec --trace
cargo run -p robospace -- serve --port 8770
```

E2E 套件在资产缺失时跳过；CI 用 `ROBOSPACE_E2E_REQUIRED=1` 强制失败。无显示器的桌面 e2e 使用 `xvfb-run -a`。

## 后续可选增强（v1 范围外）

- [ ] RP1 机型参数化接入（当前仅 RPO）。
- [ ] `parkour` / `latent` 观测支持（含深度编码器）。
- [ ] 跌倒后自动起身策略切换（当前 `getup` 仅手动/动作回放）。
- [ ] `cmd_vel` watchdog 与更丰富的里程计噪声模型。
- [ ] 用固定 durations 的 sim2sim 回归扩展 golden 指标基线。
