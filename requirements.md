# requirements.md

`robospace` 需求规格。本文与 [`AGENTS.md`](./AGENTS.md)（工程索引）和 [`task.md`](./task.md)（实施清单）配套；需求变更须先经人工评审，再进入编码。用户文档以 [`README.md`](./README.md) / [`README_cn.md`](./README_cn.md) 为准，两语言版本严格对齐。

## 1 背景与目标

把 RoboParty RPO 的部署链路（RDK X5 + 三合一板 + 23 个 DM 电机 + HIPNUC IMU + 48V 电池 + 上游 ONNX 策略）仿真为跨平台 Rust 应用，使外部部署栈、Web/桌面前端和 ROS 2 节点无需改动代码即可联调。目标是复现部署行为，并通过明确标注的策略来源、固定版本资产和可验收指标保证结果可复现。

## 2 范围定义

### 2.1 功能需求

| 编号 | 需求 | 范围说明 |
| --- | --- | --- |
| FR-01 | 单一引擎，三个前端 | `robospace-core` 负责解析、物理、策略、设备与遥测；`gui`、`serve`、`sim up` 共用 `Snapshot` / `Command` / `SceneGraph`；GUI、Web、ROS 读到同一快照流 |
| FR-02 | 资产版本化 | 从固定 commit 拉取 URDF/MJCF、网格、`robot.yaml`、策略 spec、ONNX 权重与 `.npz` 动作；逐文件 SHA-256 校验；缓存到 `~/.cache/robospace/assets/rpo/55551badd6a9`；`ROBOSPACE_ASSETS_DIR` 可覆盖；缓存命中后离线运行 |
| FR-03 | 板卡与设备模型 | RDK X5 功耗/热预算与三合一板电源树；23 个 DM 电机 ID/限幅/字节协议与动力学；HIPNUC `5A A5` 帧；48V 电池与内阻模型；不提供的数据用 `NaN` 或空数组 |
| FR-04 | 总线与接口级仿真 | 虚拟 CAN + Linux vcan、PTY、TCP；1 Mbps 帧时延/负载/仲裁/错误注入；`sim up --mode topic\|vcan\|pty\|tcp` 生成外部部署栈所需配置；`robospace-agent` 在 RDK X5 侧中继 CAN/IMU |
| FR-05 | 物理与地形 | MuJoCo 加载 MJCF，1kHz 物理、浮动基座、接触；`flat` / `rough` / `stairs` 地形可调摩擦与坡度；运动学后端用于无 MuJoCo 场景的确定性测试；支持 `--fixed-base`、`--seed`、`--rtf` |
| FR-06 | 策略执行 | 读取部署 spec：观测布局/栈序、`dt=0.004`、`decimation=5`、`action_scale`、`usd2urdf`、`kp/kd`、限幅、`gravity_z_upper`；tract-onnx 推理，`ort` 可选；动作经 rescale/clip/映射后由 PD 跟踪 |
| FR-07 | 兜底与来源标注 | 解析顺序 `--policy` → `--spec` → `policy.model` → 官方兜底 ONNX → `StandController`；维度/置换/SHA-256 不合法则降级并记录原因；`Snapshot.policy.source` 区分 `user` / `official_fallback` / `stand`；`--no-fallback` 与服务配置的 `fail` 模式将其变为硬失败 |
| FR-08 | 速度与行走 | `/cmd_vel`、键盘、虚拟摇杆统一按当前策略 `clip_cmd` 限幅；`/odom`（默认 MuJoCo 真值，`--odom-mode noisy` 为估计）与 TF；步态指标（步数/步频/步长/滑移/速度跟踪 RMSE/偏航漂移/CoT/最大倾角/摔倒时间） |
| FR-09 | 场景与批量 | 支持 `stand`、`stand-balance`、`policy-stand`、`walk-straight`、`walk-turn`、`walk-omni`、`walk-rough`、`walk-stairs`、`walk-cmd-step`、`getup`、`motion-track`、`walk-can-drop`；`bench` 并行扫描速度 × 地形 × 种子，按 `bench/expectations.yaml` 门禁，并报告策略来源与 SHA-256 |
| FR-10 | 录制回放 | `postcard` 逐 tick 写入 `.rosrec`，文件头记录策略来源/spec/SHA-256；`replay --trace` 确定性重放 |
| FR-11 | Web 服务 | axum 内嵌 Vue SPA，提供 `/api/health`、`/api/scene`、`/api/terrain`、`/api/config`、`/api/snapshot`、`/api/assets/{sha}/{name}`、`/api/command`、`/api/stream`（默认 30Hz）；loopback 免 token，非 loopback 必须 `--token`；REST 用 Bearer，WS 用 `?token=` |
| FR-12 | Web 前端 | Vue 3 + Three.js + ECharts：3D 视口、板卡拓扑、遥测曲线、步态带、速度盘、策略/地形/场景/故障控制；显示策略来源角标；WS 断线指数退避重连；不自行解析 URDF |
| FR-13 | 桌面界面 | egui/eframe + wgpu 原生窗口；轻量 3D 视口、关节条、速度盘、状态/降级原因；可打开 Web UI；关节角与 Web 端一致 |
| FR-14 | ROS 2 over zenoh | 发布 `/joint_states`、`/imu/data`、`/battery_state`、`/odom`、`/tf`、`/robospace/telemetry`，订阅 `/cmd_vel`、`/joint_commands`；CDR 与 zenoh key 映射集中在 `ros/contract.rs`；模拟器侧无需 ROS 安装 |
| FR-15 | CLI 与发布 | 统一 clap 入口；`doctor --strict` 报告资产/MuJoCo/vcan/兜底状态；cargo-dist 产出三平台归档/安装器，`scripts/package.sh` 产出 `.deb`/`.AppImage`/`.dmg`，镜像推送到 DockerHub/GHCR/Quay |

### 2.2 非目标（明确不做）

- 不做 SoC 周期级仿真；RDK X5 仅是功耗/热预算模型。
- 不做训练与手写行走控制：训练属于 `roboparty_train`，仿真只做策略验证（sim2sim）；`StandController` 仅保证站立级稳定。
- 不做跌倒后自动起身；`getup` 场景只回放动作数据。
- 不扩展其他机型、`parkour`（深度编码器）或 `latent`（UFO）观测；遇到不支持的策略应报错并列出支持列表。
- 不 vendor `rpo_description` 与 ONNX/`.npz` 资产（CERN-OHL-W-2.0 / GPL-3.0）；运行时拉取并校验。
- Web 不做多用户权限体系，只有「本地免 token / 对外需 token」两档。
- `/odom` 默认是仿真真值，不代表真机定位精度；不实现服务、动作或 `tf_static`。
- 通过仿真不等于安全认证；MuJoCo 接触与执行器模型均为近似。

## 3 关键契约与常量

| 项 | 值 / 约束 |
| --- | --- |
| 资产 | `INFERENCE_COMMIT=49c7872c…`、`DESCRIPTION_COMMIT=9634c8b…`、`BUNDLE_ID=55551badd6a9` |
| 电机 | 23 个，ID 1..23，4 路 CAN，1 Mbps；反馈 ID = 命令 ID + 16 |
| IMU | HIPNUC `/dev/ttyUSB0` @ 921600，`5A A5 \| len \| crc16 \| 0x81 \| 104B` |
| 控制 | 物理 1000Hz；控制 `rate_hz/4`（250Hz）；推理 `dt × decimation`（默认 50Hz） |
| 动作 | `target = out × action_scale + default`，按 `kp/kd` 与力矩上限执行；越界关节按部署语义终止运行 |
| 摔倒 | `gravity_b.z > -0.5` 记录 fall 并终止 |
| 兜底失败 | 缺文件、SHA-256/维度/置换不符、算子不支持均须给出可执行提示；`--no-fallback` 下非 0 退出 |
| 未知量 | 电池 SOC/容量等 bundle 不提供的数据输出 `NaN` 或空数组，禁止编造 |

## 4 异常与降级

1. **资产缺失/被篡改**：拒绝使用并提示重新 `assets fetch`；不做静默替换。
2. **策略候选不可用**：按解析链尝试下一个候选；每次降级写 WARN 与原因；最终来源写入快照、bench 报告与录制头。
3. **关节越界**：`check_joint_limits` 与真机一致，直接中止场景而非钳位掩盖。
4. **ROS 桥未启动**：只警告并按周期重试，不导致仿真失败；topic 发现延迟属正常现象。
5. **Web 非法访问**：非 loopback 未带 token 拒绝启动/拒绝请求；资产路径必须命中清单，禁止目录穿越。
6. **`cmd_vel` 停滞**：最后一条命令保持有效（无 watchdog），需在文档明示。
7. **WSL2 无 vcan**：接口级联调转 Ubuntu 主机执行；本机以 PTY/TCP 和协议单测覆盖。

## 5 验收标准

- 静态检查：`cargo fmt --all -- --check`、`cargo clippy --workspace --all-targets -- -D warnings`（含 mujoco feature）、`pnpm -C web test/build/test:e2e` 全绿；CI 行覆盖率门槛 94%。
- 资产：`robospace doctor --strict` 通过；`assets fetch rpo` 后逐文件 SHA-256 校验通过；离线可运行。
- 物理：`sim run --scenario stand --backend mujoco --json` fixed-base 关节跟踪误差 < 0.05 rad；三种地形都能加载并输出接触点。
- 策略：`policy-stand` 跑满 20s 不摔；`stand-balance` ≥ 10s；不传 `--policy` 时 `walk-straight` 前进 ≥ 8m 且 `policy.source=official_fallback`；删除缓存模型后降级 `stand` 且提示可读；`--no-fallback` 同场景非 0 退出。
- 行走：`walk-turn` 偏航误差 < 0.15 rad/m；`motion-track` RMSE < 0.15 rad；`bench` 报表记录实际策略来源与 SHA-256 且通过 expectations；`replay --trace` 与原始运行逐 tick 一致。
- Web/桌面：`serve` 后 3D、板卡图、曲线、速度盘可用；WS 30Hz 且可重连；关节角两端一致；非 loopback 无 token 启动失败；桌面窗口可截图（见 `screenshots/`）。
- 接口级：Ubuntu 主机 `vcan` 与外部驱动联调通过；agent loopback 往返通过；PTY 输出合法 HIPNUC 帧。
- ROS：`zenoh-bridge-ros2dds` 启动后 `ros2 topic echo /odom` 有数据，`ros2 topic pub /cmd_vel` 可驱动机器人前进。

## 6 变更治理

- 需求变更先更新本文并通过人工评审，再更新 `task.md`，最后改代码与 README 双语文案。
- 新增参数必须标明来源（资产包字段、spec 字段或 CLI flag），不得引入无来源的「魔数调优」。
- 修改资产 commit、SHA-256 或策略解析链必须同步更新 README 的「参数与来源」「兜底策略与许可」两节、发布说明与 golden/e2e 测试。
- 任何涉及 `Snapshot` / `Command` / `SceneGraph` 的改动必须同步 Rust、Web、录制与 ROS 消费方，并以现有 e2e 套件验证。
