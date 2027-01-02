# AGENTS.md

工程入口。用户文档是 [README.md](README.md) 与 [README_cn.md](README_cn.md)，需求在 [requirements.md](requirements.md)，清单在 [task.md](task.md)，已交付能力在 [releasenotes.md](releasenotes.md) 与 [releasenotes_cn.md](releasenotes_cn.md)。架构图是 `arch.png` / `arch_cn.png`，数据流图是 `dataflow.png` / `dataflow_cn.png`，网页截图在 `screenshots/`。

## 布局

| 路径 | 内容 |
| --- | --- |
| `configs/default.yaml` | RDK X5 与三合一板一起展示，运动指向 ROBOTO ORIGIN |
| `configs/examples/rdk_x5_tri_one.yaml` | 电池、三合一板、RDK X5 的电源和 USB-CAN 互连 |
| `configs/examples/rdk_x5_only.yaml` | 单独的 RDK X5，5 V 由理想源馈电 |
| `configs/examples/tri_one_switch_open.yaml` | 三合一板背面开关断开，5 V 和 XT30 为 0 V |
| `configs/boards/` | 板卡模块 |
| `configs/robots/roboto_origin.yaml` | 模型指针、PD 保持、CAN/IMU/手柄端口、IMU 接到 RDK `usb3_2`、D435i 接到 RDK `usb3_3`、每台电机的 CAN ID 与 Master ID |
| `configs/robots/roboto_origin_visual.yaml` | 躯干上的头壳、V2.0 头部 STEP 和官方 D435i 安装位。不改钉住的 `rpo.xml` |
| `configs/guest/` | 客人机里的 CAN、串口中继、虚拟 Xbox 手柄与深度中继 |
| `crates/spice` | libngspice，唯一允许 unsafe 的 crate |
| `crates/core` | YAML、网表、MuJoCo/运动学、CAN、手柄、QEMU 计划 |
| `crates/server` | axum：`/api/health`、`/api/session`、`/api/scene`、`/api/snapshot`、`/api/deck`、`/api/board`、`/api/joy`、`/api/depth`、`/api/assets/{*path}`、`/api/stream` |
| `crates/app` | `robospace` 二进制：`run` / `serve` / `doctor` / `elaborate` / `assets fetch` / `board fetch\|up\|exec` |
| `crates/desktop` | Tauri 桌面壳，`robospace-desktop`。窗口打开本机 axum |
| `web/` | Vue 3 + Three.js。Playwright e2e 在 `web/e2e/` |
| `screenshots/` | 网页界面截图 |
| `Dockerfile` / `docker-compose.yml` | 多阶段镜像：Vue、`robospace serve`、libngspice、MuJoCo、QEMU 客人机。网格、STEP 和 Ubuntu 镜像留在缓存卷 |
| `.github/workflows/ci.yml` | fmt、clippy、串行单测、行覆盖率 100%、Web 构建、Playwright e2e、Linux 桌面编译、Docker health |
| `.github/workflows/release.yml` | CLI 归档、桌面安装包、DockerHub / GHCR / Quay linux/amd64 镜像 |

缓存不进 git：描述包在 `~/.cache/robospace/assets/roboto-origin/<commit 前 12 位>`，头壳和 V2.0 头部 STEP 在 `~/.cache/robospace/assets/roboto-origin/{appearance,hardware}`，板卡 STEP 在 `~/.cache/robospace/assets/boards`，客人机镜像和 SSH 钥匙在 `~/.cache/robospace/board`。

## 工程约定

与 [README_cn.md](README_cn.md) 的「工程约定」一致：

- 主机不嵌入 ROS 或 ONNX。
- 网格和 Ubuntu 镜像不进 git。
- 电路数值要带 `source`。示意坐标不是制造尺寸。
- 电机使能后，板端 MIT 命令到达，内置 PD 不再抢该关节。
- `can0`–`can3` 的关节映射写在 RDK X5 的 `guest.can` 和三合一板的 `can`。命令按 `(channel, can_id)` 进关节，反馈回到该电机通道的 Master ID。

PCB STEP 同样不进 git，也不打进容器镜像。CLI `serve` 默认听 `127.0.0.1:8770`。容器里听 `0.0.0.0`，compose 默认仍把宿主机端口绑在回环。下载走 `HTTPS_PROXY` / `HTTP_PROXY`。回环地址不经过代理。

```bash
cargo fmt --all -- --check
cargo test -p robospace-core
cargo test -p robospace-core --features mujoco
cargo test --workspace -- --test-threads=1
cargo llvm-cov --workspace --all-features --fail-under-lines 100 -- --test-threads=1
cargo clippy --workspace --all-targets -- -D warnings
npm --prefix web run build
npm --prefix web run test:e2e
cargo run -p robospace-desktop
docker compose up --build
```
