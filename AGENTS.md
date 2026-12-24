# AGENTS.md

工程入口。用户文档是 [README.md](README.md) 与 [README_cn.md](README_cn.md)，需求在 [requirements.md](requirements.md)，清单在 [task.md](task.md)。

## 布局

| 路径 | 内容 |
| --- | --- |
| `configs/default.yaml` | RDK X5 与三合一板一起展示，运动指向 ROBOTO ORIGIN |
| `configs/examples/rdk_x5_tri_one.yaml` | 电池、三合一板、RDK X5 的电源和 USB-CAN 互连 |
| `configs/boards/` | 板卡模块 |
| `configs/robots/roboto_origin.yaml` | 模型指针、PD 保持、CAN/IMU 端口、每台电机的 CAN ID 与 Master ID |
| `configs/guest/` | 客人机里的 vcan 与串口中继 |
| `crates/spice` | libngspice，唯一允许 unsafe 的 crate |
| `crates/core` | YAML、网表、MuJoCo/运动学、CAN、QEMU 计划 |
| `crates/server` | axum |
| `crates/app` | `robospace` 二进制 |
| `crates/desktop` | Tauri 桌面壳，`robospace-desktop`。窗口打开本机 axum |
| `web/` | Vue 3 + Three.js |

## 约定

- 主机不嵌入 ROS 或 ONNX。
- 网格和 Ubuntu 镜像不进 git。
- 电路数值要带 `source`。示意坐标不是制造尺寸。
- 板端 CAN 命令到达后，内置 PD 不再抢该关节。
- `can0`–`can3` 的关节映射写在 RDK X5 的 `guest.can` 和三合一板的 `can`。命令按 `(channel, can_id)` 进关节，反馈回到该电机通道的 Master ID。

```bash
cargo test -p robospace-core
cargo test -p robospace-core --features mujoco
cargo test --workspace -- --test-threads=1
cargo llvm-cov --workspace --all-features --fail-under-lines 100 -- --test-threads=1
cargo clippy --workspace --all-targets -- -D warnings
npm --prefix web run build
npm --prefix web run test:e2e
cargo run -p robospace-desktop
```
