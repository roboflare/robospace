# task.md

实施清单，对应 [requirements.md](requirements.md)。

## 工程约定

与 [README_cn.md](README_cn.md) 的「工程约定」一致：

- 主机不嵌入 ROS 或 ONNX。
- 网格和 Ubuntu 镜像不进 git。
- 电路数值要带 `source`。示意坐标不是制造尺寸。
- 电机使能后，板端 MIT 命令到达，内置 PD 不再抢该关节。
- `can0`–`can3` 的关节映射写在 RDK X5 的 `guest.can` 和三合一板的 `can`。命令按 `(channel, can_id)` 进关节，反馈回到该电机通道的 Master ID。

## 已落地

- [x] workspace：`spice` / `core` / `server` / `app` / `desktop`。FFI 只在 `spice`。
- [x] YAML：RDK X5、三合一板、48 V 电池、ROBOTO ORIGIN 运动配置、默认系统、互连示例、单独 RDK、开关断开示例。两块板的连接器各自成端口，坐标写在板面上。
- [x] 网表展开：馈电、buck、导线电阻、电流探针；电源规则校验。同一电源输入不能被喂两次，已有调压器或电源输入的轨不能再在 `power_out` 上加理想源，link id 必须唯一，Limits / Converter / Link 都带 `source`。
- [x] libngspice：`dlopen`、`ngSpice_Init_Sync`、工作点、外部电压源回调。
- [x] MuJoCo 后端（feature）和没有模型时的运动学积分。
- [x] 资产清单与 `assets fetch roboto-origin`、`assets fetch boards`（SHA-256，不入库）。
- [x] CAN / HIPNUC 桥，达妙 MIT 帧，板端命令接管关节。电机上电默认失能；使能后 MIT 才接管；失能回到 hold。`switched48` 掉到 0 V 时欠压。反馈帧头是 Master ID；D0 低 4 位按达妙协议截断。D6/D7 为热模型温度。
- [x] HiPNUC IMU 经 USB 接到 RDK `usb3_2`。主机从植物模型发出 HI91，500 Hz。`vin5v` 可读且为 0 V 时停发。电路模块和连线不变，电路 USB 旁标出 IMU 状态。运动 2D/3D 标出 IMU 并显示读数。
- [x] ROBOTO ORIGIN 头部外观 STL 与 V2.0 结构 STEP 挂在躯干上，23 个驱动关节不变。D435i 记在 RDK `usb3_3`，电路只在该 USB 标识连接状态。主机用射线出 480×270 Z16，页面预览，客人机在已有 ROS 2 时发布 `/camera/camera/depth/image_rect_raw`。
- [x] RDK X5 与三合一板把 `can0`–`can3` 关联到全部 23 个电机。ROBOTO ORIGIN 配置每台电机的 CAN ID 与 Master ID（Master ID = CAN ID + 16）。命令按总线和 CAN ID 解码，反馈回到该通道的 Master ID。
- [x] QEMU 客人机命令行、cloud-init、`board fetch|up|exec`。本机 QEMU 没有 `cortex-a55` 时改用 `cortex-a72`。`board up` 把云镜像 qcow2 扩到 16 GiB，客人机撑开 `/`。QEMU 挂上四块 Kvaser PCI CAN 控制器。cloud-init 安装 `linux-modules-extra` 后按 `can_bitrate` 拉起种类为 `can` 的 `can0`–`can3`，因此 `ip -details link show type can` 能列出它们；手柄中继按本机 `input_event` 写入 uinput；`robospace-guest.service` 在重启后再次拉起桥接。客人机 git 使用 HTTP/1.1，以便从 Gitee 克隆 `roboparty_deploy`。客人机关闭 unattended-upgrades 和 apt 每日定时器，避免客人机 `apt` 卡在 dpkg 锁上。cloud-init 写入 ROS 2 Humble 的 apt 源，客人机里可以 `apt install ros-humble-joy`。Start 会停掉仍占着云镜像的残留 QEMU。
- [x] axum：`/api/health`、`/api/session`、`/api/scene`、`/api/snapshot`、`/api/deck`、`/api/board`、`/api/joy`、`/api/depth`、`/api/assets/{*path}`、`/api/stream`。改写接口校验 `X-Robospace-Token`。桥接端口默认回环，bind 失败写入 doctor 和 health。
- [x] 手柄：客人机虚拟 Xbox 手柄，主机 TCP 8774 桥，网页 Gamepad API 与本机 `/dev/input/js*`。运动仍由客人机 `roboparty_deploy` 经 CAN 驱动。
- [x] Vue + Three：电路 2D/3D、运动 2D/3D、仿真板状态和串口。页头 Start / Stop 开关仿真板，Pause / Resume 暂停和继续植物模型与客人机。内核启动完成后串口进入 Ubuntu TTY，可输入常规命令或运行仿真程序，支持复制、粘贴、Tab 补全、方向键和 Ctrl+C。页面把客人机串口 TTY 设成控制台的行列数，`vi` 会在可见区域里画出文件。串口日志跟随最新输出滚到底。界面默认英文，可切换中文。电路 2D 是板面俯视，3D 是工作室光，两者用同一组坐标画接插件。有 STEP 时 3D 画官方 PCB；RDK 已有的插座不再叠盒子，HDMI、四个 USB 3 和三合一板接插件仍画简易体。没有 STEP 时板体是盒子，接插件位置不变。电源接插件旁显示该口所在轨的电压。电路 `USB3 2` 旁标出 IMU 连接状态。电路 `USB3 3` 旁标出 D435i 连接状态。运动 2D/3D 标出 IMU、头部和相机，运动面板显示 IMU 读数和深度预览。电路面板显示 SSH 地址和仿真板状态。RDK X5 与三合一板之间的连线用折线绕过板面，互不重叠，也不覆盖文字。接插件文字紧邻对应接插件，间距均匀，重叠时错开或折行。电机表列出总线、CAN ID、Master ID，以及实时位置、速度、力矩、所有者和绕组电流。ROBOTO ORIGIN 三维视图在每台电机上显示状态指示灯：失能红灯、使能绿灯、故障红灯闪烁。
- [x] Tauri 桌面壳：`robospace-desktop` 在本机 axum 上打开同一套界面。安装包目标是 Ubuntu `.deb`。
- [x] 容器：多阶段 `Dockerfile` 与 `docker-compose.yml`。镜像跑 `serve`、ngspice、MuJoCo 和 QEMU 客人机。缓存卷保存网格、STEP 和 Ubuntu 镜像。compose 默认把 8770 和 2222 绑在回环。
- [x] 架构图与数据流图：`arch.png` / `arch_cn.png`、`dataflow.png` / `dataflow_cn.png`。
- [x] 网页截图：`screenshots/01`–`05`，默认总览、电路 3D、运动 2D、中文界面、背面开关断开。
- [x] CI：fmt、clippy、串行单测、行覆盖率 100%、Web 构建、Playwright e2e、Linux 桌面编译、Docker 构建后 `/api/health` 为 ok。发布流水线产出带 `web/dist` 与 `configs` 的 CLI 归档、桌面安装包，并把 linux/amd64 镜像推到 DockerHub、GHCR 和 Quay。
- [x] 单测：默认网表、三合一板互连、错误连线、CAN 接管、QEMU 参数、MuJoCo 铰链。workspace 行覆盖率 100%。
- [x] e2e：默认系统、三合一示例、开关断开、单独 RDK、中英文、电路平移缩放、快照流、串口控制台、手柄说明、暂停继续和 HTTP API。

## 需要本机额外软件才能现场看的部分

- [ ] `apt install libngspice0` 之后，示例配置的导线电流非零。
- [x] `robospace assets fetch roboto-origin` 之后，用真实 `rpo.xml` 网格替换近似骨架。
- [ ] `robospace board fetch && robospace board up` 之后 SSH 进入 Ubuntu，再在客人机里安装并启动 `roboparty_deploy`。有客人机和已安装的部署树时，确认 `js0` 存在、`joy_session` 能打开设备。
- [ ] `docker compose up --build` 之后打开 `http://127.0.0.1:8770`，确认 `/api/health` 为健康。
