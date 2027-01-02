# requirements.md

robospace 需求。范围是电路仿真、MuJoCo 运动，以及在仿真 RDK X5 Ubuntu 上运行 ROBOTO ORIGIN 运动程序。用户文档是 [README.md](README.md) 与 [README_cn.md](README_cn.md)，清单在 [task.md](task.md)。网页截图在 [`screenshots/`](screenshots/)。

## 工程约定

与 [README_cn.md](README_cn.md) 的「工程约定」一致：

- 主机不嵌入 ROS 或 ONNX。
- 网格和 Ubuntu 镜像不进 git。
- 电路数值要带 `source`。示意坐标不是制造尺寸。
- 电机使能后，板端 MIT 命令到达，内置 PD 不再抢该关节。
- `can0`–`can3` 的关节映射写在 RDK X5 的 `guest.can` 和三合一板的 `can`。命令按 `(channel, can_id)` 进关节，反馈回到该电机通道的 Master ID。

## 功能

| 编号 | 需求 |
| --- | --- |
| FR-01 | 默认系统同时展示 RDK X5 和 ROBOTO ORIGIN 三合一板。YAML 按连接器给出端口、功耗和板面坐标。单独的 RDK X5 在没有上游板时，5 V 入口由理想源馈电。 |
| FR-02 | 电路模块可叠加。连线把 `power_out` 接到 `power_in`，中间是导线电阻；数据连线把 USB 接到 USB。同一电源输入不能被喂两次。已有调压器或电源输入的轨，不能再在对应 `power_out` 上加理想源。电压不符、悬空输入、未知端口都拒绝启动。 |
| FR-03 | 默认把 ROBOTO ORIGIN 三合一板接到 RDK X5：48 V 进 XT60，背面开关闭合后 Type-C 5 V 进 RDK，USB2CAN 进 RDK 的一个 USB 3 口。接上之后理想 5 V 源消失。开关断开时 5 V 和 XT30 没有电压。 |
| FR-04 | 网表交给系统里的 libngspice 做工作点。库缺失时运动仍可跑，`doctor` 说明电压不可用。 |
| FR-05 | 运动默认是 ROBOTO ORIGIN。结构用 `rpo_description` commit `9634c8b357255fac0e9f9ba5f0486ccb04cc7019` 的 `mjcf/rpo.xml`，逐文件 SHA-256，不把网格写进仓库。钉住的 MJCF 仍是无头 23 自由度。头部外观来自 `rpo_appearance` V1.0 的头前、头后和脖子 STL，结构参考来自 `rpo_hardware` V2.0 的头上、头下 STEP。这些文件由 `assets fetch roboto-origin` 拉取，挂在 `torso_link` 上，不改 `rpo.xml` 的 SHA-256。示意安装坐标不是制造尺寸。 |
| FR-06 | 物理后端是 MuJoCo，固定基座。模型不在缓存里时用同名关节的运动学积分，并标明不是网格。 |
| FR-07 | 运动程序跑在 QEMU `virt` 的 aarch64 Ubuntu 22.04 上。客人机看到 `can0`–`can3`、YAML 波特率 921600 的 HIPNUC 串口（主机每 2 ms 发出一帧 HI91），以及虚拟 Xbox 手柄。HiPNUC IMU 经 USB 接到 RDK X5 的 `usb3_2`；USB2CAN 仍走 `usb3_1`。可选 Intel RealSense D435i 记在 RDK `usb3_3`。电路场景不增加相机模块、相机盒子或相机 USB 折线。电路场景不增加 IMU 模块或连线。植物模型运行时，主机从 MuJoCo `base_link` 上的 IMU 传感器取样；没有网格时静止，陀螺为 0，加速度为 1 G，四元数为单位四元数。RDK `vin5v` 可读且为 0 V 时停发 HI91，快照 IMU 为 unpowered；电压未知时继续发。主机不嵌入 ROS 或 ONNX。Ubuntu 云镜像虚拟盘是 2.2 GiB；`board up` 把它扩到 16 GiB，客人机撑开 `/`，以便安装 ROS 2 Humble 和 `roboparty_deploy`。客人机 git 使用 HTTP/1.1，以便 `git clone https://gitee.com/bangeek/roboparty_deploy.git` 成功；Gitee 在客户端声明 HTTP/2 时返回 400。客人机关闭 unattended-upgrades 和 apt 每日定时器，客人机里的 `apt` 不会因 `/var/lib/dpkg/lock-frontend` 被占用而失败。cloud-init 写入 ROS 2 Humble 的 apt 源，因此 `sudo apt install -y ros-humble-joy` 能找到软件包。Start 会停掉仍占着云镜像的残留 QEMU，避免 `qemu-img info` 因写锁失败。QEMU 挂上四块 Kvaser PCI CAN 控制器。云镜像的 `linux-modules` 不含 `kvaser_pci`；客人机安装当前内核的 `linux-modules-extra` 后按 `can_bitrate` 拉起种类为 `can` 的 `can0`–`can3`。`ip -details link show type can` 与 `ip -details -statistics link show type can` 列出这四个接口。手柄中继按本机 `input_event` 写入 uinput。重启后桥接再次起来。启动 `./tools/start_robot.sh` 后，接到操作者电脑上的 XInput 手柄按官方流程操作：X 使能、A 复位、B 推理、Y 切换 cmd_vel、LB/RB 切策略/动作、右摇杆平移、LT/RT 转向。网页用 Gamepad API 上报；本机若有 `/dev/input/js*` 且页面未在上报，主机直接读。主机不透传 USB RealSense。深度走主机 TCP 8775，客人机已安装 ROS 2 时发布 `/camera/camera/depth/image_rect_raw`，编码 16UC1，分辨率 480×270。无 MuJoCo 或网格未齐时深度不可用，`doctor` 和 `/api/health` 写明。暂停时深度也停。`vin5v` 为 0 时相机掉电并停止出图。 |
| FR-08 | 电机上电默认失能。使能后的达妙 MIT 命令才独占对应关节。失能后该关节回到内置 PD。在此之前内置 PD 保持默认姿态。三合一板 `switched48` 电压已知且掉到 0 V 时，电机报欠压。 |
| FR-09 | 可选绕组把关节力矩改成 `N·Kt·I`。默认配置不含绕组。 |
| FR-10 | Web 同时给出电路 2D/3D 和运动 2D/3D，并显示仿真板开关机、串口尾部和 SSH 地址。内核启动完成后，串口进入 Ubuntu TTY，可输入常规命令或运行仿真程序，支持复制、粘贴、Tab 补全、方向键和 Ctrl+C。界面默认英文。页头左侧是 RoboFlare 标志和 RoboSpace，语言下拉框不带“语言”二字，选择记在浏览器里。页头右侧用 Start / Stop 切换仿真板，并用 Pause / Resume 暂停和继续电路与运动。暂停时仿真时间停住，客人机也停住；继续后从暂停处接着跑。电路 2D 是板面俯视，3D 是工作室光，两者用同一组板面坐标画接插件。RDK X5 与三合一板之间的连线用折线绕过板面，不从板上穿过。各条连线互不重叠，也不覆盖接插件文字。导线上不标注名称和电流。接插件文字紧邻对应接插件，并与该接插件在水平或竖直方向对齐，保持均匀间距，彼此不重叠；挤在一起时上下错开，长名称可以折成两行。电源接插件旁的电压按该口所在轨读取。电路 2D/3D 在 RDK `usb3_2` 旁标出 IMU 连接状态，写法与电源口旁电压相同；不画 IMU 盒子。电路 2D/3D 在 RDK `usb3_3` 旁标出 D435i 连接状态：在线、掉电或无模型；不画相机模块。运动 2D/3D 在 IMU 安装位置画出标记和姿态轴，运动面板显示角速度、加速度和四元数。运动 2D/3D 画出头部和 D435i。运动面板显示深度预览和相机状态。有网格时 IMU 落在 `base_link`，近似骨架时落在 `pelvis`。电路面板显示 SSH 地址和仿真板状态。电路 3D 在缓存齐全时画 RDK X5 和三合一板的官方 PCB 模型；RDK 的 STEP 里已有的插座不再叠盒子，HDMI 和四个 USB 3 仍画简易体。三合一板的 STEP 是裸板，接插件仍画简易体。缺失 STEP 时板体仍是盒子，接插件位置不变。电池没有公开模型，继续用盒子。运动面板列出每台电机的总线、CAN ID、Master ID，以及实时位置、速度、力矩、所有者和绕组电流。ROBOTO ORIGIN 三维视图在每台电机上显示状态指示灯：失能红灯、使能绿灯、故障红灯闪烁。运动面板显示手柄是否连接、来源和官方按键说明；未检测到手柄时提示把 XInput 手柄接到操作者电脑，并先拨动摇杆、按 LT/RT 清死区。不做屏幕虚拟手柄。 |
| FR-11 | RDK X5 与三合一板把 `can0`–`can3` 关联到 ROBOTO ORIGIN 全部 23 个电机。默认 `can0` 左腿，`can1` 右腿加腰，`can2` 左臂，`can3` 右臂。USB-CAN 接到三合一板时用这块板的映射，否则用 RDK 的映射。两份映射必须一致，缺关节、重复关节或未知关节都拒绝启动。 |
| FR-12 | ROBOTO ORIGIN 为每台电机配置 CAN ID 和 Master ID，且 Master ID = CAN ID + 16。默认左腿 1–6，右腿 7–12，腰 13，左臂 14–18，右臂 19–23。命令按 `(channel, can_id)` 进关节；反馈回到该电机所在通道，帧 ID 为 Master ID。同一条 CAN 上 CAN ID 与 Master ID 各自唯一，且 Master ID 不得等于同通道任一 CAN ID。Master ID 范围为 1..=0x7FF。达妙反馈帧 D0 低 4 位是 CAN ID 的低半字节，电机 16–23 会与 0–7 重叠；身份以帧头 Master ID 为准。反馈帧 D6/D7 为 MOS 与转子温度，空闲约 35 °C，力矩增大时上升。 |
| FR-13 | 桌面应用是 Tauri 系统 WebView。`robospace-desktop` 在本机 axum 上打开同一套 Vue 界面。安装包目标是 Ubuntu `.deb`。 |
| FR-14 | CLI 提供 `run`、`serve`、`doctor`、`elaborate`、`assets fetch roboto-origin\|boards`、`board fetch\|up\|exec`。`serve` 默认听 `127.0.0.1:8770`。CAN、IMU、手柄和深度桥默认绑回环，可用 `--bridge-host` 改地址。`/api/health` 报告植物模型、电路后端、仿真板和 ngspice；网表解算失败时 `ok` 为 false。`GET /api/session` 给出改写令牌。`GET /api/depth` 给出最新 480×270 Z16 深度帧，快照 JSON 不含整帧。`POST /api/board` 与 `POST /api/joy` 需要 `X-Robospace-Token`。`POST /api/board` 接受 `up` / `down` / `pause` / `resume` / `exec` / 串口。`POST /api/joy` 接收一帧手柄。`doctor` 报告手柄桥端口、深度桥端口、深度相机状态、未匹配 CAN 帧和桥接 bind 失败。`board exec` 透传远端退出码，参数按 shell 引用拼接。客人机串口日志跟随最新输出滚到底。页面控制台按 TTY 处理 ANSI 输出。没有物理手柄时仿真照常运行。 |
| FR-15 | 容器镜像构建 Vue 与 `robospace`，运行时带 libngspice、MuJoCo 和 QEMU 客人机。compose 服务名与镜像名都是 `roboflare/robospace`。网格、STEP 和 Ubuntu 镜像留在 `~/.cache/robospace` 对应的缓存卷。compose 默认把 8770 和客人机 SSH 2222 绑在宿主机回环。发布时同一镜像推到 DockerHub、GHCR 和 Quay，标签含版本与 `latest`，并做 `/api/health` 冒烟。 |

## 明确不做

- 不仿真地瓜派原厂实时内核，不做 BPU 周期级模型。
- 不做开关级功率级，不做 PCB 走线。
- 主机不链接 ROS 2，不跑 ONNX。部署树装在客人机里。
- 主机不跑 `joy_node`，不发 `/cmd_vel`，不解析策略。不把 USB 手柄透传进 QEMU 或容器。电机使能和推理状态机仍由客人机里的官方程序响应手柄。
- 桌面应用是 Tauri 系统 WebView（Ubuntu WebKitGTK），不是 egui。窗口打开本机 axum 上的同一套 Vue 界面。
- 不做录制、bench、真机 agent。
- 容器镜像不内置网格、PCB STEP 和 Ubuntu 云镜像。

## 验收

- 默认 deck 含 RDK X5、三合一板和 48 V 电池；含 Type-C 导线，不含 `vfeed_rdk_x5`；USB-CAN 出现在场景里，不出现在网表器件里。
- 单独的 RDK X5 配置含理想 5 V 馈电，不含三合一板节点。
- 示例 deck 含 Type-C 导线，不含 `vfeed_rdk_x5`；USB-CAN 出现在场景里，不出现在网表器件里。
- 重复馈电、电压不符、悬空 `power_in`、未知关节名都报错。在已有 buck 的 `tri_one.usbc_5v` 上再加理想 5 V 源也报错。
- 上电后 23 台电机均为失能。未使能时注入达妙位置命令，膝关节仍保持，所有者仍是 `hold`。使能后再注入该命令，膝关节离开保持角，该关节所有者变为 `board`，指示为使能，其他关节仍是 `hold`。失能后该关节回到 `hold`。
- 默认场景列出 23 台电机的总线、CAN ID 和 Master ID。右膝在 `can1`、CAN ID 10 上使能并收到命令后离开保持角；同一 ID 发在 `can0` 上不接管该关节。反馈帧走该电机的通道，ID 为 Master ID，ERR 反映失能、使能或欠压。
- 开关断开且 `switched48` 电压可读时，23 台电机欠压。单独 RDK 或电压未知时不报欠压。
- 打开 MuJoCo feature 时，23 铰链的最小模型能在力矩下离开初始角。默认 ROBOTO ORIGIN 打开后，膝关节保持在默认姿态附近，不落到 `-0.2` rad 限位。
- 有 libngspice 时，示例里 RDK 的 5 V 电流来自三合一板那根导线。
- 有 QEMU 和镜像时，`board up` 的命令行是 `virt` + 配置的 CPU + SSH 转发，并挂上四块 `kvaser_pci`。配置写 `cortex-a55`；本机 QEMU 没有这个型号时改用 `cortex-a72`。启动前把小于 16 GiB 的客人机 qcow2 扩到 16 GiB。完整 SSH 登录依赖镜像，不作为无网络单测门槛。客人机起来后，`ip -details link show type can` 和 `ip -details -statistics link show type can` 列出 `can0`–`can3`。
- 默认界面是英文。切换到中文后，电路、运动和仿真板文案变为中文，刷新后仍保持。页头按钮是 Start / Pause，中文是启动 / 暂停。Pause 之后快照 `paused` 为真且 `t` 不再增加；Resume 之后 `t` 继续增加。
- 客人机串口出现登录提示后，页面控制台进入 Ubuntu TTY，可以输入常规命令，并支持复制和粘贴。
- 默认界面电源接插件旁显示对应轨电压。电路模块仍是电池、三合一板和 RDK X5。`USB3 2` 旁显示 IMU 状态。`USB3 3` 旁显示 D435i 状态。运动 2D 出现 `IMU` 标记、头部一段和 D435i 标记，运动面板出现 IMU 读数和深度预览。有 libngspice 时这些电压非空。快照仍携带 RDK X5 的 `vin5v`、三合一板的 `bat48` / `rail5v`，以及 `typec_5v` 连线电流。电机表 23 行含实时位置和所有者 `hold`；右膝使能并收到命令后该行变为 `board`。默认三维视图 23 台电机指示灯为红；开关断开且电压可读时为红灯闪烁。
- 两块板的每个连接器都出现在场景里。默认 deck 的背面开关闭合，Type-C 仍是 5 V，USB-CAN 接到 `usb3_1`。开关断开的示例里 5 V 和 XT30 轨是 0 V。`typec_5v`、`usb_can` 和 `battery_xt60` 的折线离开接插件后不穿过板面，彼此不重叠，也不压住文字。电路图上不出现 `battery_xt60`、`typec_5v`、`rear_switch`、`usb_can` 及其电流；这些电流留在快照里。接插件文字紧邻各自接插件，间距均匀，文字框互不重叠。`XT30 CAN0`–`CAN3`、`TF card` 和 `USB3 1` 与各自接插件对齐。
- `assets fetch boards` 之后，电路 3D 使用官方 RDK X5 与三合一板 STEP。RDK 已有的插座不再叠盒子；HDMI 和四个 USB 3 以及三合一板上的接插件仍画简易体。文件不在缓存里时板体仍是盒子，接插件仍在，并说明需要这条命令。坐标是视图布置，不是制造公差。
- 默认运动面板出现手柄按键说明。`POST /api/joy` 被接受后，快照里手柄来源为 `page`。超过约 2 s 没有新帧时，轴和键回到空闲。
- 默认快照相机 USB 为 `usb3_3`，关节仍为 23。`GET /api/depth` 返回状态字段。开关断开且 `vin5v` 为 0 时相机为 unpowered。
- `cargo test --workspace -- --test-threads=1` 通过。`cargo llvm-cov --workspace --all-features --fail-under-lines 100 -- --test-threads=1` 要求每一行都被执行。`npm --prefix web run test:e2e` 覆盖默认系统、三合一示例、开关断开、单独 RDK、中英文、电路平移缩放、快照流、串口控制台、手柄接口和 HTTP API。
- 客人机串口有新输出时，页面日志滚到最底。
- 有 Docker 时，`docker compose up --build` 之后 `GET /api/health` 返回 `ok`。缓存卷保存描述包、STEP 和 Ubuntu 镜像。
