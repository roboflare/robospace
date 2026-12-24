# requirements.md

robospace 需求。范围是电路仿真、MuJoCo 运动，以及在仿真 RDK X5 Ubuntu 上运行 ROBOTO ORIGIN 运动程序。

## 功能

| 编号 | 需求 |
| --- | --- |
| FR-01 | 默认系统同时展示 RDK X5 和 ROBOTO ORIGIN 三合一板。YAML 按连接器给出端口、功耗和板面坐标。单独的 RDK X5 在没有上游板时，5 V 入口由理想源馈电。 |
| FR-02 | 电路模块可叠加。连线把 `power_out` 接到 `power_in`，中间是导线电阻；数据连线把 USB 接到 USB。同一电源输入不能被喂两次。电压不符、悬空输入、未知端口都拒绝启动。 |
| FR-03 | 默认把 ROBOTO ORIGIN 三合一板接到 RDK X5：48 V 进 XT60，背面开关闭合后 Type-C 5 V 进 RDK，USB2CAN 进 RDK 的一个 USB 3 口。接上之后理想 5 V 源消失。开关断开时 5 V 和 XT30 没有电压。 |
| FR-04 | 网表交给系统里的 libngspice 做工作点。库缺失时运动仍可跑，`doctor` 说明电压不可用。 |
| FR-05 | 运动默认是 ROBOTO ORIGIN。结构用 `rpo_description` commit `9634c8b357255fac0e9f9ba5f0486ccb04cc7019` 的 `mjcf/rpo.xml`，逐文件 SHA-256，不把网格写进仓库。 |
| FR-06 | 物理后端是 MuJoCo，固定基座。模型不在缓存里时用同名关节的运动学积分，并标明不是网格。 |
| FR-07 | 运动程序跑在 QEMU `virt` 的 aarch64 Ubuntu 22.04 上。客人机看到 `can0`–`can3` 和 921600 的 HIPNUC 帧。主机不嵌入 ROS 或 ONNX。 |
| FR-08 | 板端 CAN 命令到达后独占对应关节。在此之前内置 PD 保持默认姿态。 |
| FR-09 | 可选绕组把关节力矩改成 `N·Kt·I`。默认配置不含绕组。 |
| FR-10 | Web 同时给出电路 2D/3D 和运动 2D/3D，并显示仿真板开关机、串口尾部和 SSH 地址。内核启动完成后，串口进入 Ubuntu 命令行，可输入命令或运行仿真程序。界面默认英文。页头左侧是 RoboFlare 标志和 RoboSpace，语言下拉框不带“语言”二字，选择记在浏览器里。页头右侧用一个按钮切换仿真板启动和关闭。电路 2D 是板面俯视，3D 是工作室光，两者用同一组板面坐标画接插件。RDK X5 与三合一板之间的连线用折线绕过板面，不从板上穿过。各条连线互不重叠，也不覆盖接插件文字。导线上不标注名称和电流。接插件文字紧邻对应接插件，并与该接插件在水平或竖直方向对齐，保持均匀间距，彼此不重叠；挤在一起时上下错开，长名称可以折成两行。电路面板列出各板轨电压和连线电流；电源接插件旁的电压按该口所在轨读取。电路 3D 在缓存齐全时画 RDK X5 和三合一板的官方 PCB 模型；RDK 的 STEP 里已有的插座不再叠盒子，HDMI 和四个 USB 3 仍画简易体。三合一板的 STEP 是裸板，接插件仍画简易体。缺失 STEP 时板体仍是盒子，接插件位置不变。电池没有公开模型，继续用盒子。运动面板列出每台电机的总线、CAN ID、Master ID，以及实时位置、速度、力矩、所有者和绕组电流。 |
| FR-11 | RDK X5 与三合一板把 `can0`–`can3` 关联到 ROBOTO ORIGIN 全部 23 个电机。默认 `can0` 左腿，`can1` 右腿加腰，`can2` 左臂，`can3` 右臂。USB-CAN 接到三合一板时用这块板的映射，否则用 RDK 的映射。两份映射必须一致，缺关节、重复关节或未知关节都拒绝启动。 |
| FR-12 | ROBOTO ORIGIN 为每台电机配置 CAN ID 和 Master ID，且 Master ID = CAN ID + 16。默认左腿 1–6，右腿 7–12，腰 13，左臂 14–18，右臂 19–23。命令按 `(channel, can_id)` 进关节；反馈回到该电机所在通道，帧 ID 为 Master ID。同一条 CAN 上 CAN ID 与 Master ID 各自唯一。 |

## 明确不做

- 不仿真地瓜派原厂实时内核，不做 BPU 周期级模型。
- 不做开关级功率级，不做 PCB 走线。
- 主机不链接 ROS 2，不跑 ONNX。部署树装在客人机里。
- 桌面应用是 Tauri 系统 WebView（Ubuntu WebKitGTK、Windows WebView2、macOS WKWebView），不是 egui。窗口打开本机 axum 上的同一套 Vue 界面。
- 不做录制、bench、真机 agent。

## 验收

- 默认 deck 含 RDK X5、三合一板和 48 V 电池；含 Type-C 导线，不含 `vfeed_rdk_x5`；USB-CAN 出现在场景里，不出现在网表器件里。
- 单独的 RDK X5 配置含理想 5 V 馈电，不含三合一板节点。
- 示例 deck 含 Type-C 导线，不含 `vfeed_rdk_x5`；USB-CAN 出现在场景里，不出现在网表器件里。
- 重复馈电、电压不符、悬空 `power_in`、未知关节名都报错。
- 注入一帧达妙位置命令后，膝关节离开保持角，且该关节所有者变为 `board`，其他关节仍是 `hold`。
- 默认场景列出 23 台电机的总线、CAN ID 和 Master ID。右膝在 `can1`、CAN ID 10 上收到命令后离开保持角；同一 ID 发在 `can0` 上不接管该关节。反馈帧走该电机的通道，ID 为 Master ID。
- 打开 MuJoCo feature 时，23 铰链的最小模型能在力矩下离开初始角。
- 有 libngspice 时，示例里 RDK 的 5 V 电流来自三合一板那根导线。
- 有 QEMU 和镜像时，`board up` 的命令行是 `virt` + 配置的 CPU + SSH 转发。配置写 `cortex-a55`；本机 QEMU 没有这个型号时改用 `cortex-a72`。完整 SSH 登录依赖镜像，不作为无网络单测门槛。
- 默认界面是英文。切换到中文后，电路、运动和仿真板文案变为中文，刷新后仍保持。
- 客人机串口出现登录提示后，页面控制台进入 Ubuntu 命令行，可以输入命令。
- 默认界面电路状态区列出 RDK X5 的 `vin5v`、三合一板的 `bat48` / `rail5v`，以及 `typec_5v` 连线电流。有 libngspice 时这些电压和电流非空。电机表 23 行含实时位置和所有者 `hold`；右膝收到命令后该行变为 `board`。
- 两块板的每个连接器都出现在场景里。默认 deck 的背面开关闭合，Type-C 仍是 5 V，USB-CAN 接到 `usb3_1`。开关断开的示例里 5 V 和 XT30 轨是 0 V。`typec_5v`、`usb_can` 和 `battery_xt60` 的折线离开接插件后不穿过板面，彼此不重叠，也不压住文字。电路图上不出现 `battery_xt60`、`typec_5v`、`rear_switch`、`usb_can` 及其电流；这些电流留在状态区。接插件文字紧邻各自接插件，间距均匀，文字框互不重叠。`XT30 CAN0`–`CAN3`、`TF card` 和 `USB3 1` 与各自接插件对齐。
- `assets fetch boards` 之后，电路 3D 使用官方 RDK X5 与三合一板 STEP。RDK 已有的插座不再叠盒子；HDMI 和四个 USB 3 以及三合一板上的接插件仍画简易体。文件不在缓存里时板体仍是盒子，接插件仍在，并说明需要这条命令。坐标是视图布置，不是制造公差。
