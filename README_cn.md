# robospace

RoboParty ROBOTO ORIGIN 的电路仿真与 MuJoCo 运动仿真。

主机进程跑 ngspice 网表和 MuJoCo 植物模型。运动程序跑在仿真 RDK X5 里：QEMU `virt` 上的 Ubuntu 22.04，带 `can0`–`can3` 和 HIPNUC 串口。主机不链接 ROS，也不跑 ONNX。它们留在客人机里，和真板一样。

[English](./README.md) · [简体中文](./README_cn.md)

## 默认跑什么

- 电气 / 电路：D-Robotics RDK X5 和 ROBOTO ORIGIN 三合一板同时展示。48 V 电池进三合一板，背面开关闭合，Type-C 5 V 进 RDK X5，USB2CAN 进 RDK 的一个 USB 3 口。这个网表里没有理想 5 V 源。
- 运动：ROBOTO ORIGIN，固定基座，23 个铰链来自 `rpo_description` 的 `mjcf/rpo.xml`，commit `9634c8b357255fac0e9f9ba5f0486ccb04cc7019`。
- 客人机还没发达妙 MIT 帧时，关节 PD 保持默认姿态。某个关节一旦收到 CAN 命令，就由板端程序接管。
- `can0` 左腿，`can1` 右腿加腰，`can2` 左臂，`can3` 右臂。[`configs/robots/roboto_origin.yaml`](configs/robots/roboto_origin.yaml) 列出每台电机的 CAN ID，Master ID = CAN ID + 16。命令按总线和 CAN ID 匹配。反馈回到该电机所在总线，帧 ID 为 Master ID。
- 仿真运行时，电路面板列出各板轨电压和连线电流。运动面板列出每台电机的总线、CAN ID、Master ID，以及实时位置、速度、力矩、所有者（`hold` 或 `board`），绕组绑定时还有绕组电流。

## 扩展电路

板卡是 YAML 模块。系统文件列出模块、理想馈电和连线。默认系统和 [`configs/examples/rdk_x5_tri_one.yaml`](configs/examples/rdk_x5_tri_one.yaml) 的接法是：

- 48 V 电池接到 `tri_one.xt60_in`
- `tri_one.usbc_5v` 接到 `rdk_x5.usbc_power`（理想 5 V 馈电去掉）
- 三合一板背面开关用一条闭合连线接通，5 V 和 XT30 才有输出
- `tri_one.usbc_can` 接到 `rdk_x5.usb3_1`，于是 `can0`–`can3` 从这块板引出。三合一板的 `can` 与 RDK X5 的 `guest.can` 都关联全部电机，两份映射必须一致。

同一个电源输入不能既被理想源喂、又被连线驱动。电源连线必须是 `power_out` 到 `power_in`，电压要相容。

## 命令

```bash
cargo build --release
./target/release/robospace doctor
./target/release/robospace elaborate
./target/release/robospace run --duration 2
./target/release/robospace serve --port 8770
```

网页在 `web/`。打开时是英文。页头左侧是 RoboFlare 标志和 RoboSpace，语言菜单可换成中文，选择记在浏览器里。构建一次后由 `serve` 托管：

```bash
npm --prefix web install
npm --prefix web run build
```

开发时 `npm --prefix web run dev` 把 `/api` 代理到 8770。

桌面应用是包住同一套界面的 Tauri 窗口。它在 `127.0.0.1` 上启动服务再打开页面：

```bash
cargo run -p robospace-desktop
```

安装包是 Ubuntu `.deb`、Windows `.msi` 和 macOS `.dmg`。在对应系统上打包：

```bash
cargo install tauri-cli --version "^2" --locked
cargo tauri build --config crates/desktop/tauri.conf.json
```

Ubuntu 需要 `libwebkit2gtk-4.1-dev`、`libgtk-3-dev` 和 `patchelf`。Windows 用 WebView2，macOS 用 WKWebView。`.msi` 和 `.dmg` 要在各自的系统上生成；配置里三个目标都列着。

模型和客人机镜像都是下载的，不放进仓库：

```bash
robospace assets fetch roboto-origin
robospace assets fetch boards
robospace board fetch
robospace board up
robospace board exec -- ./tools/start_robot.sh rpo default
```

设置了 `HTTPS_PROXY` 或 `HTTP_PROXY` 时，这些下载会走代理。回环地址不经过代理。

`board exec` 通过 SSH 进客人机。安装 `roboparty_deploy`、ROS 2 Humble 和策略权重的步骤与真 RDK X5 相同。cloud-init 会建好 `can0`–`can3` 和 `/dev/ttyUSB0`，并桥到主机。

客人机内核走到串口登录提示后，页面以 `ubuntu` 登录，电路面板里的控制台可以输入命令。点一下该区域即可打字，也可以在这个 shell 里启动运动程序。

## 主机需要的包

```bash
sudo apt install libngspice0 qemu-system-arm qemu-efi-aarch64 cloud-image-utils openssh-client
```

没有 libngspice 时网表仍能展开，植物模型仍能走；电压是空的，`doctor` 会说明。没有 QEMU 时，往 CAN 桥注入帧也能驱动关节。WSL2 常常没有 `vcan`；客人机中继走 TCP，程序打开的仍是 `can0`。

## 限制

- 不是地瓜派 6.1.83 实时内核，也不是 BPU 模型。客人机是通用 aarch64 Ubuntu。
- 电路是集总平均模型：电阻、绕组上的电感、理想源。没有开关级 MOSFET，也没有 PCB 铜箔。
- 电机绕组是可选 YAML。绕组绑到关节后，MuJoCo 力矩为 ngspice 算出的 `N · Kt · I`。默认网表不含绕组，关节力矩来自 CAN 命令或保持 PD。
- 描述包在缓存里时，三维视图按 MJCF 体坐标系绘制钉住的 STL 网格。缺失时仍是近似骨架，并会标明。
- `robospace assets fetch boards` 保存官方 RDK X5 和三合一板 PCB 模型。电路二维是板面俯视，三维是工作室光。有缓存时三维画出这些模型。RDK 的 STEP 里已有的插座不再叠盒子；HDMI、四个 USB 3 和三合一板上的接插件在该 STEP 里没有实体，仍画简易体。没有缓存时板体仍是盒子，接插件位置不变，并说明需要这条命令。电池继续用盒子。这些坐标是视图布置，不是制造尺寸。RDK X5 与三合一板之间的连线从接插件引出后，沿折线绕过板框。各条连线各走各的通道。图上不标注导线名称和电流，电流留在状态区。接插件名称紧邻各自接插件，并与该接插件对齐，间距均匀；两段文字会重叠时上下错开，长名称可以折成两行。
