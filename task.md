# task.md

实施清单，对应 [requirements.md](requirements.md)。

## 已落地

- [x] workspace：`spice` / `core` / `server` / `app`。FFI 只在 `spice`。
- [x] YAML：RDK X5、三合一板、48 V 电池、ROBOTO ORIGIN 运动配置、默认系统、互连示例。两块板的连接器各自成端口，坐标写在板面上。
- [x] 网表展开：馈电、buck、导线电阻、电流探针；电源规则校验。
- [x] libngspice：`dlopen`、`ngSpice_Init_Sync`、工作点、外部电压源回调。
- [x] MuJoCo 后端（feature）和没有模型时的运动学积分。
- [x] 资产清单与 `assets fetch roboto-origin`（SHA-256，不入库）。
- [x] CAN / HIPNUC 桥，达妙 MIT 帧，板端命令接管关节。
- [x] RDK X5 与三合一板把 `can0`–`can3` 关联到全部 23 个电机。ROBOTO ORIGIN 配置每台电机的 CAN ID 与 Master ID（Master ID = CAN ID + 16）。命令按总线和 CAN ID 解码，反馈回到该通道的 Master ID。
- [x] QEMU 客人机命令行、cloud-init、`board fetch|up|exec`。
- [x] axum：`/api/scene`、`/api/snapshot`、`/api/stream`、`/api/board`、`/api/assets`。
- [x] Vue + Three：电路 2D/3D、运动 2D/3D、仿真板状态和串口。内核启动完成后串口进入 Ubuntu 命令行，可输入命令或运行仿真程序。界面默认英文，可切换中文。电路 2D 是板面俯视，3D 是工作室光，两者用同一组坐标画接插件。有 STEP 时 3D 画官方 PCB；RDK 已有的插座不再叠盒子，HDMI、四个 USB 3 和三合一板接插件仍画简易体。没有 STEP 时板体是盒子，接插件位置不变。电路面板列出各板轨电压和连线电流。RDK X5 与三合一板之间的连线用折线绕过板面，互不重叠，也不覆盖文字。接插件文字紧邻对应接插件，间距均匀，重叠时错开或折行。电机表列出总线、CAN ID、Master ID，以及实时位置、速度、力矩、所有者和绕组电流。
- [x] Tauri 桌面壳：`robospace-desktop` 在本机 axum 上打开同一套界面。安装包目标是 Ubuntu `.deb`、Windows `.msi`、macOS `.dmg`。
- [x] 单测：默认网表、三合一板互连、错误连线、CAN 接管、QEMU 参数、MuJoCo 铰链。workspace 行覆盖率 100%。
- [x] e2e：默认系统、三合一示例、开关断开、单独 RDK、中英文、电路平移缩放、快照流和 HTTP API。

## 需要本机额外软件才能现场看的部分

- [ ] `apt install libngspice0` 之后，示例配置的导线电流非零。
- [x] `robospace assets fetch roboto-origin` 之后，用真实 `rpo.xml` 网格替换近似骨架。
- [ ] `robospace board fetch && robospace board up` 之后 SSH 进入 Ubuntu，再在客人机里安装并启动 `roboparty_deploy`。
