# IP570 Profile 52 S2 四板实时优化

本分支的[实时优化说明](docs/LIVE52_RT.md)包含分链路构建、计算回归、额外交互时间预算和实机余量读取方法。[四板无电机实测](docs/LIVE52_BENCH.md)中，命令余量从基线的 1.583 ms 提高到全提速的 5.189 ms。[实驱启动与故障排查](docs/LIVE52_DRIVE.md)记录 PA5、母线采样和 READY 的现场检查方法。实驱已通过一轮 4,096 拍的配置为 `python tools/build_live52.py --links 7 --retry`，本轮最小命令余量为 4.126 ms。默认保留原通信速率。下方归档镜像属于原始基线。

本仓库的 `main` 提供实驱 Profile 52 S2。四块板分别负责网关调度、传感与电机执行，以及两方协议计算。G 启动时预装 **两拍**，材料池仍为 **四槽**。实驱使用 20 ms 周期，计划运行 4,096 拍。

| 板 | 职责 | Keil 工程 | 目标 |
| --- | --- | --- | --- |
| G | 网关、材料生成与补料调度 | [G.uvprojx](Gateway/G.uvprojx) | `Live52` |
| M | 传感器采样与电机执行 | [M.uvprojx](motor/USER/M.uvprojx) | `Live52` |
| P1 | 协议计算方 1 | [P1.uvprojx](P1/P1.uvprojx) | `Live52` |
| P2 | 协议计算方 2 | [P2.uvprojx](P2/P2.uvprojx) | `Live52` |

连接顺序为 M↔G、G↔P1、G↔P2 和 P1↔P2。源码内部的 `THREE_BOARD` 标识指 G、P1、P2 协议子系统。完整实驱原型还包括 M，四个工程都需参与构建。

[构建说明](docs/IP570_PROFILE52_S2.md) · [主控与底板原理图、芯片手册](docs/hardware/ip570/README.md)

[四板编译产物与 SHA-256 清单](firmware/live52-s2/README.md)
