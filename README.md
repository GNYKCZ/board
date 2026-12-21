# IP570 Profile 52 S2 · RT07 单次重发基线

当前四板实驱基线为 **Live52RT07Retry**，标签为 `live52-rt07-retry`。直接编译下列 Keil 工程，或运行 `python tools/build_live52.py`。使用同一套 [G、M、P1、P2 实测 HEX 和校验清单](firmware/live52-rt07-retry/README.md)。旧版 [Live52 S2 镜像](firmware/live52-s2/README.md) 保留供回退。

G↔P1 为 1 Mbit/s，P1↔P2 和 G↔P2 为 4.5 MHz，M↔G 为 2.25 MHz。测量帧仅 CRC 失败时允许一次受时限约束的重发。使用公开测试种子，尚未加入主动篡改防护。

[实驱记录](docs/LIVE52_DRIVE.md)中，同版五次实驱有四次完成 4,096 拍，一次在第 11 拍超时停机，原因待查。最后三轮连续通过，最小命令余量 4.957 ms。另一次自然重发成功，余量 4.126 ms。以上为观测值。参见[计算与通信预算](docs/LIVE52_RT.md)和[无电机对照](docs/LIVE52_BENCH.md)。

四块板分别负责网关调度、传感与电机执行，以及两方协议计算。G 启动时预装 **两拍**，材料池仍为 **四槽**。实驱使用 20 ms 周期，计划运行 4,096 拍。

| 板 | 职责 | Keil 工程 | 目标 |
| --- | --- | --- | --- |
| G | 网关、材料生成与补料调度 | [G.uvprojx](Gateway/G.uvprojx) | `Live52RT07Retry` |
| M | 传感器采样与电机执行 | [M.uvprojx](motor/USER/M.uvprojx) | `Live52RT07Retry` |
| P1 | 协议计算方 1 | [P1.uvprojx](P1/P1.uvprojx) | `Live52RT07Retry` |
| P2 | 协议计算方 2 | [P2.uvprojx](P2/P2.uvprojx) | `Live52RT07Retry` |

连接顺序为 M↔G、G↔P1、G↔P2 和 P1↔P2。源码内部的 `THREE_BOARD` 标识指 G、P1、P2 协议子系统。完整实驱原型还包括 M，四个工程都需参与构建。

[构建说明](docs/IP570_PROFILE52_S2.md) · [主控与底板原理图、芯片手册](docs/hardware/ip570/README.md)
