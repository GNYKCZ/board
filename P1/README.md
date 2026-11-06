# P1

打开 P1.uvprojx，使用 ARM Compiler 5 和 MicroLIB。目标 F103C8T6，标准库 V3.5.0，外部 8 MHz 晶振，系统 72 MHz。

2026-11-05：启动文件栈由 1 KiB 扩至 4 KiB；main 修改时间同步更新。需要在此工程 Rebuild 并烧录新 HEX，旧镜像不会自行改变。栈配置及验证见 [三板验收说明](../docs/G_THREE_BOARD_ACCEPTANCE.md)。

启动 v2：上电等待 G；G 建立两路连接后通知板间握手及业务准备。不再自行交换首步前缀，也不因 G 晚上电直接报 400。WAIT 000～005 见 [启动规范](../docs/STARTUP_V2.md)。

唯一入口是 `Source/main.c`：初始化、自检后运行 `PeerService_Init/Poll`。旧自动两板回放已从此工程移除。计算内核、状态记录与板间 SPI1 保留；业务口改为 USART2 PA2/PA3，250 kbaud、8N1，DMA RX Ch6 / TX Ch7。发结果之前就预装下一帧接收，结果仍以 USART TC 确认发完才推进计算步号。

SPI1 主机使用 PA15 CS、PB3 SCK、PB4 MISO、PB5 MOSI，PB0 接 P2 READY，DMA Ch2/3，1.125 MHz。六针 OLED 保持软件 SPI：PB8 SCL、PB9 SDA、PA0 RES、PA1 D/C；显示板号、WAIT 阶段、RUN 已交付步数和终态 PASS/FAIL 错误码。状态栏每 2 ms 最多输出一个字节，完整更新约半秒；中间状态合并。

正式业务收发由 `../Platform/peer_service.c` 调度，资源初始化为 `Source/board.c` → `../Platform/peer_board.c`，全部 IRQ 在 `Source/stm32f10x_it.c`。USART1 PA9/PA10 仅在终态开启，115200 轮询导出 2447 B 冻结记录，无 DMA。

当前预装的是三板无电机公开测试会话，含公开状态对拍，不能用于私有数据。接线、启动、导出与验收见 [三板验收说明](../docs/G_THREE_BOARD_ACCEPTANCE.md)。
