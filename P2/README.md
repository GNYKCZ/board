# P2

打开 P2.uvprojx，使用 ARM Compiler 5 和 MicroLIB。目标 F103C8T6，标准库 V3.5.0，外部 8 MHz 晶振，系统 72 MHz。

2026-11-05：启动文件栈由 1 KiB 扩至 4 KiB，覆盖已确认超过原预留的初始化调用链；main 修改时间同步更新。需要在此工程 Rebuild 并烧录新 HEX，原错误 10 是否消失仍须实物确认。栈配置及验证见 [三板验收说明](../docs/G_THREE_BOARD_ACCEPTANCE.md)。

启动 v2：上电等待 G；G 建立两路连接后通知板间握手及业务准备。不再自行交换首步前缀，也不因 G 晚上电直接报 400。WAIT 000～005 见 [启动规范](../docs/STARTUP_V2.md)。

唯一入口是 `Source/main.c`：初始化、自检后运行 `PeerService_Init/Poll`。旧自动两板回放已从此工程移除。计算核心和四槽材料池保留；业务口改为 SPI2 从机：PB12 NSS、PB13 SCK、PB14 MISO、PB15 MOSI，PA8 READY，模式 0、2.25 MHz，DMA RX Ch4 / TX Ch5。I²C1 不初始化。

板间 SPI1 从机使用 PA15 NSS、PB3 SCK、PB4 MISO、PB5 MOSI，PB0 输出 READY，DMA Ch2/3。共享 EXTI15_10 入口分别处理 SPI1 NSS 与 SPI2 NSS，允许两项同时挂起。

业务调度是 `../Platform/peer_service.c`，SPI2 实际驱动是 `../Platform/peer_spi2.c`，全部 IRQ 在 `Source/stm32f10x_it.c`。OLED 已恢复：PB8 SCL、PB9 SDA、PA0 RES、PA1 D/C，3.3 V 和 GND；使用现有六针软件 SPI 屏，和 SPI2／PA8 不冲突。显示本板 WAIT/RUN 及 PASS/FAIL 错误码，每 2 ms 最多发送一个状态栏字节。USART1 PA9/PA10 仍仅在终态开启，115200 轮询导出 2447 B 冻结记录，无 DMA。

当前预装的是三板无电机公开测试会话，含公开状态对拍，不能用于私有数据。接线、启动、导出与验收见 [三板验收说明](../docs/G_THREE_BOARD_ACCEPTANCE.md)。
