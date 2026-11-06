# 板级通信接入

`board_transport.c` 由两个 SPL 工程按角色编译。上电先完成原资源检查和 OLED 自检，再安装 IRQ 并进入 `Transport_Poll`。正常构建的会话 owner 尚待接入。独立 `--two-board-test` 构建已装载公开测试会话并自动回放，见 [快速操作](../TWO_BOARD_QUICKSTART.md)。

| 链路 | 启动接口 | 完成条件 |
|---|---|---|
| P1 UART 收 | `Transport_ClientReceive` | 约定字节数 DMA 完成。部分帧出现 IDLE、额外字节或外设错误则故障。 |
| P1 UART 发 | `Transport_ClientSend` | DMA 数据全部送入 USART 后，硬件 TC 表示最后停止位发完。 |
| P1 SPI 主机 | `Transport_SPI_Arm` | 等 P2 READY 后拉低 CS，收发 DMA 都完成且 TXE／BSY 满足条件，再拉高 CS，并确认 READY 已下降。下降沿锁存避免漏掉短脉冲。 |
| P2 SPI 从机 | `Transport_SPI_Arm` | 先装双 DMA 再置 READY。CS 上升后检查计数和错误，再交付。结束判断采用 CS，避免依赖从机 BSY。 |
| P2 I²C 收 | `Transport_ClientReceive(72, timeout)` | 在 STOP 处冻结 DMA、处理最后待收字节，校验事务长度 19–71 B，交协议层进一步校验类型长度和 CRC。 |
| P2 I²C 发 | `Transport_ClientSend` | 前 N−2 B 整块 DMA，排空到 BTF 后最后两字节各一笔 DMA。最后正常 NACK 且 BUSY 清除后交付。提前 NACK 或最后字节仍被 ACK 均故障。 |

调用方将发送字节写入 `g_client_tx` 或 `g_spi_tx`，在 IDLE 时 Arm。SPI 事务长度由双方预先约定，发送 dummy 也需填好。DONE 时可读取接收数组和 transferred，再调用 `Transport_Release`。DMA 拥有缓冲时调用方不得修改。FAULT 关闭全部链路，新会话前由调度器重置协议并重新初始化外设。驱动使用无符号毫秒差处理超时，调用方提供包含等待对方在内的有效上限。

P2 客户端收发按独立 STOP 事务安排，调用方须提前选择收或发。收到信用查询后先交 `p2_client_receive`，借用其 31 B 状态帧复制到 TX，正常发送结束后再调用 `p2_client_read_end`。结果读同理使用 35 B 帧，只有真实完成才能推进。当前接口暂不覆盖任意方向的未预告读取、重复 START、部署初始化和自动恢复。客户端与调度器须遵守该事务约定，实机需要验证 NACK 后总线释放、STOP 最后字节和超长事务。

I²C 35 B 结果当前使用 3 次 DMA 完成事件和至多 2 次 BTF 事件，前 33 B 整块搬运。它保留两个尾字节的确认，避免整帧 DMA 提前装入 DR／移位寄存器后把短读误判为完整读取。额外 ISR 时间和尾部拉伸另计。300 kHz 预算须以实际 SCL 和最坏服务间隔验收，当前从机初始化参数仍是 100 kHz。实测步骤与低扰动计时方案见 [两板实测方案](../TWO_BOARD_TEST_PLAN.md)。

`tests/check_transport.py` 用生产驱动和 RAM 寄存器替身验证正常结束、提前 CS、短读、超长写、DMA 错误、串口边界、超时绕回和 READY 脉冲。此测试不模拟电气、硬件寄存器的清标志副作用或总线仲裁。运行 Keil 构建与 `verify_build.py` 另外核验启动向量确实指向新处理函数。

寄存器流程依据 [ST RM0008](https://www.st.com/resource/en/reference_manual/cd00171190.pdf) 的 DMA、USART、SPI、I²C 章节及 [ES096](https://www.st.com/resource/en/errata_sheet/es096-stm32f101x8b-stm32f102x8b-and-stm32f103x8b-mediumdensity-device-limitations-stmicroelectronics.pdf)。
