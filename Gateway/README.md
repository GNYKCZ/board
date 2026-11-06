# G 网关工程

直接打开本目录的 `G.uvprojx`，选择唯一目标 `G`。程序入口为 `USER/main.c`，所有中断向量入口为 `USER/stm32f10x_it.c`。Keil 重新编译后生成 `Build/G.hex`，MAP 写入 `Listings/G.map`。MCU 为 STM32F103C8T6，Flash 64 KiB、RAM 20 KiB，使用 8 MHz HSE 和 72 MHz 系统时钟。启动文件预留 4 KiB 栈，堆为 0。

## 当前功能

已实现测量份额、双回执核对、Q32 输出重构、种子扩展、分步材料生成、USART2 DMA、SPI2 主机 DMA、两路业务适配、公开三板会话装载和冻结记录导出。保留已有 C API 名称，`ClientRound` 和 `client_dealer_*` 对应 G 的可信客户端职责。

默认上电自检后自动连接 P1、P2，组织板间握手和业务准备。全部准备好后等待 USART1 的 ASCII S，再运行 24 步；无需人工按顺序复位。材料核心每次主循环只推进一次 `client_dealer_poll`。本地公开回放和 8 组 dealer 自检仍可从配置单独启用。

默认配置的 PASS 表示 G 收到的 24 个实际输出全部匹配参考值、虚拟施加确认完成，并收到 P1 的终态通知 ACK。P1/P2 已接入 USART2/SPI2、同源会话及启动/终态处理。完整三板验收还要合并两板原始状态记录核对 120 个字段；三板均需重新编译同一批代码，旧两板镜像不能混用。操作见 [三板验收说明](../docs/G_THREE_BOARD_ACCEPTANCE.md)。

## 目录与职责

| 目录 | 内容 |
|---|---|
| USER | 唯一 main、全部中断入口、标准库配置、系统时钟 |
| APP | gateway 初始化与调度、session 绑定与启停、control_round 单轮数值与回执 |
| HARDWARE/BOARD | 时钟和外设初始化检查 |
| HARDWARE/USART2_P1 | PA2/PA3，250 kbaud，DMA RX Ch6／TX Ch7 |
| HARDWARE/USART1_DEBUG | PA9/PA10，115200、8N1，轮询接收命令和导出 |
| HARDWARE/SPI2_P2 | PB12～PB15，2.25 MHz、模式 0，DMA RX Ch4／TX Ch5，PA8 READY 输入 |
| HARDWARE/TIME | SysTick 毫秒时基及 TIM2 1 MHz 短时序计数 |
| PROTOCOL | 两条硬件链路适配、版本握手、定长帧 CRC、compact71、绑定与种子扩展 |
| MATERIAL | 域运算、固定维度材料类型、分步 dealer、四槽本地缓存与信用补货 |
| DIAGNOSTICS | 运行状态、首错、异常向量、测试计数、24 步 Q32 输出 |
| TEST | 公共数值向量、分步材料测试、可选 USART2 单链路测试 |
| CORE、STM32F10x_FWLib | 本工程的 CMSIS、启动文件和所用标准库 |
| CONFIG | 唯一功能配置及链接布局 |
| Build、Listings | Keil 自动生成的固件和报告 |

后续 SPI1_M 和 motor_link 在 M–G 联调阶段加入当前工程。

## 测试配置

修改 `CONFIG/gateway_config.h` 后 Rebuild。

| 配置 | 默认值 | 含义 |
|---|---|---|
| GW_TEST_PUBLIC_REPLAY | 0 | 上电运行 24 步本地公开数值回放 |
| GW_TEST_DEALER | 0 | 上电运行 8 组材料对拍 |
| GW_TEST_UART | 0 | 使用实际 USART2 DMA 驱动发 24 轮串口测试帧 |
| GW_TEST_THREE_BOARD | 1 | S 命令启动实际链路三板回放 |
| GW_ENABLE_USART1_DEBUG | 1 | USART1 命令及冻结记录导出 |
| GW_ENABLE_AUTO_PROGRESS | 1 | 阶段完成消息排队输出，一般状态限频 250 ms；设 0 保留手工命令 |

将某个测试设为 0，或注释它的定义，即可关闭。全部测试关闭后，G 完成初始化进入 GW_READY，等待可信会话装载。UART 测试单独启用，同时关闭前两个数值测试。

按本次需求启用独立 USART1。接线为 G PA9 TX → USB 转 TTL RX、G PA10 RX ← USB 转 TTL TX、共地，3.3 V 信号。若板载 USB 转 TTL 已连接 PA9/PA10，使用该通道，避免接入第二个 TX 驱动 PA10。USART1 无 DMA，不占用 SPI2 Ch4/5。全部三板测试模式和 USART1 都可单独关闭。

## 查看记录

可通过 SWD Watch 查看 `g_gateway_records` 和 `g_gateway_business_records`。三板成功时 status=3、first_error=0、public_completed=24、applied=24、generated=24、fragments_sent=96。状态编号为 BOOT=0、READY=1、TESTING=2、PASS=3、FAIL=4、RUNNING=5。

USART1 使用 115200、8N1，无流控。ASCII S 启动，d 读取简要状态，D 导出完整冻结二进制记录。测试运行期间 D 不返回半成品。完整导出与重新装载互斥。输出始终在主循环轮询，避免日志抢占 DMA。

自动提示 `INIT OK; AUTO CONNECT`、`P1 CONNECTION COMPLETE`、`P2 CONNECTION COMPLETE`、`P1-P2 HANDSHAKE COMPLETE`、`BUSINESS PREPARATION COMPLETE; READY; SEND S`、`REPLAY STARTED`、`REPLAY COMPLETE` 和 `RUN COMPLETE: PASS/FAIL`。每行带 G 前缀。阶段消息使用 32 槽队列（满时丢最旧项），一般状态限频 250 ms；主循环一次最多发送一个字节，无 DMA／中断打印。小写 d 保留旧五字段格式。

大写 D 启动有效导出后暂停自动文本，直至新的 S 或复位。更新后的 `collect_gateway_records.ps1` 会从可能残留的文字中查找二进制 magic，再提取 2191 B 包；额外保存 `g-serial.raw`。请使用配套新脚本。`check_gateway_console.py` 验证实际文字格式、导出排他和 PowerShell 对齐逻辑。时钟／时基尚未成功初始化时仍不能保证串口提示，CPU 异常停止也没有在本轮增加 crash 导出。

## USART2 接线

| G | 对端 P1 | 用途 |
|---|---|---|
| PA2 TX | PA3 RX | G 发送 |
| PA3 RX | PA2 TX | G 接收 |
| GND | GND | 共地 |

3.3 V 信号，250 kbaud、8N1。业务输入 43 B、输出 27 B，启动 v2 请求和回复均为 43 B。GPIO/DMA 初始化与业务回包收尾由同一驱动处理。

## 主机检查

在 E:\secure 运行 `python board/tests/check_gateway.py`。检查迁移后的公开回放、错误路径、8 组材料结果、主循环调度及正式业务流程，再按本工程源码列表检查 ARMCC 编译和链接。验证产物在 `board/tests/Build/Gateway`。Keil 和 FlyMCU 使用本目录正常编译出来的 `Build/G.hex`。

## 正式业务流程

业务 API 定义在 `APP/gateway.h`，其状态机由唯一主循环中的 `Gateway_Poll` 推进。硬件 ISR 只记录事实，链路适配器在主循环中交付完成事件。

可信主循环任务通过 `g_gateway_command` 提交 START、SAMPLE、TAKE_OUTPUT、APPLIED 或 STOP。先填写参数，最后将 state 置为 GW_COMMAND_PENDING；主循环执行后写入 result 并置 GW_COMMAND_DONE。一次保留一条命令，配置和驱动对象在命令完成前保持有效。这是程序内部的入口，后续 M 链路或会话装载模块在主循环中向它交付已校验事件。全部业务 API 均由该入口实际引用并保留在固件中。

1. 可信装载方调用 `Gateway_LoadSession`，提供身份、首步、允许步数、两方种子、测量份额种子、辅助随机源、输出范围和三类截止预算。每次新会话使用独立身份与种子，物理两板应处于匹配的已复位状态。没有内置生产种子或随机源替代品。
2. 两路 BIND 分别完成远端配置、角色、版本、首步与接收准备核对。BIND 是适配层的逻辑操作，其 32 B 返回值表示已核对的完整绑定摘要，线上初始化字节格式随实际适配实现。
3. 本地 dealer 分步生成材料，四个本地槽各保留一组 208 B 规范大端残基。启动检查 P2 空窗口，预装最多四组，每组四片、每片 71 B。只有信用反馈中的查询号、窗口基址和四槽位图与本地账本全部一致，已发送材料才进入可用库存。
4. 进入 GW_FLOW_READY 后，采样方调用 `Gateway_SubmitMeasurement`。P1 输入和 P2 许可同时排入各自链路，任一方先返回都可处理。P2 完整提交结果的正常事务完成后才推进远端库存账本，两份都通过后重构一次输出。
5. 使用者调用 `Gateway_TakeOutput` 取走一次输出，再调用 `Gateway_ConfirmApplied` 明确确认施加。等待期间拒绝下一步输入。三板虚拟执行器也走这个确认接口。拒绝或超时终止会话。
6. 确认后按水位补货，每轮最多补一组。水位不高于 2 且还有未来材料时，先查信用、发四片、再查信用确认，然后允许下一步。测量份额和未来材料在等待结果期间可提前准备。当前实现优先采用补货前后核对，查询次数高于旧基线，线时和实时裕度随实板适配再测。

采样、接收、输出交付及施加确认共享从 sample_ms 开始的固定单轮截止。运行期两轮之间的准备有独立预算，分片和查询不延长它。公开测试启动 BIND 允许长期等待，单阶段超时重试；READY 等 S 不使用运行期截止。计时采用无符号差值并支持 32 位 tick 绕回。超过允许步数后结束会话，不复用旧材料。

`PROTOCOL/gateway_link.h` 是异步适配边界。每个端口一次借出一笔稳定请求缓冲，带单调 token。适配器的 poll 获取请求并推进硬件，确认正常事务结束后调用 `Gateway_LinkComplete`。INPUT 操作包含 P1 的并发发请求和收回包，P2 的许可、读结果、材料和信用各有独立操作。绑定以外均使用现有帧及 CRC。

发生首错时，先进入故障态，调用适配器 stop 同步停止 DMA，再清理种子、dealer、缓存和借出缓冲。停止期间及停止后的迟到回调不能复活会话。上层保存诊断后可调用 `Gateway_StopSession` 关闭流程；新一轮装载仍需新的可信会话和远端重新就绪。

`g_gateway_business_records` 记录阶段、步号、双回执接收位图、材料生成数、分片数、信用查询数、确认施加数、最低远端库存、结果时间、下一步本地准备时间及首错现场。prepared_ms 表示 G 本地准入准备完成，远端后续前缀是否就绪仍由其实际协议约束。

主机业务测试从同一个 `Gateway_Poll` 入口运行 24 步。模拟两条链路交替先返回，用独立 Python oracle 对拍新生成的全部 24 组材料，并测试绑定错误、信用错基址/位图、短写、CRC、错步、重复忙帧、缺回包、缺执行确认、执行拒绝、随机源失败和陈旧 token。模拟结果用于软件流程验收。

## 三板实测准备与启动

G、P1、P2 已完成本轮公开会话的软件接入。两板现有唯一 main 运行新业务调度；P1 用 USART2，P2 用 SPI2，旧自动回放不再编入两板 Keil 工程。真实线缆与并发 DMA 尚需实板验收。

公开配置、两板矩阵和初态份额、两方种子摘要、24 步 U/V/W 和截断份额、辅助随机输入及预期结果均在 `TEST/three_session.json`。G 用 `three_session.inc`，P1/P2 用 `../Platform/peer_profile.inc` 中的同源数据。生成器为 `board/tests/export_gateway_session.py`。固定随机输入保留了旧公开测试的总截断掩码，使 24 步状态和输出可继续逐整数对拍；U/V/W 与新 dealer 种子对应。全部材料仅供公开测试。

`check_three_gateway.py` 编译 G 正式业务调度与实际 P1/P2 `peer_service.c`，通过模拟传输边界联动运行，验证 24 输出、120 字段、96 材料片和三份导出；并验证运行期材料 CRC 错误及输出丢失的有界失败，以及启动坏帧的恢复。外设寄存器模型另测实际 USART2、SPI2 主从驱动和 SPI1 新构建分支；真实电气波形、IRQ 延迟与 DMA 并发仍需上板验收。

| G | P2 | 用途 |
|---|---|---|
| PB12 | PB12 | CS/NSS，空闲高 |
| PB13 | PB13 | SCK，空闲低 |
| PB14 | PB14 | MISO |
| PB15 | PB15 | MOSI |
| PA8 | PA8 | P2 READY，P2 初始化低，G 输入下拉 |
| GND | GND | 共地 |

SPI2 使用 2.25 MHz，8 位，MSB，模式 0。P2 装好 RX/TX DMA 才能置 READY 高；NSS 下降后撤销，保持可观察的低窗口，再为下一笔重新置高。启动 v2 有类型、标识、序号，因此初次接入允许 READY 已为高。G 使用 2 μs CS 建立保护，最终值随实测校验。G 与 P1、P2 分别连接两条业务链路，P1–P2 原有 SPI1 及 READY 保持专用。三板只共地，独立供电时不并联电源输出。

G 的 READY 已于 2026-11-05 改为 PA8，使用 EXTI8 / EXTI9_5。`CONFIG/gateway_config.h` 的 `GW_P2_READY_PIN_NUMBER=8U` 为默认；设成 `0U` 并 Rebuild 可保留旧 PA0 接线，GPIO、EXTI 和 handler 会同时切换。两种配置均有驱动回归和 ARM 中断向量检查。仅改接线而不重新编译／烧录不生效。P2 仍输出 PA8，无需随此修改；PA8 此后不用于 G 的 MCO、TIM1_CH1 或 USART1 同步时钟。

匹配固件烧录后，三板任意先后上电，G 自动连接和准备。看到 READY 后发 S 开始，不再使用发 S 后复位两板的旧流程。准备期单板复位会重新连接；开始运行后故障停止本轮并保留记录。下一轮复位三板，顺序不限。

启动协议、预算、屏幕含义和测试证据见 [启动 v2 规范](../docs/STARTUP_V2.md)。旧启动 v1 的 BOOT_READY/HELLO/ACK 不再用于实际启动。运行期 P2 的 19/31/35/71 B 及 P1 的 43/27 B 帧不变。

BKP DR1～DR3 由启动代号使用，NRST 后递增，不写 Flash。若 G 单独断电连备份域也丢失，则从仍在线的 P 板获知旧代号并重新协商。该代号不提供身份认证，也不代替生产秘密会话所需的新种子。公开测试配置不可用于私有数据。
