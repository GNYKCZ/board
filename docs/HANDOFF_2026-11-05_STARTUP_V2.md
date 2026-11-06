# G / P1 / P2 移植与自动启动交接

交接时间：2026-11-05 20:00，UTC+8。工作目录 E:\secure。此文件供新对话先读，再根据新的实物记录推进；不要恢复旧的“发 S 后依次复位 P2/P1”启动规则。

## 当前任务和结论

用户已经授权完成启动重构：三板可以间隔上电或复位，G 主动连接 P1、再连接 P2，组织 P1↔P2 握手，再做业务准备。G 串口逐条报告英文里程碑。全部准备完成后 S 仅负责开始公开回放。

代码已实现，主机实际 C owner 对拍、故障测试、ARM 编译和资源检查通过。**启动 v2 尚未完成实板验收。** 不把模型时间当成 MCU 实测，不宣称稳定 25 ms，不接电机。下一步是用户在三个原工程各自 Rebuild、烧录新镜像并按本文件操作。

## 用户偏好和约束

- 用户自行用 Keil 编译，通过 FlyMCU 烧录；不要额外生成 fix 工程、临时测试 main 或自动烧录 HEX。
- 每板保留现有唯一工程和 main，在正式架构中实现测试。main 首行记录最后修改时间。
- client 已废弃，G 使用 Gateway；电机主控 M 和 G–M 通信、牛顿／电压到 PWM 转换均未纳入本阶段。
- 原计算核心、128 位域、固定点 Q16 测量和 Q32 输出配置继续使用；不改模数、不截掉随机份额高字节。
- 不增加 RTOS。IRQ 只处理硬件事实，业务和日志在主循环推进。
- 不因预计风险反复要求用户确认；已授权的移植和必要验证可继续执行。
- E:\secure 本身没有 Git 仓库。本任务无需操作 secure_pid_hvac 子仓库；其 AGENTS.md 只在该子树适用。没有适用的 board AGENTS.md。未使用额外 skill 或子代理。

## 工程入口

| 板 | Keil 工程（唯一目标） | 唯一入口 |
|---|---|---|
| G | E:\secure\board\Gateway\G.uvprojx，G | Gateway/USER/main.c |
| P1 | E:\secure\board\P1\P1.uvprojx，P1 | P1/Source/main.c |
| P2 | E:\secure\board\P2\P2.uvprojx，P2 | P2/Source/main.c |

ARM Compiler 5、MicroLIB、STM32F103C8T6，8 MHz HSE，SYSCLK/PCLK2 72 MHz，PCLK1 36 MHz。64 KiB Flash、20 KiB RAM。三板栈均 4096 B。测试工具仅生成 tests/Build 下的主机程序／AXF／MAP／BIN，没有生成新的供烧录 HEX，也没有操作实物烧录。

当前默认 ARM -O1 链接结果（RAM 含 4 KiB 栈）：

| 板 | ROM B | RAM B | 已知静态调用深度 B |
|---|---:|---:|---:|
| G | 32080 | 11400 | 1216 |
| P1 | 30060 | 15744 | 824 |
| P2 | 32220 | 16080 | 1512 |

均通过已知深度再加 1024 B 预算门禁。间接调用、中断和实物栈峰值仍未完整测得；Keil 不同优化选项会改变数值。

## 硬件接线与资源

3.3 V 信号，各板共地。独立供电时不并联电源输出。保持现有实物接线，启动 v2 没有要求换引脚。

| 链路 | 连接 |
|---|---|
| G→P1 USART2 | G PA2 TX → P1 PA3 RX |
| P1→G USART2 | P1 PA2 TX → G PA3 RX |
| G–P2 SPI2 | 两端 PB12 CS、PB13 SCK、PB14 MISO、PB15 MOSI 分别同名连接 |
| G–P2 READY | P2 PA8 输出 → G PA8 输入（默认已改成 PA8，别用旧 PA0） |
| P1–P2 SPI1 重映射 | 两端 PA15 CS、PB3 SCK、PB4 MISO、PB5 MOSI 同名连接 |
| P1–P2 READY | P2 PB0 输出 → P1 PB0 输入 |
| 各板电脑诊断 | USART1 PA9 TX、PA10 RX、GND，115200 8N1，无流控 |
| 两块 OLED | 六针软件 SPI：PB8 SCL、PB9 SDA、PA0 RES、PA1 D/C、3.3 V、GND |

G–P1 250000 baud；G–P2 SPI2 2.25 MHz 模式 0；P1–P2 SPI1 1.125 MHz 模式 0。P2 OLED 已恢复，与 SPI2 不冲突。不要把 OLED 的 SCL/SDA 当成四针 I²C 接法。

DMA1：G SPI2 Ch4/5、USART2 Ch6/7；P1 SPI1 Ch2/3、USART2 Ch6/7；P2 SPI1 Ch2/3、SPI2 Ch4/5。USART1 诊断均不用 DMA。P2 EXTI15_10 共享入口分别处理 PA15 和 PB12。

G READY 由 Gateway/CONFIG/gateway_config.h 的 GW_P2_READY_PIN_NUMBER=8U 配置，可编译改回 0U；不能只换线不换固件。两种配置均有驱动和向量检查。

G BKP DR1～DR3 现在保留给启动代号，不写 Flash。G 单独丢失备份域时会通过在线 P 板协商更高代号；该代号不构成认证或生产会话随机数。

## 现在如何复位、如何运行

1. 三板都烧录这一批启动 v2 源码。不能与旧 BOOT_READY/HELLO/ACK 固件混用。
2. 三板任意先后上电／复位，彼此可有时间差。建议打开 G 串口后复位 G，便于看到完整提示，但不是协议对复位顺序的要求。
3. 若从旧运行中开始下一轮，先保存记录，再把三块板都复位一次；顺序不限。只复位 G，而 P1/P2 留在运行或 PASS/FAIL 终态，不承诺自动恢复，因为两板必须保留旧记录供导出。
4. 等 G 显示 BUSINESS PREPARATION COMPLETE; READY; SEND S。
5. 发送一次大写 ASCII S。无需再复位 P1/P2。未准备好发 S 会拒绝，不排队开始。
6. 若 S 被接受后发现对端刚复位，会取消这次开始请求并重新准备；新 READY 后需要再发 S。
7. 回放开始后不要复位。任何一板复位属于运行故障，不能续用旧材料继续算。
8. 结束后保持供电、不复位，关掉占用串口的助手，导出三份记录，再决定下一轮复位。

初始化缺板可以等超过 30 秒。单次请求 500 ms、失败后间隔 250 ms；单启动阶段 30 秒无进展就重新连接，不把系统永久锁死。READY 双板检查阶段预算 3 秒，完成一轮后约 500 ms 再检查。运行期仍用原来的截止和故障退出。

G 自动文字示例：

```text
G INIT OK; AUTO CONNECT; READY=PA8 SPI2=2250000
G CONNECTING P1
G P1 CONNECTION COMPLETE
G CONNECTING P2
G P2 CONNECTION COMPLETE
G P1-P2 HANDSHAKE COMPLETE
G BUSINESS PREPARATION COMPLETE; READY; SEND S
G START ACCEPTED; CHECKING LINKS
G REPLAY STARTED
G REPLAY COMPLETE
G RUN COMPLETE: PASS
```

中途失败显示 RUN COMPLETE: FAIL，一般状态行包含错误码。重试显示 STARTUP RETRY; WAITING FOR BOARDS。里程碑用有界队列保留，实际逐字节输出；一般状态限频 250 ms。不是无限日志，终端最好从上电开始保存文字。

两屏 WAIT 的编号已经变了：000 等 G，001 连接 G 完成，002 板间握手中，003 板间握手成功，004 业务准备中，005 首步前缀就绪。005 不等于 G 四槽预装完成，最终看 G READY。RUN 表示本板收到首步输入／许可。OLED 每 2 ms 最多一个字节，刷新约半秒，短暂状态可能合并。

## 启动 v2 的关键设计

- P1/P2 上电先被动等待，不再自动做 SPI1 HELLO／前缀，也不因 G 晚上电报 400。
- G 顺序 CONNECT P1、CONNECT P2；随后先通知 P2 从机、再通知 P1 主机握手。查询到双方 PEER_OK 才报告握手完成。
- 接着通知两方 PREPARE，装载运行时并生成首步前缀；查询到两方 PREPARED 才完成业务 BIND。
- G 在 BIND 结束后生成材料并预装 P2 四槽、核对信用，然后等 S。S 后再检查两板，成功才发布首步输入／许可。
- 启动请求与回复统一 43 B，有版本、命令、角色、序号、64 位启动代号、16 B 指纹、状态、错误和 CRC。详见 STARTUP_V2.md。
- SPI 每笔都发送有效请求，返回预装的上一次响应；G 按关联序号检查，重复同请求安全。刚复位的 P2 可以回复 WAIT，不再把“读 ACK 的零占位数据”误认成 HELLO 后退出。
- SPI1 启动 HELLO 由 44 B 改成 52 B，多了双方必须一致的启动代号。普通周期板间帧不变。
- 初次连接允许 P2 READY 已高，不再要求用户人为复位制造低→高；CS、READY 撤销、末字节和 DMA 校验保留。
- 启动期通信故障可以重新准备；首步输入／许可之后严格失败退出、保留记录，不自动重放。
- 这仍是固定公开测试会话，固定种子／公开状态快照不得用于生产私有计算。启动代号不等于新秘密种子。

## 本轮修改位置

固件：

- Gateway/PROTOCOL/session_wire.c、.h：新增启动 v2 帧编解码；旧 v1 helper 保留历史引用，实际适配器不再调用。
- Gateway/PROTOCOL/hardware_links.c、.h：顺序连接、重试、幂等查询、SPI 流水回复关联、READY 健康检查和启动代号协商。
- Platform/peer_service.c、.h：P1/P2 等待 G、启动命令、板间代号核对、延后业务初始化、启动期恢复，新增 boot_state/boot_error RAM 诊断。
- Platform/peer_spi2.c、.h：PeerSPI2_Listen，在接收命令的同笔 SPI DMA 中返回预装回复。
- Gateway/APP/gateway.c、.h：上电触发准备、BIND 可等待、BIND 结束后才生成材料。
- Gateway/TEST/three_board_test.c、.h：Prepare 和 Start 分离；READY 后 S，首步前重新连接，运行后失败冻结。
- Gateway/DIAGNOSTICS/records.c、.h：主循环阶段事件队列；二进制记录格式和长度不变。
- Gateway/HARDWARE/USART1_DEBUG/usart1_debug.c：英文里程碑，一般状态、d/D 导出兼容。
- Gateway/HARDWARE/BOARD/board.c：BKP 启动计数。
- 三板现有 main.c：说明及最后修改时间；P1/P2 显示新的 WAIT 状态。

测试：新增 tests/check_startup_v2.py；修改 tests/check_three_gateway.py、peer_service_host.c、gateway_peer_model.c、gateway_adapter_host.c、gateway_console_host.c、peer_spi2_io_host.c。文档更新 Gateway/P1/P2 README、docs/G_THREE_BOARD_ACCEPTANCE.md，新增 docs/STARTUP_V2.md 和此交接文件。未新增 Keil 目标／固件入口，计算核心和运行期数值协议没有更改。

## 已运行的检查与证据

以下均通过，不能当成实板测试：

- check_startup_v2.py：十个案例，每个恢复后均要求 24 输出、120 字段和三包联合通过：G/P1/P2 分别 0/40/70 秒上电；P 板先上电而 G 70 秒后上电；丢请求与确认；P2 握手中复位；P1 准备中复位；READY 后复位 P2；READY 后复位 G；G 备份域丢失；延迟重复 CONNECT；READY 等 65 秒后 S。
- check_three_gateway.py：三份实际 C owner，正常和异步调度均通过 24 输出／120 字段／96 片材料；材料 CRC 错和丢输出令三方失败且可导出；启动单次 manifest 坏帧重试恢复。
- check_gateway.py：数值、材料、业务 12 类故障、实际适配器、导出、UART/SPI 寄存器、G 五种 ARM 配置均通过。
- check_peer_build.py：P1/P2 实际 Keil 源集合 ARM 链接、唯一 main、真实向量、Flash/RAM、4 KiB 栈及调用深度预算通过，无编译警告。
- check_peer_spi2.py：实际 P2 SPI2 寄存器模型，包括 43 B 启动监听、CS、最后 RXNE、短／多读、DMA／SPI 错、迟到 IRQ。
- check_gateway_console.py：实际串口格式代码的所有里程碑、d/D、导出排他、自动文字开关和真实 PowerShell 分包读入均通过。

证据：tests/Build/three_gateway/startup-v2/<案例>/summary.json；tests/Build/three_gateway/summary.json；tests/Build/three_gateway/slow-schedule/summary.json；tests/Build/peers/build-summary.json；tests/Build/Gateway/{default,normal,self,uart_debug,ready_pa0} 下 MAP／HTM。

不要再为了重复证明相同结果无休止加测；新故障或代码修改再针对性验证。

## 最近一次实物记录及其含义

board/results/three-003-g 和 three-002-peers 被用户覆盖保存，最近导出约 2026-11-05 18:36，**属于启动 v2 之前**。

- P1 first_error=400，count=0。
- P2 first_error=300，count=0。
- G first_error=103、business_error=3、fault_phase=BIND、pending_mask=3、count=0、generated=4、fragments=0、credit_queries=0。
- 三包 CRC／固定配置匹配校验通过，但整体验收不通过。
- 用户不发 S 时两屏从旧 WAIT 000 到旧 WAIT 004，证明那次 P1↔P2 HELLO 和首步前缀完成。旧 WAIT 004 的含义和现在不同！
- 用户旧操作“复位 G→S→复位 P2/P1”可使 G 的 ACK 读取阶段碰上 P2 复位。实际 C 主机复现过 P2 将旧零占位读数据当新 HELLO，报 300。完整实物因果未证明：同模型若 G 正常完成错误读取会报 102，实物为 103。
- 旧版 P2 300 还有 HELLO 长度／CRC／指纹失败等可能；不能认定所有硬件已排除。新方案针对阶段错位和操作顺序脆弱进行了重构。
- 更早已确认 P2 原 1 KiB 栈小于 Keil 已知 1432 B 调用深度，三板已扩为 4 KiB。旧错误 10 与栈覆盖可能相关；不能当成本轮所有错误的唯一根因。

历史报告 docs/STARTUP_HANDSHAKE_RESET_AUDIT.md 和 THREE_BOARD_DIAGNOSTICS_AUDIT.md 是当时审查，优先以 STARTUP_V2.md 为当前启动契约。

## 端口、导出和下一步

此前 G=COM13（CH340），P1=COM10、P2=COM12（CH9102）；可能随插拔变化，需要核实。曾有两个 FlyMCU 进程占用串口，出现 Open 函数不正确／访问拒绝／端口不存在，不能与板上协议故障混为一谈。不要自动杀进程或复位以免丢记录。

命令示例（换成当前真实端口，新目录必须不存在）：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File E:\secure\board\tests\collect_gateway_records.ps1 -Port COM13 -OutPath E:\secure\board\results\startup-v2-001-g
powershell -NoProfile -ExecutionPolicy Bypass -File E:\secure\board\tests\collect_usb_records.ps1 -P1 COM10 -P2 COM12 -KeilBuild -OutPath E:\secure\board\results\startup-v2-001-peers
python E:\secure\board\tests\verify_three_gateway_records.py --g E:\secure\board\results\startup-v2-001-g-capture\g-original.packet --p1 E:\secure\board\results\startup-v2-001-peers-capture\p1-usb.packet --p2 E:\secure\board\results\startup-v2-001-peers-capture\p2-usb.packet --out E:\secure\board\results\startup-v2-001-combined
```

G 包 2191 B，P1/P2 各 2447 B。使用当前 G 采集脚本，可跳过自动文本寻找 GDUMP001，并保存 g-serial.raw。终态 D 可重复导出；启动期未冻结 D 不返回半成品，需先保存终端文字。若一直 WAIT，先看最后阶段、接线及 RAM 的 boot_state/boot_error，不让用户等冻结导出。

下一步优先实物验收：

1. 同批 Rebuild／烧录三板，打开 G 串口；先正常上电等待 READY、S、导出联合对拍。
2. 正常通过后再做间隔上电和启动中单板复位，每次保存 G 文字、屏幕状态和终态三包。用新目录区分，不覆盖旧证据。
3. 若故障，先报告实际最后阶段和记录证据；重点查新增 G–P2 READY PA8、PB12 CS、PB15 MOSI、PB14 MISO 和共地，同时核对镜像确实更新。
4. 模型已覆盖流程，尚未覆盖真实信号完整性、上电悬空／反向供电、SPI 首字节、电平边沿、IRQ/DMA 仲裁延迟及实际栈峰值。CS 从端上拉等实物要求仍见验收接线卡。
5. 功能通过后再量采样到输出、下一步准备、最慢耗时和长期误码；当前不能声称满足稳定 20/25 ms 或真实倒立摆控制稳定性。
