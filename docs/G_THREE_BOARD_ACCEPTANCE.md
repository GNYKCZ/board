# G / P1 / P2 无电机公开试验

更新：2026-11-05，启动协议 v2。当前完成三板软件接入与主机验证，尚未完成新接线的实物验收。M 与电机不参与本轮，G 使用 24 步公开测量并虚拟确认施加。

## 工程入口与实施范围

| 板 | 唯一 Keil 工程 | 唯一入口 | Keil 输出 |
|---|---|---|---|
| G | `board/Gateway/G.uvprojx`，目标 G | `USER/main.c` | `Build/G.hex` |
| P1 | `board/P1/P1.uvprojx`，目标 P1 | `Source/main.c` | `Build/P1.hex` |
| P2 | `board/P2/P2.uvprojx`，目标 P2 | `Source/main.c` | `Build/P2.hex` |

均使用 ARM Compiler 5、MicroLIB、8 MHz HSE、72 MHz SYSCLK、64 KiB Flash / 20 KiB RAM。直接在原工程中 Rebuild；没有新增链路测试 main 或 Keil 目标。旧 `Platform/two_board_test.c` 不再编入这两份工程，历史主机回归仍可独立引用它。

2026-11-05 栈配置修正：G 从 2 KiB、P1/P2 从 1 KiB 统一扩至 **4 KiB**。原 P2 的 Keil 已知调用深度为 1432 B，原 1 KiB 预留不足；新配置需要分别 Rebuild／烧录三板。扩栈不修改握手或数值流程，初始化错误及绑定结果仍以新一轮实物记录确认。

P1/P2 的 `main` 做初始化、自检、调用 `PeerService_Init/Poll` 和有界的状态栏更新。IRQ 只处理寄存器、DMA、片选和计数；HMAC、解析、计算、材料池和记录均由主循环推进。有立即可执行的工作时继续轮询，空闲时等待中断。

`Platform/peer_board.c` 负责两板资源初始化和读回自检；`peer_service.c` 负责业务状态；`peer_spi2.c` 负责 P2 SPI2 事务；`peer_export.c` 负责终态串口导出。P1 复用 G 已测试的 USART2 驱动与帧封装，计算仍使用 `Common` 中原有核心。

当前会话只允许一次公开 24 步试验；初始化配置预置固件，握手核对指纹。它还不是任意真实会话的在线装载实现。公开测试为核对状态而额外交换两板状态／输出份额，固定种子和记录也都是公开的；真实私有会话必须换掉公开装载与状态对拍，不能直接使用这个测试配置。

## 接线及资源

断电接线。确认信号为 3.3 V，共地，线尽量短并配地线。独立供电时不并联各板电源输出。

| 链路 | 主端 | 从端 | 说明 |
|---|---|---|---|
| G→P1 TX | G PA2 | P1 PA3 | USART2，250000、8N1 |
| P1→G TX | P1 PA2 | G PA3 | 交叉接线 |
| G–P2 CS | G PB12 | P2 PB12 | 空闲高；建议从端外部上拉以覆盖主端复位 |
| G–P2 SCK | G PB13 | P2 PB13 | SPI2，2.25 MHz，模式 0 |
| G–P2 MISO | G PB14 | P2 PB14 | P2 输出 |
| G–P2 MOSI | G PB15 | P2 PB15 | G 输出 |
| G–P2 READY | G PA8 输入 | P2 PA8 输出 | P2 初始化低；G 输入下拉 |
| P1–P2 CS | P1 PA15 | P2 PA15 | 保留已通过的 SPI1 接线 |
| P1–P2 SCK | P1 PB3 | P2 PB3 | 1.125 MHz，模式 0 |
| P1–P2 MISO | P1 PB4 | P2 PB4 | P2 输出 |
| P1–P2 MOSI | P1 PB5 | P2 PB5 | P1 输出 |
| P1–P2 READY | P1 PB0 输入 | P2 PB0 输出 | 保留原接线 |

USART1 PA9 TX / PA10 RX / GND 是各板连接电脑的独立诊断口，115200、8N1，无 DMA。板载 Type-C 转串口若已连接 PA9/PA10，可以直接使用；否则接 3.3 V USB-TTL。G 的 USART2 已给 P1，电脑不能占用 PA2/PA3。

| 板 | 业务 DMA1 | 诊断 DMA | 中断特别处理 |
|---|---|---|---|
| G | SPI2 RX4/TX5；USART2 RX6/TX7 | 不使用 | READY EXTI8 / EXTI9_5；SPI2、UART 错误 |
| P1 | SPI1 RX2/TX3；USART2 RX6/TX7 | 不使用 | USART IDLE 判接收结束，TC 判发送完成 |
| P2 | SPI1 RX2/TX3；SPI2 RX4/TX5 | 不使用 | EXTI15_10 分别检查 PA15 和 PB12 挂起位 |

P1/P2 OLED 均启用：PB8 SCL、PB9 SDA、PA0 RES、PA1 D/C，配 3.3 V、GND。保留现有六针软件 SPI 屏，不改为四针 I²C。若原屏线仍占用 PB12～PB15，必须移接到这里的显示引脚。

屏幕保留板号，状态栏显示 WAIT（阶段号）、RUN（本板已交付步数）、PASS 或 FAIL（十进制错误码）。每 2 ms 最多发送一个状态栏字节，一次 262 B 更新约 0.524 s，中间状态合并，失败状态优先重绘；没有在控制循环内阻塞整屏刷新。该有界开销仍需计入实板性能，不声明零开销。初始化前显示启动板号仍包含原有约 210 ms 的上电复位等待。

需要做性能对照时，可将各板 `BOARD_OLED_LIVE_STATUS` 设为 0，保留启动板号和终态／错误显示；G 的 `GW_ENABLE_AUTO_PROGRESS=0` 可关闭自动文字，保留 S、d、D 命令。修改配置后需 Rebuild／烧录相应板。

WAIT 000=等待 G，001=已连接 G，002=板间握手中，003=板间握手完成，004=业务准备中，005=首步前缀准备好；开始计算后显示 RUN。短暂状态可能被合并。启动 v2 中 013 表示业务外设初始化失败；11/12/14/15 等准备错误及坏帧、等待片选会进入启动恢复，不能再沿用旧 010/016 的解释。启动状态及恢复规则见 STARTUP_V2.md。900～909 表示可显示条件下的板级自检首个错误位（908 域运算、909 wire）。时钟、显示 GPIO、时基本身不可靠时不能保证屏幕可用。

G READY 由配置 `GW_P2_READY_PIN_NUMBER` 选择，当前默认 `8U`（PA8）；`0U` 可切回旧 PA0，需要重新编译烧录 G 并使用相应接线。P2 始终输出 PA8。当前 G 不用 MCO、TIM1_CH1 或 USART1_CK，PA8 没有现有功能冲突；以后不能再将它分配给这些外设。内部下拉在固件初始化后生效，若要求两端复位期间也确定为低，可接外部下拉。EXTI9_5 当前只启用 EXTI8，未来增加这组其他中断时需分别处理挂起位。

两板初始化不启用旧 USART1 业务 DMA 和 I²C1。USART1 仅在业务终止、所有链路停止后开启导出。新构建的 SPI1 驱动不再操作其他业务 DMA；旧 `Transport_ClientReceive/Send` 调用直接拒绝。

## 同源会话及逐轮流程

生成器 `board/tests/export_gateway_session.py` 同时生成 G 的 `TEST/three_session.json/.inc` 和两板的 `Platform/peer_profile.inc`。改测试参数后必须重新生成并 Rebuild 三板，不能只更新其中一块。首次材料从 G 新 dealer 实际生成，P1/P2 的 U/V 与新种子匹配；不再沿用旧回放中的整组固定材料。

1. 三板可以任意先后上电。G 初始化后自动连接 P1，再连接 P2；P1/P2 准备接收入口并等待 G，不自行进行板间交换。
2. G 确认两路连接后先向 P2、再向 P1 发板间握手命令；两板交换 52 B HELLO（角色、首步、完整 manifest、本次启动标识、CRC）。G 分别查询两板，双方报告成功才通过。
3. G 通知 P2、P1 装载运行状态、生成种子和交换首步前缀，查询到双方 PREPARED 后才完成业务层 BIND。启动请求／回复均为 43 B；SPI2 查询携带有效请求，回复关联序号。详见 [启动 v2](STARTUP_V2.md)。
4. G 查询空窗口，预装四组材料。每组 208 B，四片各 71 B；完整组校验并经信用反馈确认后才计入可用库存。G 提示 `BUSINESS PREPARATION COMPLETE; READY; SEND S`，等待发 S。等待期间检查两板状态；S 触发最后一次双板核对，成功后才开始。
5. 每步 G 将实际公开测量分成 P1 的两维份额，USART2 发送给 P1；同时向 P2 发 19 B 许可。P2 取本地生成的测量份额和相同步号的已预装材料。P1/P2 都要等前缀就绪才使用输入，不能用新输入覆盖上一步。
6. SPI1 依原顺序交换测量掩码、截断信息和 READY，提交各自状态。额外公开状态快照用于原 120 字段 oracle 核对。P1 发 27 B 串口结果，P2 发布 35 B SPI2 结果，G 独立接收，允许任一路先到。
7. P1 发结果之前就预装下帧接收，避免 G 已发下一帧而本地主循环还未处理发送完成的空隙；计算步号仍等 USART TC 后才推进。P2 仅在完整结果读事务结束后推进窗口，立即准备下步测量份额并重装命令 RX。两板随后生成下一步前缀。G 收齐双输出后重构、对拍、虚拟确认施加，然后根据水位查信用、补一组、再查信用。前缀准备可与 G 补货重叠。
8. 同样流程重复至第 24 步。P2 完整交付最终结果后冻结本地成功记录。G 对拍完全部输出后向 P1 发终态；P1 核对自身完整记录与 G 通知，回 ACK，才显示 PASS。G 收到 ACK 后冻结成功记录。

P1 的屏幕是现场提示；三板整体是否通过，以三份冻结记录联合核对为准。P2 本地成功不表示 G 已接受终态，P1 发出 ACK 也不能代替 G 端导出的最终状态。

启动 v2 每笔请求有类型和序号，允许初次连接时 READY 已为高，不要求人工制造低→高。运行期保留 READY 撤销核对。P2 先装 DMA 后置高，CS 下降撤销 READY，CS 上升核对实际字节数。19 B 许可／查询、31 B 信用、35 B 结果、43 B 启动帧、71 B 材料各有明确阶段。启动坏帧或超时允许重同步重试；首步许可或输入之后的坏帧／不确定事务停止运行，不重放已消费的材料。

## 实物操作

1. Rebuild 并烧录上述三份现有工程各自的 HEX。确认 BOOT0 回到正常 Flash 启动位置，再复位。必须使用同一批源码与夹具；不要选历史 BuildTest 镜像。
2. G 串口打开为 115200、8N1、无流控；三板任意先后上电或复位。不要再执行“先 S、再复位 P2/P1”的旧流程。
3. G 依次提示两路连接完成、板间握手完成、`BUSINESS PREPARATION COMPLETE; READY; SEND S`。缺板或启动通信失败会重试，等待可以超过 30 秒。
4. 看到 READY 后发送一次大写 ASCII S；未准备好则提示 REJECTED。随后显示 `REPLAY STARTED`、`REPLAY COMPLETE`，最终 `RUN COMPLETE: PASS` 或 `RUN COMPLETE: FAIL`。中途失败可能没有 REPLAY COMPLETE，因为 24 步未完成。
5. 关闭占用串口的终端，保持供电，不复位，再导出。重复导出不改变记录；使用新的批次名。下一轮完整运行需复位三板，顺序不限；PASS/FAIL 后不自动擦除证据重跑。

第一轮是功能验收：启动单阶段 30 秒后重试；运行期维护预算 30 秒，输入到结果交付预算 500 ms，目标节拍 25 ms。G 准备晚于目标会记录错过节拍。通过这轮不能宣称稳定 25 ms，也不等于证明真实倒立摆稳定性。

## 导出及三方联合验收

下面 COM8、COM10、COM12 均为示例，换成实物 G、P1、P2 串口。各个 `OutPath` 必须尚不存在。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File E:\secure\board\tests\collect_gateway_records.ps1 -Port COM8 -OutPath E:\secure\board\results\three-001-g
powershell -NoProfile -ExecutionPolicy Bypass -File E:\secure\board\tests\collect_usb_records.ps1 -P1 COM10 -P2 COM12 -KeilBuild -OutPath E:\secure\board\results\three-001-peers
python E:\secure\board\tests\verify_three_gateway_records.py --g E:\secure\board\results\three-001-g-capture\g-original.packet --p1 E:\secure\board\results\three-001-peers-capture\p1-usb.packet --p2 E:\secure\board\results\three-001-peers-capture\p2-usb.packet --out E:\secure\board\results\three-001-combined
```

G 包 2191 B；P1/P2 各 2447 B。新版 G 采集脚本先跳过自动提示文字、查找 GDUMP001，再提取二进制包，并另存 `g-serial.raw`。导出期间 G 暂停自动提示；旧脚本假设串口首字节就是包头，不适用于新提示模式。联合目录保存原包、公开 profile、参考 KAT、文件 SHA256、120 字段对比表、G 时间线及 summary。要求 `passed=true`、`compared_fields=120`、`compared_gateway_outputs=24`、`gateway_outputs_match_peers=true`，三板均无首错。它还检查 G 实际重构的输出与两板份额之和一致，拒绝不同公开 manifest 的记录混用。

启动长等待没有最终冻结包；请保存串口文字，d 可读取实时简表，D 在 PASS/FAIL 后导出。

G 的本地时间可比较采样、双回包、发布、施加与下步本地准备。不能跨板直接相减 tick，也不能将“G 本地准备完成”等同于两块远端前缀完成。当前 P1/P2 记录主要核对状态与输出，没有逐阶段微秒性能日志。两板初始化自检未通过时不会启动业务或终态串口，需用 SWD 读取 `g_board.errors`；CPU 异常停死时读取 `g_board.fault`。普通运行期协议故障仍可串口导出。

## 本轮软件证据与剩余验证

执行以下脚本不烧录，也不生成供烧录的 HEX；ARM 验证产物写入 `tests/Build`：

```powershell
python E:\secure\board\tests\check_peer_build.py
python E:\secure\board\tests\check_peer_spi2.py
python E:\secure\board\tests\check_three_gateway.py
python E:\secure\board\tests\check_gateway.py
python E:\secure\board\tests\check_startup_v2.py
python E:\secure\board\tests\check_gateway_console.py
```

- 实际 G 调度＋两板业务 owner：24 输出、120 字段、193 次 SPI1 事务、96 材料分片和三份导出对拍通过。该回放的传输边界为模型，不提供真实耗时估计。
- 实际驱动寄存器模型：USART2 IDLE/TC、短／多字节、接收空隙、SPI2 主从首末字节、最后 RXNE 尾字节、READY、CS、DMA／总线错及迟到 IRQ 通过。SPI1 新构建分支检查 DMA 所有权与 READY 边沿。
- 运行期材料 CRC 错和丢输出令三方有界退出并可导出；启动期单次板间 manifest 坏帧（重新计算 CRC）可重新握手恢复。G 既有业务 12 类故障回归通过。
- 另让 P1 主循环频率降至 G 的八分之一、P2 降至二分之一，仍通过全部字段；覆盖了 23 次输入先于前缀就绪到达，以及 G 先推进而 P1 尚未处理本地发送完成的顺序。重复导出字节不变。该调度压力模型不代表真实 CPU 性能。
- 两板与 G 的 ARM 编译、真实中断向量、64 KiB Flash / 20 KiB RAM 链接检查通过；每板一个入口。

当前默认 ARM5 构建占用如下，RAM 已含链接预留的栈区，不代表运行时栈峰值已测得：

| 板 | ROM 字节 / 65536 | RAM 字节 / 20480 |
|---|---|---|
| G | 32080 | 11400 |
| P1 | 30060 | 15744 |
| P2 | 32220 | 16080 |

三板每个栈均为 4096 B。`check_peer_build.py` 和 `check_gateway.py` 生成 ARM 调用图，并核对实际 STACK 区大小、向量中的初始 SP、20 KiB RAM 边界及“已知静态深度＋1024 B 额外预算≤栈区”。这项预算门禁不能替代中断／间接调用分析与实物栈水位；当前未加入运行期扫描，不增加每步诊断扫描开销。当前 ARM 验证构建已知调用深度 P1=824 B、P2=1512 B；Keil 的不同优化设置可能产生略不同数值。

仍需实板检查实际接线、两套 SPI 首字节及 CS 建立时间、杜邦线误码、并发 DMA 仲裁、复位／断线退出、实物栈峰值和持续周期裕度。公开状态快照还增加了线上测试开销；后续性能结论必须标注是否包含它。软件测试不保证发现所有硬件或时序问题。
