# 四板启动 v2，2026-11-06

当前 G/M 必须配套重烧，M–G 帧版本已改为 2。接线保持本接线卡所列分配。若使用 ST-Link 给 M 烧录，先断开 G PB8→M PA14 的 READY 线，避免与 SWCLK 同脚的运行连接冲突；烧录完成后断电恢复该线，再正常运行。

四板可任意先后上电。G 自动连接 P1/P2，M 每 100 ms 发送含启动代号的 HELLO。G 预挂 PREPARED，M 回报已确认的准备会话；三板业务及 M 均准备好后，G 输出 FOUR BOARDS READY; SEND S。此时只有等待和握手，不执行采样回归。给 G 串口一次大写 S，G 再检查 P1/P2 和新鲜的 M 心跳，随后发带 M 启动代号的 START，M 才开始 24 拍。

准备阶段任意板复位或离线会撤销旧 READY 和旧 S，请等新的 READY 后重新发 S。允许复位之间有时间差，包含 G 先复位而其余板晚复位。正常等 S 没有 30 秒总等待上限，已测试 65 秒等待。

按本轮确认的范围，运行中复位会中止本轮，重新开始前需要四板重新复位、重新准备，复位顺序及间隔不受固定顺序约束。运行中仅复位单板、其他 P 板不复位的自动恢复不属于本次交付。P1/P2 的既有运行故障冻结行为保留。

M 完成或链路故障后保留日志并恢复等待握手；新的有效 START 会清空 M 的上一轮记录。M PA5 本地停止仍须复位 M 才恢复。G 的准备重试会重置本轮记录，故障时应及时导出 M 日志与 G 控制台。

M/G 的单笔 SPI、采样与本拍截止保持原有有界检查。重复或旧会话帧不会续接旧步号。公开配置重启后会再次使用公开验收材料，仅用于无电机公共回归，私密会话另行设计新鲜材料。

原说明中的“握手后自动开始”“按住 M 复位”等操作由本节替代。capture.ps1 会等四板 READY 后提示输入 S，再向 G 发一次 S。FlyMCU/串口终端与采集脚本互斥占用串口。

# 当前实机入口

G 对应入口已实现于 ../Gateway/MOTOR。使用 G 的 MOTOR/Build/G_motor_dryrun.hex 与本 M HEX 配套测试。默认 MR_INPUT_PUBLIC=1，20 ms 固定触发送原 CTMS 24 拍公共向量。M 日志的 Y 字段表示送出的公共向量，原始 ADC/编码器也保留。

默认 profile 为 0x43544d53，返回值是 CTMS 力命令 N 的 Q32 编码，诊断限值 ±10 N，每拍核对原期望输出。该模式只做通信及数值回归。

将 REMOTE/motor_remote.h 的 MR_INPUT_PUBLIC 改成 0 并 Rebuild 后，profile 为 0x53454e53，M 发送真实标定候选 Y。G 记录样本并回零占位，不运行 CTMS 控制器。G 串口 m 查看采集状态，M 串口 D 导出日志。

两种模式均禁止物理 PWM。IP570 电压矩阵尚未装入 P1/P2。下文早期契约中的 profile、单位及 G 待实现描述以本节和 G/MOTOR/README.md 为准。

# M 侧 SPI DMA 无电机联调

日期 2026-11-06，UTC+8。修改范围仅为 E:/secure/board/motor。

使用原 USER/WHEELTEC.uvprojx Rebuild，产物为 OBJ/M_remote_sensor_only.hex。当前构建只编入唯一 main、原启动汇编、REMOTE/motor_remote.c 和 motor_wire.c。原厂控制、OLED、校准及按键源码保留在目录内。

本阶段为真实传感器采样、READY 事件触发 SPI DMA 和虚拟施加。CC4E 始终关闭，CCR4 始终为零，PB12/PB13 保持低，没有物理输出使能开关。TIM3 更新事件记录的是虚拟施加时刻。ADC2 电池测量、实体执行器限位和电压保护、实际施加尚未实现。

## 资源和接线

| 功能 | M 资源 | 连接或用途 |
|---|---|---|
| SPI1 主机，mode 0，8 bit，MSB first，2.25 MHz | PB3 SCK、PB4 MISO、PB5 MOSI、PA15 GPIO CS | G PA5、PA6、PA7、PA4，同名相连，共地 |
| SPI1 DMA | DMA1 Ch2 RX、Ch3 TX | 静态 64 字节缓冲 |
| RESULT_READY | PA14 下拉，EXTI14 上升沿 | G 候选 PB8，须核对实物 |
| 调试引脚 | SWJ 全关，PA13 预留 | 不接 SWD |
| 角度 ADC | PA3 ADC1，DMA1 Ch1 | 10 次连续采样，长采样时间 |
| 编码器 | TIM4 PB6/PB7 | 16 位回绕差分累计 |
| PWM / 方向 | TIM3_CH4 PB1、PB12/PB13 | 实际输出禁止 |
| 固定采样 | TIM1 Update，20 ms，RCR=0 | 采样 ISR 锁存位置并启动 ADC |
| 微秒时基与截止 | TIM2 1 MHz，16 位，CC1 | 本拍采样后 9 ms，包含虚拟回执发送 |
| 本地停止 | PA5 原厂按键，EXTI5 下降沿 | 只停止，复位后重新协商 |
| 串口导出 | USART1 PA9 TX、PA10 RX，115200 8N1 | 完成或故障后发大写 D |
| PA11/PA12 | 不初始化、不启用 EXTI11/12 | 原厂校准翻页功能停用 |

CS 建议外部上拉，READY 在 G 复位时保持低。原厂角度零点暂用 3100，位置零点为编码器初值 10000。单位换算沿用原厂名义比例，舍入到最近、半数远离零，须现场核对零点、比例、方向与噪声。

NVIC 使用 4 位抢占优先级。0 为 TIM2 截止和本地停止，1 为 TIM1 采样和按需启用的 TIM3 边界事件，2 为 ADC/SPI DMA、READY。旧共享 EXTI 的 5 ms 消抖从构建路径移除。主循环组帧、CRC、标定并推进状态，短临界区只提交状态和启动 DMA。中断不等待 SPI。TIM2 每 65.536 ms 回绕，本拍时间差按 uint16 求差。

## M–G 帧 v1，G 端待实现

原 G 固件尚不兼容本契约。M/G 可见明文，CRC 仅检错。profile 代表诊断契约，不表示已装载验收过的 M127 控制矩阵。

每笔 SPI 固定 64 字节、小端、全双工。所有多字节字段逐字节编码。

| 偏移 | 长度 | 内容 |
|---:|---:|---|
| 0 | 2 | ASCII MG |
| 2 | 1 | 版本 1 |
| 3 | 1 | 类型 |
| 4 | 4 | 长度 64 |
| 8 | 8 | 会话号 |
| 16 | 8 | 步号 0–23 |
| 24 | 4 | profile 0x49503230 |
| 28 | 4 | flags=1，表示电机禁止；其他值拒绝 |
| 32 | 28 | 类型负载，未用字节置零 |
| 60 | 4 | 前 60 字节 CRC32/ISO-HDLC，poly 0xEDB88320，init/xorout 0xffffffff |

类型为 1 HELLO、2 START、3 MEAS、4 READ、5 RESULT、6 VIRTUAL_APPLIED。

1. M 每 100 ms 发 HELLO，session=0、step=0，不依赖 READY。G 收到后准备新会话，在后续 HELLO 事务回复 START。START 的 session 非零，step=0，profile 匹配，flags=1。G 必须先完成第 0 拍准备。M 收到有效 START 后，在下一固定采样沿启动。完成或故障后需要复位。
2. MEAS 偏移 32/36 为 int32 Q16 位置 m、直立偏角 rad，40 为 M 本地采样 tick 装入 uint32。G 使用自己的提交时刻和预算，不可将 M tick 直接当 G 毫秒数。G 对相同会话步号只提交一次。
3. G 在处理 MEAS 时保持 READY 低。完整 RESULT 编码、CRC 和 SPI TX/RX DMA 全部就绪后才拉高 READY，并保持到完整读取结束。M 无正常路径的 BUSY 轮询，等待状态通过电平检查覆盖漏掉的边沿。
4. M 收到 READY 发 READ，G 在同一事务返回预挂 RESULT。RESULT 偏移 32 为 int64 Q32 电机电压 V。本阶段接受 ±6 V 范围，越界终止。禁止将 CTMS 力输出当该 profile 的电压。
5. G 在 READ 完成后拉低 READY，并须在 CS 空闲 100 us 内重新挂好 RX DMA。M 等下一 TIM3 更新事件记录虚拟施加，再发 VIRTUAL_APPLIED。偏移 32 是 U_Q32，40 是虚拟边界 tick。
6. VIRTUAL_APPLIED 只能由 G 的无电机 owner 处理，不能记为真实施加。G 的维护和下拍准备在相应确认后推进，须在下一固定 MEAS 前完成。RESULT_READY 与 NEXT_MEAS_READY 含义不同。
7. 每笔 SPI 必须等接收 DMA 完成、TX 剩余为零、SPI BSY 清零后才释放 CS。G 必须提前挂好回复，不能收到 READ 后才开始准备同笔事务的首字节。

会话绑定、旧步号、CRC、范围错误，600 us SPI 超时、500 us ADC 任务超时、9 ms 本拍截止和下拍重叠均终止当前会话。9 ms 是 M127 无电机调度筛查参数，包含回执传输，P25519 需要单独配置与验证。READY 卡高会导致读旧帧被步号拒绝，卡低由截止终止。无自动重试或恢复。

当前 M 无法证明 G 真正接受 MEAS 或虚拟回执。G 侧仍需定义事务确认、拒绝、重复、单板复位及新鲜会话授权。持续运行、材料生命周期、公共 CTMS 向量入口、G 端适配、IP570 定点矩阵装载、实体输出均属于后续交付。

## 日志与验证

完成 24 拍或故障后，USART1 收大写 D，返回冻结诊断结构的 2368 个 ASCII HEX 字符和换行。使用 python REMOTE/decode_dump.py capture.txt 输出逐拍 CSV。未发生的事件 tick 为零，故障拍缺失事件不可纳入延迟统计。READY 在进入等待前已经为高时，可能没有对应本拍边沿时间记录。

Keil Rebuild 的日志在 REMOTE/keil-build.log。主机测试以寄存器桩执行完整 24 拍、16 位时间回绕、CRC 512 个单比特翻转、旧步号、越界、截止、SPI 超时、DMA 错误、本地停止和周期重叠。测试验证状态流，不模拟模拟采样、总线仲裁、NSS 首字节或真实中断抢占。

主机测试编译命令，可在 motor 目录执行，先将 MinGW bin 加入当前进程 PATH：

    gcc -std=c99 -Wall -Wextra -Wno-pointer-to-int-cast -I REMOTE/tests -I REMOTE REMOTE/tests/test_remote.c REMOTE/motor_wire.c -o REMOTE/tests/test_remote.exe
    REMOTE/tests/test_remote.exe

现场先测默认零输出、CS/SCK/READY 时序，再配合匹配 G 固件联调。当前 HEX 只用于传感器与链路调度验证。
