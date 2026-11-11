# 四板启动 v2，2026-11-06

当前 G/M 必须配套重烧，M–G 帧版本已改为 2。接线保持本接线卡所列分配。若使用 ST-Link 给 M 烧录，先断开 G PB8→M PA14 的 READY 线，避免与 SWCLK 同脚的运行连接冲突；烧录完成后断电恢复该线，再正常运行。

四板可任意先后上电。G 自动连接 P1/P2，M 每 100 ms 发送含启动代号的 HELLO。G 预挂 PREPARED，M 回报已确认的准备会话；三板业务及 M 均准备好后，G 输出 FOUR BOARDS READY; SEND S。此时只有等待和握手，不执行采样回归。给 G 串口一次大写 S，G 再检查 P1/P2 和新鲜的 M 心跳，随后发带 M 启动代号的 START，M 才开始 24 拍。

准备阶段任意板复位或离线会撤销旧 READY 和旧 S，请等新的 READY 后重新发 S。允许复位之间有时间差，包含 G 先复位而其余板晚复位。正常等 S 没有 30 秒总等待上限，已测试 65 秒等待。

按本轮确认的范围，运行中复位会中止本轮，重新开始前需要四板重新复位、重新准备，复位顺序及间隔不受固定顺序约束。运行中仅复位单板、其他 P 板不复位的自动恢复不属于本次交付。P1/P2 的既有运行故障冻结行为保留。

M 完成或链路故障后保留日志并恢复等待握手；新的有效 START 会清空 M 的上一轮记录。M PA5 本地停止仍须复位 M 才恢复。G 的准备重试会重置本轮记录，故障时应及时导出 M 日志与 G 控制台。

M/G 的单笔 SPI、采样与本拍截止保持原有有界检查。重复或旧会话帧不会续接旧步号。公开配置重启后会再次使用公开验收材料，仅用于无电机公共回归，私密会话另行设计新鲜材料。

原说明中的“握手后自动开始”“按住 M 复位”等操作由本节替代。capture.ps1 会等四板 READY 后提示输入 S，再向 G 发一次 S。FlyMCU/串口终端与采集脚本互斥占用串口。

# G–M 无电机四板实测入口

日期 2026-11-06，UTC+8。串口按用户指定顺序为 G COM13、M COM14、P1 COM10、P2 COM12。

## 固件

- G 使用 MOTOR/Build/G_motor_dryrun.hex。此文件由 build_arm.py 调用已安装 ARMCC 5.06 直接构建，编译链接成功。G.uvprojx 同样已加入源文件与 GW_ENABLE_MOTOR_SPI=1，可由用户在 Keil Rebuild。当前机器的 G uVision 批处理没有生成日志，未把 GUI 构建计为通过。
- M 使用 ../motor/OBJ/M_remote_sensor_only.hex。M Keil Rebuild 0 错误、0 警告。该文件名沿用前轮，当前默认发公共向量。
- P1/P2 使用已实测的 M127 + ChaCha20 + SPI1 2.25 MHz 业务镜像。不要混入 P25519 算术计时镜像。
- 默认固件只做虚拟施加。M 没有物理使能开关，实际 PWM 关闭。

## 接线

| M | G | 用途 |
|---|---|---|
| PB3 | PA5 | SPI1 SCK，M 提供时钟 |
| PB4 | PA6 | SPI1 MISO |
| PB5 | PA7 | SPI1 MOSI |
| PA15 | PA4 | CS/NSS，建议上拉 |
| PA14 | PB8 | RESULT_READY，G 输出，M 下拉输入 |
| GND | GND | 共地 |

M 关闭 SWJ；PA13 保留。G–P1、G–P2、P1–P2 接线照原实测配置，G–P2 READY 仍为 PA8。原厂 M OLED 驱动与 PA11/PA12 按键中断未编入远端构建。M PA5 按下只锁存停止，复位后恢复。

## 首轮公共回归

1. 烧录两份新 G/M 镜像，检查默认无电机输出。先让 G/P1/P2 上电和自动准备。G 串口提示等待 M HELLO。
2. 运行 capture.ps1，占用四个诊断串口后，再复位 M。串口占用期间 FlyMCU 无法使用相应串口。
3. M 的 HELLO 周期为 100 ms。G 在三板准备好后预挂 START，后续 HELLO 将读到非零新传输会话号。M 下一固定采样沿开始 24 拍。
4. M 每 20 ms 采样，默认送原公开 Y。G 映射 M 步号 0–23 到三板原步号 2^32–2^32+23，核对每拍公开期望 U，发布完整 RESULT 并拉高 READY。
5. M 用 EXTI14 启动 SPI DMA，校验结果并记录下一 TIM3 边界，发 VIRTUAL_APPLIED。G 收到后才推进维护。M 本拍 9 ms 筛查包含回执发送，G 本地 12 ms 等待限制只覆盖提交到回执，均为联调参数。
6. 四板完成后自动导出原始包。手动方式为 G/P1/P2 各发 D、M 发 D，G 额外发小写 m 查看 SPI 错误和最大重装耗时。M D 为 2368 字符 HEX 文本，其余三板为二进制包。

capture.ps1 默认端口已填入，输出只写本 MOTOR/runs 的时间戳目录。执行示例：

    powershell -ExecutionPolicy Bypass -File E:/secure/board/Gateway/MOTOR/capture.ps1

核验示例，替换该轮目录：

    python MOTOR/verify_run.py --g MOTOR/runs/该轮/g.packet --p1 MOTOR/runs/该轮/p1.packet --p2 MOTOR/runs/该轮/p2.packet --m MOTOR/runs/该轮/m.txt

该轮的数值参考仍是 25 ms CTMS 模型的既有公开向量，执行间隔为 20 ms。G 的记录头真实记录 20000 us。verify_run.py 先检查原始 CRC，再在内存兼容视图中把周期字段交给原数值核验器；原始文件不会改写，报告分列实际传输周期和参考控制器周期。此轮不能作为 IP570 20 ms 闭环证明。

## 从机时序和异常

SPI1 使用 G DMA1 Ch2/Ch3，PA4 EXTI4 负责事务边界。RX 留一个保护字节检测多读，固定有效长度为 64 字节。CS 上升 IRQ 将帧放入有界队列并立即重挂 DMA，避免等待主循环 dealer 工作；正常事务间隔要求至少 100 us。日志 m 给出最大实测重挂耗时，实际满足条件才接受该间隔。

START 只在后续事务切换回复，避免 HELLO 恰好开始时改写预装首字节。RESULT 阶段 M 静默等 READY，G 可以重挂结果 DMA，完成后最后拉高 READY。首字节、CS 边沿、RX 残字节和重挂时间都需逻辑分析仪验收。READY 只表示结果可读。

CRC、会话、步号或数值错误会终止本轮。G 对重复测量采取故障关闭，避免重复消耗材料。M/G 单独复位后本轮不能续跑，重做本轮须复位四板并重新协商。公共材料及固定密钥仅用于当前公开回归。

## 真实传感器阶段

将 M REMOTE/motor_remote.h 的 MR_INPUT_PUBLIC 改为 0 并 Rebuild。该模式 profile 为 0x53454e53，G 记录真实 Y 并返回零占位，M 保持物理禁止；不把 CTMS 力命令当 IP570 电压。G 串口 m 的 phase=7、count=24 表示采集结束，M 用 D 导出。此阶段的 P 记录不做 120 字段联合验收。

尚需完成 IP570 矩阵定点配置与 P1/P2 装载、电池和实体执行器保护、真实施加回执、带实际延迟的控制验证，才能进入电机测试。

## 已做验证

- ARMCC 完整 G 编译链接成功，镜像和 RAM 均在 STM32F103C8 范围。
- M Keil Rebuild 0 错误、0 警告。
- 主机 M 帧 actor 驱动实际 G/P1/P2 owner，24 输出、120 重构字段及三包导出匹配。主机时间为模拟时间。
- G SPI1 寄存器桩覆盖预装回复、重挂、READY、短帧、多读、DMA/总线错误和队列溢出。
- M 寄存器桩覆盖 24 拍、时间回绕、旧步号、CRC、越界、超时、DMA 错误、本地停止，PWM 始终禁止。
- 实物结果等待本轮采集，当前未宣称上板通过。
