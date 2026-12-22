# Profile 52 实驱排查与复测

**当前四板基线为 RT07 单次重发版**，固件源码提交 `23468a4`。使用 `python tools/build_live52.py --links 7 --retry` 可生成四板构建。G↔P1 UART 为 1 Mbit/s，P1↔P2 与 G↔P2 SPI 为 4.5 MHz，M↔G SPI 为 2.25 MHz。无参数构建与四个 Keil 默认目标也使用这套配置。不要混用此前未通过的普通 RT07 或 RT15 固件。

## 启动

M 上电后自动开始位置、角度和母线电压采样。复位时以小车当前位置作为零点，复位前应让小车在轨道中心停稳。实驱版使用 M 板 PA5 按键，电脑无需发送采样或启动命令。先确认动力供电和现场条件。四板就绪、摆杆满足接管条件时按现场操作流程启动。一次按键请求可能等待接管条件，勿连续重复触发。

通过 115200 8N1 串口查询。只在等待按键或停机后检查，避免干扰运行。

- G 上发送 `m`，等待 `ready=1 key_ready=1`、`phase=0`、`count=0`、`err=0`、`mfault=0` 和 `spi_err=0`。普通实驱标识为 1229997138，启用单次重发的实驱标识为 1381256497。仅看 ready 不能判断 M 是否允许启动。
- 修正后的 M 上发送大写 `V`，等待时应为 `bench=0 state=0 fault=0 samples=8 key=1`。mv 为最近一次母线电压折算值，avg8 为最近八次均值，单位 mV。故障时读数冻结。bench=1 使用模拟供电，不能用作实测。此命令没有启动功能。
- 停机后先读 M 的 `J`、`T` 和 G 的 `m`、`j`、`t`、`r`。先保存现场再复位。G 的 t 可保留上次首次故障快照，分析时检查运行编号。不同芯片时钟不可直接相减。

## 2026-12-21 实机记录

1. 两次启动均已识别 PA5，M 在接管后 443 µs、457 µs 进入 fault=7，均未完成首拍。随后用禁用电机的诊断固件读取 PA6，111,073 次 ADC2 采样均低于 7 V。独立使用 ADC1 同读 PA6 得到约 482 计数，按原公式约 4.27 V。处理现场供电后升至约 12.33 V。该读数来自板载分压采样。没有测量电源端子，也没有变更 7–14 V 保护范围。
2. 恢复全提速实驱 RT15 后完成 2,597 拍，第 2,598 拍 M 记录 READY 边沿为采样后 210 µs，测量发送结束为 216 µs，读结果结束为 484 µs，返回帧校验失败。正常相邻拍的 READY 约在 3.54 ms。旧逻辑会锁存发送期间的边沿。修正后在测量结束及原有 100 µs 片选间隔后，要求 PA14 持续采得高电平至少 8 µs。若观察到低电平或新增上升沿则重新计时。
3. 仅修正 M 后，实驱完成 15 拍，M 记录 25 个 READY 边沿。第 16 拍未提前读取，9 ms 截止保护生效。G 的首次故障快照显示 spi=2，即片选状态与中断不一致。该拍母线均值 12.229 V。未用示波器确认物理干扰源。
4. G 修正仅处理读到片选高电平、无活动帧、SPI 空闲、DMA 仍就绪且没有接收数据的中断，使用 idle_cs 计数。不提交数据，不重新装载 DMA，不放宽任何截止时间。其余异常仍停机。G 的 t 输出新增 cs_fault 和 cs_rx_left，用于区分未装载、重复低电平和异常高电平。

5. G 修正后 RT15 完成 2,239 拍，第 2,240 拍 G 报 404，M 未收到可用结果，按 9 ms 截止停机。串口采集在按键前超时，该轮仅有板载统计和尾部记录。首次故障快照 spi=0，停机后 spi_err=2，不应把停机后的片选中断当作首次故障。
6. RT07 将 M↔G 单独调回 2.25 MHz，其他三条链路仍提速。完成 2,525 拍后第 2,526 拍同样停机。G 新增诊断 bad_type=3、bad_fields=16，表示测量帧仅 CRC 不符。该拍母线均值 12.331 V。降速未消除错误。
7. RT07 单次重发无电机版，4,096 拍全部通过。人为损坏 32 次测量帧，双方均记录重发 32 次，最后一次在第 4,096 拍。最晚命令检查 4,947 µs，余量 4,053 µs，最晚确认 10,404 µs。与无电机基线逐拍比较，全部数值行相同。

8. RT07 单次重发实驱版完成 4,096 拍。会话 37/1 的第 2,509 拍发生一次测量帧 CRC 错误，G 请求、M 重发均为一次，双方记录的拍号一致。该拍也是本轮命令检查最晚的一拍，耗时 4,874 µs，距 9,000 µs 截止还有 **4,126 µs**。本轮没有故障注入，没有放宽校验和截止时间。

### 通过实驱的记录

| 指标 | 实测值 |
|---|---:|
| M 采样间隔最小值 / 最大值 | 20,000 / 20,000 µs |
| M 最晚 PWM 边界 / 上限 | 10,006 / 10,150 µs |
| M 最晚执行确认 / 截止 | 10,309 / 12,000 µs |
| G 最长确认后准备 / 最短准备至下一帧校验间隔 | 4,832 / 5,057 µs |
| 补料次数 / 断料次数 / 无效次数 | 4,094 / 0 / 0 |
| 小车相对位置范围 | −5.875 到 +0.214 mm |
| 摆角范围 | −0.21594° 到 +0.27015° |

G 的准备间隔包含下一帧传输，不能和命令余量相加。M 共计 4,098 次 READY 边沿，比 4,096 次正常结果和 1 次重发请求合计多 1 次，未造成额外控制拍。原始串口角度列除以 100 得度数，电压列除以 10 得按 PWM 和母线折算的伏数。单轮测试不能证明长期稳定或最坏执行时间，帧损坏的物理来源未确定。G、M 结束状态分别为 phase=7、state=8，电机已停。下次启动需在居中停稳后复位并重新确认就绪。

## 同版复测与基线选择

2026-12-21 同一线束及固件，保留完整的[五轮统计](live52-rt07-runs.csv)。`start_ms` 为 G 从自身复位到发出 START 的计时。`cmd_us` 为 M 在已完成拍中记录的最晚命令检查时间，失败拍不计入余量统计。`event_tick` 由末拍计数和固定采样间隔推算。

| 会话 | 完成拍数 | 重发 | 最小命令余量 | 结果 |
|---|---:|---:|---:|---|
| 37/1 | 4096 | 1 | 4.126 ms | 第 2509 拍重发成功 |
| 38/1 | 10 | 0 | — | 第 11 拍保护停机 |
| 39/1 | 4096 | 0 | 4.963 ms | 通过 |
| 40/1 | 4096 | 0 | 4.957 ms | 通过 |
| 41/1 | 4096 | 0 | 4.961 ms | 延长待机后通过 |

后 3 轮共 12,288 拍，采样间隔均为 20,000 µs。最后一轮包含 60 秒专门待机，G 在复位后 268.611 秒发出 START。此前两次确认的 CRC 异常分别在无重发版第 2,526 拍和本版第 2,509 拍，距首拍 50.50 和 50.16 秒。三次复测均正常跨过这一时段，尚不能确定时间相关性。

会话 38/1 第 11 拍 M 记录了本地测量发送结束，未读到结果，采样后约 9,003 µs 报 12。当拍母线 12.329 V。G 等待下一拍超时，首故障 422、spi=0，未记录 CRC 拒收。此类故障不满足重发条件，原因仍需通过两端收发记录及波形定位。

## 单次测量重发

当前实驱基线启用单次重发。显式构建 `--links 7` 且省略 `--retry` 时，校验失败立即停止。M 和 G 使用新的握手标识，必须成套使用。实驱标识为 `0x52544D31`，无电机为 `0x52544231`。G 的 j 行在故障时记录拒绝的拍号、类型和字段位图。字段值 1、2、4、8、16 分别表示帧头、会话、拍号、配置或版本、CRC 异常，可叠加。

- 在首拍已经提交后，G 仅对 WAIT_NEXT 中本拍的测量帧、且 CRC 是唯一异常时请求重发。坏帧不参与计算，重发请求绑定会话、拍号和配置。每拍最多一次。读请求和重发的测量帧都要完整校验。
- M 只在原始采样后不足 2,000 µs 的窗口内接受匹配的重发请求。重发使用原始测量和时间戳，无二次采样，不重置定时器。命令检查仍须早于 9,000 µs。结果和执行确认不重发。重发再次失败、状态不匹配或超过时限均不执行未经确认的命令。
- 仅当 `--bench` 与 `--retry` 同时启用时，G 会在每第 128 拍损坏首次接收的本地帧副本。实驱无此注入。CRC 用于检错，重发机制不提供主动篡改防护。
- 运行后比对 G 的 retries 和 last_retry 与 M 的 resent 和 last_resent。可用 `tools/live52_budget.py` 检查配对记录，无电机曲线用 `tools/check_live52_bench.py` 对照原始数据。

## 离线测试

```powershell
python tests/run_live52.py
python tests/test_live52_budget.py
python tools/build_live52.py --links 15
python tests/test_live52_cs.py
python tools/build_live52.py --links 7
python tools/build_live52.py --links 7 --bench --retry
python tools/build_live52.py --links 7 --retry
python tests/test_live52_reject.py Live52RT07 Live52RT15
python tests/test_live52_retry.py
```

三个 AXF 测试依赖 [实时优化文档](LIVE52_RT.md) 的 Unicorn 与 pyelftools。用寄存器快照和构造帧检查实际 AXF 的中断、坏帧识别、重发次数限制、拍号及截止保护，不模拟电气噪声。

<a id="compact-drive"></a>
## 2026-12-21 方案二紧凑版实驱候选测试

`Live52RT07RetryReceiptCompact`，握手标识 `0x52584D33`。沿用 RT07 速率、控制周期、保护及单次测量重发条件。G、M 改写实驱固件，P1、P2 与紧凑无电机版一致，四板读回核验。两轮均未完成，不替换已归档基线。

| 实际会话 | 完成 / 故障拍 | M 读完 / 检出故障 µs | G 预期 / 收到的 CRC 字节（传输顺序） | 位移绝对峰值 mm |
| --- | --- | --- | --- | ---: |
| 50/1 | 848 / 849 | 3044 / 3059 | D2287BA7 / 69143DD3 | 66.666 |
| 52/3 | 765 / 766 | 3046 / 3061 | 833E58DF / 419F2C6F | 79.712 |

两次 G 报 404，MR_READ 请求前 20 B 匹配，末尾 CRC 位序列等于预期右移一位。G 的结果发送缓冲区 CRC 正确，M 记录 read_valid=0、fault=5。故障发生于结果读取阶段，测量重发条件未触发。成功拍最大检查时间均为 3104 µs。第二轮在等待接管时发生重连与重启，初始就绪会话 51/1 已改变。位移峰值均早于故障。物理原因待波形验证。原始日志与故障快照在工作区 `outputs/live52-compact-drive-20261221-221425`。

<a id="guard-drive"></a>

## 方案二 Guard 候选版

本版针对单向丢帧的风险。旧版离线注入发现，G 拒收 READ 时，M 若恰好收到完整的 RESULT，仍会安排本拍输出。两次实车记录中 M 也拒收了结果。现有数据不能证明外部扰动引起了 SPI 错位。

1. M 发送 READ，同时接收 RESULT。M 检查模式、会话、拍号、CRC32 和电压范围，只暂存指令。测量的单次早期重发规则保持不变。
2. G 收到合法 READ，且下一拍掩码准备成功后，把同一指令封装成 MR_CONFIRM，再拉高 READY。仅确认发送阶段使用单向传输，M 发 24 B 零提供时钟，G 用内部状态选择该阶段，检查传输长度和 SPI 错误。G 不把这些字节当作第二条请求。
3. M 重新检查 READY 连续高电平至少 8 µs 和片选间隔至少 100 µs。确认帧须与暂存的 Q32 指令完全匹配，且类型、模式、会话、拍号和 CRC32 都有效。校验完成时间计入 checked_us。9 ms 之前通过才允许安排 10 ms 施加，回执期限仍为 12 ms。无确认时旧输出可能维持到 9 ms 超时，收到非法结果或确认时进入停机分支。G 仍须收到真实 APPLIED 才能推进。
4. M 检查双向 DMA 计数、错误标志、TXE 及 BSY，每次传输沿用 600 µs 上限。G 在片选释放时有界等待 BSY 清零，持续忙记 SPI 错误 7。G 停机后屏蔽片选中断，避免后续 HELLO 造成次生错误。

确认传输在 2.25 MHz 下耗时约 85.3 µs，另有至少 100 µs 片选间隔。间隔可与 G 处理重叠。命令纯传输预算由 1508.0 增至 1593.3 µs，不计间隔、CPU 和中断。实际余量用新版 M 的 `9000 - checked_us` 计算。增加确认不能修复线路错位或保证双方对后续传输故障同时知情。CRC 用于检错，当前原型仍使用公开测试种子。

| 构建 | G、M 启动标识 | 运行模式 |
| --- | --- | --- |
| Live52Bench07RetryReceiptCompactGuard | 0x52584234 | 0xD2 |
| Live52RT07RetryReceiptCompactGuard | 0x52584D34 | 0xD1 |

```powershell
python tools/build_live52.py --guard --bench
python tools/build_live52.py --guard
python tests/run_live52.py --guard
python tests/test_live52_guard.py --bench
python tests/test_live52_guard.py
python tests/test_live52_cs.py --guard
python tests/test_live52_retry.py --guard
python tests/test_live52_reject.py Live52RT07RetryReceiptCompactGuard Live52Bench07RetryReceiptCompactGuard
python tests/test_live52_budget.py
python tools/live52_budget.py --guard
```

主机回放检查 4096 拍计算流程。Unicorn 运行两种 AXF 的真实 G、M 指令，外设寄存器和时刻由测试提供。第 849 和 766 拍按新模式重算 CRC 后注入相同的右移模式。原始 M 接收帧缺失，M 侧坏帧为模拟数据。测试覆盖正常施加与回执发起、单向错帧、缺失确认、指令不一致、8999/9000 µs 边界、SPI 收尾和首次故障留存。尚未上板。无电机四板日志可用 `python tools/check_live52_bench.py --guard <记录目录>` 核验。

### 第一次故障的读取

复位前读取。M 在故障状态接收串口大写 `F`，返回 320 个十六进制字符和换行，解码为 160 B。G 通过 ST-Link 按该 AXF 的 `g_gm_failure` 地址读取 160 B。前 32 B 按小端 8 个 uint32 解读，随后依次为 RX、TX 各 64 B，短帧仅使用实际传输长度内的内容。

| 来源 | 前八个字段 |
| --- | --- |
| M 的 g_mr_failure | 故障码、状态、拍号、读取阶段、SPI SR、DMA ISR、RX 剩余、TX 剩余 |
| G 的 g_gm_failure | 原因、阶段、拍号、SPI SR、DMA ISR、RX 剩余、TX 剩余、接收字节数 |

M 读取阶段 0 为初始阶段，1 为等待确认，2 为读取确认。G 的底层中断错误可能没有业务阶段和拍号。G 在业务故障时留存最近的双向帧，单向确认的占位数据不覆盖 READ。中断发生在传输途中时仅分析已收到的部分。快照不跨复位。

<a id="shared-retry"></a>

## Guard Shared 四类帧共享一次限时重发

`--shared` 在 Guard 上启用。G 和 M 需要同时更新。实驱启动标识为 `0x52584D35`、模式为 `0xE1`，无电机启动标识为 `0x52584235`、模式为 `0xE2`。P1、P2 的 HEX 与对应 Guard 一致。原 `--guard` 和无参数构建保留。

正常拍仍按 MEAS、READ 与 RESULT 同时交换、CONFIRM、APPLIED 的顺序执行。每拍最多启动一次恢复。G 和 M 分别用本会话的 `last_retry_row` 和 `resent_row` 检查本拍是否已经用过机会。第 849 拍对应协议内的零基拍号 848。

| 检错位置 | 允许的恢复 | 发起条件 |
| --- | --- | --- |
| G 收 MEAS | M 重发同一份已采测量，不重复采样 | 沿用原版从第 2 拍起、尚未提交计算、采样后小于 2 ms |
| G 收 READ | 在原确认时隙发 MR_RESEND_READ，等待 M 的 MR_REPLAY | M 在采样后小于 7.5 ms 发起 |
| M 收 RESULT | 先读完确认时隙，再请求重读结果 | 同上 |
| M 收 CONFIRM | 请求重读结果并重新确认 | 同上 |

仅对长度正确、类型、模式、会话和拍号均匹配的 CRC 错误开放。M 在 DMA 启动前复核时间。同一全双工交换的 READ 和 RESULT 都损坏时，优先按 READ 处理，合并为一次恢复。若两个独立时隙都损坏、重发又损坏、出现 SPI 或 DMA 故障、有效指令越界或各份有效指令不一致，保持停机保护。APPLIED、重发控制帧及没有收到有效帧的超时均不自动重试。CRC 的作用限于检错。

**异常拍的结果恢复**。M 发送 MR_REPLAY，载荷为触发重读的帧类型。G 检查阶段与原因后，用缓存的原指令重新提供 RESULT。M 按原流程重新 READ 和获取 CONFIRM。G 若已准备好下一拍掩码，直接复用，避免重复准备。M 比对本拍先前所有校验通过的指令。恢复不重置计时、不重算控制器、不重复截断，仍须在 9 ms 前完成确认。10 ms 施加和 12 ms 回执期限保持不变。G 只在收到有效 APPLIED 后推进。失去确认时，上一拍输出可能维持到本拍 9 ms 保护动作。

一次结果恢复额外传 3 × 24 B，2.25 MHz 下纯传输为 256 µs，另有至少三个 100 µs 片选间隔。总耗时还包括 READY、软件和中断延迟。正常读结果仍为两次 24 B 短传输。相同寄存器事件及轮询次数下，实驱 AXF 正常读结果和确认路径的 Thumb 指令数从 G 11863、M 3186 降至 G 11773、M 3093。此项比较不包含硬件等待时间。量化余量仍需 M 上板实测。

### 离线验证与无电机测试

```powershell
python tools/build_live52.py --shared --bench
python tools/build_live52.py --shared
python tests/run_live52.py --shared
python tests/test_live52_guard.py --shared
python tests/test_live52_guard.py --shared --bench
python tests/test_live52_guard.py --cost
python tests/test_live52_guard.py --shared --cost
python tests/test_live52_cs.py --shared
python tests/test_live52_retry.py --shared
python tests/test_live52_reject.py Live52RT07RetryReceiptCompactGuardShared Live52Bench07RetryReceiptCompactGuardShared
python tests/test_live52_budget.py
python tools/live52_budget.py --shared
```

无电机版每 128 拍注入一次，依次在 MEAS、READ、RESULT、CONFIRM 的首份帧上翻转 CRC 位，512 拍为一组。4096 拍预期共 32 次，各 8 次。实驱版无注入。无电机记录以 `python tools/check_live52_bench.py --shared <记录目录>` 核验。两端总次数与末次拍号应一致，最后应为第 4096 拍 CONFIRM，G 的 `bad_type=12`、`bad_fields=16`。类型 5 和 12 是 M 通过重读请求报告给 G 的故障。故障后首次快照读取方式同 Guard，M 读取阶段 3 表示等待发起重读。

主机测试覆盖 4096 拍计算。ARM 仿真以受控寄存器和业务状态检查重发链路、回执和时限。现场错位按新帧 CRC 重建，M 侧损坏为模拟注入。测试没有接通实物电机，也没有验证实际线路的干扰来源。

<a id="shared-drive"></a>

## 2026-12-22 Guard Shared 四板实测

无电机通过，实驱第 3924 拍保护停机。两轮只更新 G 和 M，各板完整 64 KiB 读回核验。P1 为 COM12、P2 为 COM10、M 为 COM14、G 为 COM20 和 ST-Link。固件构建为 Live52Bench07RetryReceiptCompactGuardShared 和 Live52RT07RetryReceiptCompactGuardShared。记录目录为 `outputs/live52-shared-20261222-125810`。

| 指标 | 无电机 5/1 | 实驱 9/2 |
| --- | ---: | ---: |
| 完成拍数 | 4096 | 3923 |
| G / M 重发计数 | 32 / 32 | 0 / 0 |
| M 最晚命令检查 | 4206 µs | 3613 µs |
| 最小命令余量 | 4794 µs | 5387 µs |
| 最小回执余量 | 1708 µs | 1809 µs |
| 施加边界距 10150 µs 上限 | 44 µs | 144 µs |
| 缺料 / 无效材料 | 0 / 0 | 0 / 0 |

实驱时限统计仅覆盖完成拍。两轮采样间隔最小值和最大值都为 20000 µs。无电机每 128 拍轮换注入四类 CRC 故障，末次在第 4096 拍 CONFIRM。逐拍数值与上一版 Compact 无电机首轮完全一致，按 LF 结尾的数值行计算 SHA-256 为 `03c74e010fe365d14bd085f9b4b98863454406c646339db396704a5a5a7645e6`。

### 第 3924 拍的两端快照

M 采样后 3039 µs 结束首次读取，未收到有效确认。G 在 CS 释放时有界轮询后仍检测到 BSY，SPI SR 为 0x80，RX DMA 余量为 41，已收到 24 字节。G 先触发 SPI 错误 7，随后报 414。该帧没有进入应用层 CRC 重发流程。M 在阶段 1 等待确认，采样后 9003 µs 记录命令超时 12。本拍未提交新指令。故障拍供电采样为 12.329 V。

| 方向 | 发送缓冲末 5 B | 接收缓冲末 5 B |
| --- | --- | --- |
| M → G READ | 00 B7 EB 2E F9 | 00 5B F5 97 7C |
| G → M RESULT | FF 00 73 8A C7 | FE 00 E7 15 8E |

双端发送缓存均通过软件 CRC32 校验，接收均失败。G 收到的末 4 B 与原序列右移 1 位一致，M 收到的末 5 B 与原序列左移 1 位一致。按 MSB 在先的单位错位模型，帧内从零计的第 136 至 159 位均可能，连续相同比特使具体位置无法唯一确定。这个现象与 G 侧多识别一次时钟边沿相符，实际波形及物理诱因仍未确认。实驱完成拍的最大绝对位置为 8.591 mm，最大绝对摆角为 0.35845°。日志没有外部扰动标记。

用本次 AXF 和原始收发字节在 Unicorn 下重放，复现 G 7/414、M 12、双方零重发。对照仿真将首笔传输结束时的 BSY 设为已清除，并假设其后传输无误，双方一次重发后进入待施加状态。未改动实板保护，未追加实驱。下一步宜在 G 端同步采集 SCK、NSS、MOSI、MISO 波形。

原始记录在各轮的 `summary.log`、`trace.log` 和 `M-tail.bin`。故障帧在实驱目录的 `G-failure.bin`、`M-failure.bin` 和 `fault-analysis.json`。转换后的 `data.csv` 按 mm、度和估算施加电压 V 列出完成拍，时间列按 20 ms 周期换算。故障拍未完成的字段在 `last24.csv` 留空。

<a id="mg1125"></a>

## MG1125 短帧候选版

构建参数 `--mg1125` 启用 Guard Shared 的全部重发和保护逻辑。仅 G、M 启用 `LIVE52_MG1125`。M 的 SPI1 使用 72 MHz / 64，标称 1.125 MHz，G 仍是从机。G–P1 UART 为 1 Mbps，G–P2 和 P1–P2 SPI 均为 4.5 MHz。P1、P2 的 HEX 与对应 Shared 版本完全一致。

| 版本 | 启动标识 | CRC 隐含模式 |
| --- | --- | --- |
| Live52Bench07RetryReceiptCompactGuardSharedMG1125 | 0x52584236 | 0xF2 |
| Live52RT07RetryReceiptCompactGuardSharedMG1125 | 0x52584D36 | 0xF1 |

G、M 必须配套。HELLO、PREVIEW、PREPARED、ARMED 和 START 沿用 64 B 长帧，含完整标识，按前 60 B 算 CRC32。运行帧采用小端编码，依次为 2 B 拍号（0 至 4095）、1 B 类型、载荷和 4 B CRC32。校验输入为 LE64(会话号)、模式字节、拍号、类型和载荷。会话和模式不占运行帧字节，首次使用时缓存前缀 CRC 状态，会话变更后更新。CRC 用于检错，不能提供对主动篡改的认证。

| 传输 | 载荷 | 长度 | 标称线时 |
| --- | --- | ---: | ---: |
| MEAS | 两个 int32 测量和 uint16 采样时刻 | 17 B | 120.9 µs |
| READ 双向交换 RESULT | 8 B 零占位，同时收到 Q32 指令 | 15 B | 106.7 µs |
| CONFIRM | 重复核对 Q32 指令，M 提供零占位时钟 | 15 B | 106.7 µs |
| APPLIED | Q32 请求、uint16 边界时刻、int32 PWM、uint32 母线毫伏、uint16 完成时刻 | 27 B | 192.0 µs |

正常拍 74 B，标称纯传输 526.2 µs，较上一版 116 B、2.25 MHz 多 113.8 µs。命令检查前增加 64 µs，回执部分增加 49.8 µs。一次结果重读额外 45 B，纯传输 320 µs，另有至少三个 100 µs 的片选间隔。64 B 启动帧纯传输约 455.1 µs，单笔 600 µs 超时保持不变。时限和开销均需实板测量。

会话或模式不一致会表现为 CRC 失败，无法单凭该帧区分旧会话和链路损坏。若拍号、类型和长度仍合法，可能消耗一次原有重发机会。校验失败的原始载荷不参与计算和施加。每拍最多一次恢复，测量重发须早于 2 ms，结果重读须早于 7.5 ms，最终命令检查须早于 9 ms。持续 BSY 仍触发 SPI 错误 7。未改变 GPIO 输出速度档位、施加时序、控制器或计算板协议。

### 构建与离线验证

```powershell
python tools/build_live52.py --mg1125 --bench
python tools/build_live52.py --mg1125
python tests/run_live52.py --mg1125
python tests/test_live52_guard.py --mg1125
python tests/test_live52_guard.py --mg1125 --bench
python tests/test_live52_cs.py --mg1125
python tests/test_live52_retry.py --mg1125
python tests/test_live52_reject.py Live52RT07RetryReceiptCompactGuardSharedMG1125 Live52Bench07RetryReceiptCompactGuardSharedMG1125
python tests/test_live52_budget.py
python tools/live52_budget.py --mg1125
```

主机回放可附加 `--trace <上一轮完整轨迹>`。ARM 仿真覆盖实际分频寄存器写入、启动长帧、会话与模式隔离、短帧错位、定时器回绕、重发及重复回执拒绝。离线汇总见 `Build/mg1125-verification.txt`。原版实驱首轮完成 32 拍，第 33 拍在读取结果时保护停机。无电机实测后使用 `python tools/check_live52_bench.py --mg1125 <记录目录>` 验证。

<a id="gpio10"></a>

## MG1125 GPIO10 对照版

使用 `--gpio10` 自动启用 MG1125，仅在 G、M 定义 `LIVE52_MG_GPIO10=1`。产物名称追加 GPIO10，保留原版实测对应的 AXF 和固件包。两版沿用相同的启动标识，比较实测时请核对固件哈希及 manifest.json 中的 `motor_gpio_mhz`，仅凭串口协议号无法区分。P1、P2 的 HEX 与原 MG1125 完全相同。

| 输出 | 引脚 | MG1125 | GPIO10 |
|---|---|---:|---:|
| SCK、MOSI | M PB3、PB5 | 50 MHz | 10 MHz |
| MISO | G PA6 | 50 MHz | 10 MHz |
| READY | G PB8 | 50 MHz | 10 MHz |
| CS | M PA15 | 2 MHz | 2 MHz |

保持 SPI 1.125 MHz、每拍 74 B 和约 526.2 µs 标称线时。输出档位仅在初始化时配置，未插入等待或修改电机 PWM、串口、重发和时限。仿真比较正常 READ 与 CONFIRM 两次交换的指令数，两版均为 G 11732、M 2984。此统计不包括物理边沿、DMA 延迟和空闲轮询。

### 片选检查

G 通过 PA4 的 EXTI4 双边沿中断观察硬件 NSS。无待处理位时直接返回。空闲时若两条边沿合并、最终仍读到高电平，只有 SPI、DMA、引脚和接收余量均通过原检查才允许继续等待，不能消费确认帧。一次有效低电平之后，如果有新的中断且再次读到低电平，现有快照无法排除帧被中断。即使 CNDTR 为 65，硬件也可能正在移入首字节。保留错误 2 和停机处理，不增加软件消抖或强制清除后续事件。

以原 MG1125 实驱会话 13/1 第 33 拍为回归用例，模拟两次低电平中断和已记录的寄存器值，复现 G 错误 2/414、160 B 快照和 M 帧错误 5。对照组使用相同指令、正常片选和完整帧，进入待施加状态。模拟仅验证软件处置，不能确定线路毛刺、真实边沿数量或 GPIO 改动的实板效果。

```text
python tools/build_live52.py --gpio10
python tools/build_live52.py --gpio10 --bench
python tests/test_live52_guard.py --gpio10
python tests/test_live52_guard.py --gpio10 --bench
python tests/test_live52_guard.py --gpio10 --cost
python tests/test_live52_cs.py --gpio10 -v
python tests/test_live52_retry.py --gpio10
python tests/test_live52_reject.py Live52RT07RetryReceiptCompactGuardSharedMG1125GPIO10 Live52Bench07RetryReceiptCompactGuardSharedMG1125GPIO10
```

主机协议回放和预算工具沿用 `--mg1125`。下方记录实驱首轮结果。

<a id="gpio10-drive"></a>

### GPIO10 实驱首轮 · 2026-12-22

使用 `python tools/build_live52.py --gpio10` 构建四板实驱包。G、M 更新并读回核验，P1、P2 原有固件与目标一致。由 M 板 PA5 触发，实驱会话 17/2 完成 4096 拍，G、M 均报告正常结束。本次直接进行实驱，未另跑 GPIO10 无电机实板轮次。

| 指标 | 实测 |
|---|---:|
| 采样间隔最小值 / 最大值 | 20000 / 20000 µs |
| M 最晚命令检查 / 最小余量 | 3641 / 5359 µs（第 1398 拍） |
| 最晚施加边界 / 距上限余量 | 10006 / 144 µs |
| 最晚回执 / 最小余量 | 10236 / 1764 µs |
| G 重发 / M 重发 | 0 / 0 |
| SPI 错误 / 片选故障 / M 帧错误 | 0 / 0 / 0 |
| 补料次数 / 缺料 / 无效材料 | 4094 / 0 / 0 |

最大绝对摆角为 0.33834°，最大绝对位置偏移为 10.986 mm。第 2049 至 4096 拍的位置读数均为 −10.986 mm。单次完成不能证明长期可靠性，也不能确定前一版第 33 拍故障的物理成因。

以下是本轮四板实驱 HEX 文件的 SHA-256。在独立工作目录从合并提交 `76f7f05` 重新构建后，四份 HEX 均与实测版本逐字节一致，解析后的程序区也与板端读回一致。请用这些校验值区分 GPIO10 和相同协议号的原 MG1125。

| 文件 | SHA-256 |
|---|---|
| G.hex | `94f5b5b4e14bca7ace17e630a283b9bf2874e10f607df0a9ff300c829a5b1885` |
| M.hex | `bb4432bea271ce740eba6e73a732dffb4512876d83826fd566561de96f14c492` |
| P1.hex | `1db73a4495bfd595cc5027a4477d810245a66a672da5e78ee5197367b427d317` |
| P2.hex | `0b4b1f9381ad29d268be0c2336efcf66061f59a17df3748d5e7bb6e9dadbadd8` |
