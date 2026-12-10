# IP570 Live52 S2 混合链路主机仿真

实际 WifiBench 传输代码的端到端模型入口为 `bench_sim.py`。下文的 `simulate.py` 用于早期链路估算和生成有线对照。最新固件的复测命令和测得的模型结果见[四板无线台架说明](../../docs/WIFI_BENCH.md)。

基线为 `GNYKCZ/board` 远程 `main` 的 `70f9a909a439d8b5e342695bfc4f7f28020bb460`。仿真从四板基线的 `Live52` Keil 工程读取 G、P1、P2 宏配置，以 GCC 编译这三块板的生产协议、材料补给和控制计算代码。主机 I/O 适配沿用 Profile 53 旧主机回归的寄存器替身思路，并按本仓库的板级头文件构建。仿真的传感输入为小幅确定性整数序列，母线设为 12 V。

M 由主机程序模拟。它按 20 ms 发出采样帧，经 2.25 MHz SPI 模型接收有效命令，按 9 ms 截止拒收迟到命令，使用生产 `MrDrivePwm` 换算 PWM 并发回模拟施加确认。G→M 与 M→G 使用同一次 SPI 事务。完整的 4096 拍还检查生产代码的终态握手。

## 执行

需要 Windows、Python 3.10+ 和与 Python 架构匹配的 MinGW GCC。`--cc`、`BOARD_HOST_CC` 或 `PATH` 可指定编译器。

```powershell
python -X utf8 tests/wifi_sim/simulate.py --slots 24
python -X utf8 tests/wifi_sim/simulate.py
```

`tests/Build/wifi_sim/summary.json` 保存各场景的完成数、首个失败拍号（从零起）、失败原因、命令 P99 和最大值、G 的最小下拍准备余量及各链路帧数、字节数和最大排队时间。每个场景另存逐拍 CSV。重复执行会覆盖本目录的结果，用 `--seed` 可以切换可复现的抖动序列。命令和模拟 PWM 逐拍与有线对照核对。

## 场景设定

| 场景 | G–P1、G–P2、P1–P2 |
| --- | --- |
| `wired` | 500 kbaud、8N1 UART 与两条独立 2.25 MHz SPI |
| `wifi-fast` | 单共享信道，24 Mbit/s，每帧 200 µs 固定开销和 0–50 µs 抖动 |
| `wifi-1mbps` | 同一模型以 1 Mbit/s 发送。ESP-NOW 的默认速率为 1 Mbit/s |
| `wifi-contention` | 24 Mbit/s，每帧 750 µs 固定开销和 0–300 µs 抖动 |
| `drop-*` | 依次在每条无线链路上丢弃实驱时段的第一笔事务并模拟等待结果 |

无线场景串行占用统一信道，每个有效载荷按两次本地转发、MAC 等合并开销和载荷发送耗时建模。这里的开销为场景输入。P1/P2 的成对交换按两份空口载荷计时，事务结束时同时向两个协议参与方交付。SPI 仅用于读回的空字节不计入空口。`drop-*` 为单次故障注入，无重发。

主机以 25 µs 推进时钟。固件计算在轮询内执行，Cortex-M3 的实际计算耗时、中断与 DMA 时序、ESP32 本地 SPI 桥、射频竞争与重传、报文加密及真实电机闭环均需另行测量或实现。命令时间只能用于比较所设场景。实际模块的空口速率和转发开销需要上台架采样，使用同一份有线记录做对照。

## 4096 拍仿真记录

使用默认种子 570。两个完整场景均通过终态握手，请求 Q32 与模拟 PWM 逐拍一致。

| 场景 | 完成拍数 | 命令 P99 / 最大值 | 结果 |
| --- | ---: | ---: | --- |
| `wired` | 4096 | 3.728 / 3.728 ms | 最小 G 下拍准备余量 6.225 ms |
| `wifi-fast` | 4096 | 3.678 / 3.753 ms | 最小 G 下拍准备余量 8.150 ms |
| `wifi-1mbps` | 1 | 8.178 / 8.178 ms | 第 2 拍到来时 G 尚未就绪 |
| `wifi-contention` | 0 | — | 第 1 拍到达 9 ms 时仍未收到命令 |
| `drop-*` | 各 0 | — | 三次独立注入均触发模拟 M 的命令截止 |

## 失败诊断与恢复复测

在 128 拍的无线对照中，首拍采样后传输 340247 字节，含阶段末的协议事务，平均约 2658 字节/拍。按 1 Mbit/s 计算，单靠载荷序列化就约需 21.3 ms/拍。该场景首个命令在 8.178 ms 到达，第二拍采样时 G 尚未就绪，报 405。在 24 Mbit/s、高开销场景里，首拍则因命令未赶上 9 ms 而终止。P1–P2 记录到的最大逻辑载荷为 747 字节，映射到单条 ESP-NOW 消息应使用支持 1470 字节的 v2.0。[Espressif ESP-NOW 文档](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/network/esp_now.html)

```powershell
python -X utf8 tests/wifi_sim/simulate.py --slots 128 --output tests/Build/wifi_recovery --cases wifi-fast wifi-1mbps wifi-contention wifi-6mbps wifi-12mbps wifi-24mbps-guarded drop-g-p1 drop-g-p2 drop-p1-p2 retry-g-p1 retry-g-p2 retry-p1-p2 retry-expired
```

| 调整场景 | 完成拍数 | 最大命令时间 |
| --- | ---: | ---: |
| 6 Mbit/s，200 µs 固定开销和 0–50 µs 抖动 | 128 | 4.303 ms |
| 12 Mbit/s，同上 | 128 | 3.878 ms |
| 24 Mbit/s，350 µs 固定开销和 0–100 µs 抖动 | 128 | 5.928 ms |
| 24 Mbit/s，三条链路各自注入一次丢失并限时补发 | 各 128 | 3.953、4.153、4.178 ms |
| 24 Mbit/s，补发等待超过命令期限 | 0 | M 在首拍触发命令截止 |

`retry-*` 模拟发现丢包并等待 300 µs 后单次补发，按共享信道再排队。预计补发完成与 M 的 SPI 读回触及截止时，模型放弃补发。该试验使用确定性的单次故障，尚未验证真实 ESP32 的丢包检测、序号去重或连续丢包恢复。实机使用该策略前，应以台架测到的报文耗时、确认延迟、完整命令时间和下一拍准备余量为准。

## 命令延迟分解

```powershell
python -X utf8 tests/wifi_sim/simulate.py --slots 128 --trace-slot 30 --output tests/Build/wifi_timing --cases wifi-fast wifi-54mbps wifi-24mbps-low-overhead wifi-24mbps-no-dummy
```

以第 31 拍为例。下表按实际时间区间计数，信道排队与其他帧占用重叠时只计一次。逐帧申请时间、空口区间和报文类型见 `summary.json` 的 `command_breakdown`。

| 默认开销场景 | M 的两次 SPI | 无线载荷发送 | 无线固定开销和抖动 | 其他模拟间隙 | 本拍命令延迟 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 24 Mbit/s | 456 µs | 202 µs | 2726 µs | 169 µs | 3553 µs |
| 54 Mbit/s | 456 µs | 94 µs | 2726 µs | 202 µs | 3478 µs |

该拍 G 先向 P1 下发输入并向 P2 发许可，然后 P1/P2 依次完成后缀、截断和两个 READY 阶段，G 收齐两份结果后由 M 发起 SPI 读回。四段 P1–P2 交换在 24 Mbit/s 下占用 1959 µs，其中三个单向阶段各含一个 SPI 占位帧。

`wifi-24mbps-no-dummy` 省去这三个占位的空口发送。模型仍把正确的零填充与 CRC 交给本地 SPI 接口，再触发协议完成事件。第 31 拍由 12 帧降至 9 帧，128 拍最大命令延迟由 3.703 ms 降至 2.953 ms，Q32 请求及模拟 PWM 与有线逐拍一致。真实 ESP32 桥接器需要按会话、拍号和阶段维护对应关系并反馈完成，具体控制报文及开销另行测量。

`wifi-24mbps-low-overhead` 将每帧固定开销假设由 200 µs 降到 100 µs，保留原抖动和帧数，128 拍最大命令延迟为 2.503 ms。该项给出每帧开销的敏感度，开销数值来自模型设定。真实桥接需要分段打点测量 STM32 交帧、ESP32 发送、对端收到与 STM32 消费的时间。

## 只替换一条板间链路

```powershell
python -X utf8 tests/wifi_sim/simulate.py --slots 128 --output tests/Build/wifi_peer_options --cases wifi-24mbps-no-dummy wifi-p1-p2-only wifi-p1-p2-only-low-overhead wifi-g-p1-only
```

所有场景保留 G–M 有线，按 24 Mbit/s、0–50 µs 抖动模拟无线。128 拍的请求和模拟 PWM 与有线对照逐拍匹配。

| 无线范围 | 每帧固定开销 | 命令 P99 / 最大值 |
| --- | ---: | ---: |
| 全有线 | — | 3.728 / 3.728 ms |
| 仅 P1–P2，省去空口占位 | 200 µs | 4.278 / 4.303 ms |
| 仅 P1–P2，省去空口占位 | 100 µs | 3.778 / 3.803 ms |
| 仅 G–P1 | 200 µs | 1.903 / 1.903 ms |
| 三条链路，P1–P2 省去空口占位 | 200 µs | 2.928 / 2.953 ms |

P1–P2 原有 SPI 同时移位双向字节，直接映射到单信道 Wi-Fi 后，每个有效方向都要占用一次空口。P1–P2 无线桥接仍须保持会话、拍号、阶段和发送方向，直到对端确认本轮状态才能向协议报告完成。模型保留截断与双方 READY，省去的帧只对应 SPI 占位。把传输确认合入后续有效帧需要等价性及丢失、重复、乱序测试，未包含在本对照中。

## P1–P2 可复用桥接代码

`Platform/WIFI/peer_radio.c` 编进主机仿真的 P1/P2 DLL。此模块校验原 SPI CRC，把有效帧加上 8 字节会话号和 4 字节方向序号。单向 SPI 事务的零占位由本地生成并补原 CRC。接收端跟踪每个方向的序号，拒收旧会话、乱序、CRC 错误或与当前 SPI 接收长度不符的有效帧。最近已接收的重复包返回独立结果，允许调用方再次确认而无需重复交给 SPI。补发预算以本地单调时钟计算，包含下游所需时间，且最多允许一次。

```powershell
python -X utf8 tests/wifi_sim/simulate.py --slots 128 --output tests/Build/wifi_bridge --cases wifi-fast wifi-24mbps-no-dummy wifi-peer-bridge retry-peer-bridge retry-peer-bridge-expired
python -X utf8 tests/wifi_sim/check_peer_radio.py tests/Build/wifi_bridge
python -X utf8 tests/wifi_sim/simulate.py --output tests/Build/wifi_bridge_full --cases wifi-peer-bridge
```

`wifi-peer-bridge` 让 P1/P2 的帧经过真实 C 编解码与接收序号检查，空口计入新增头部。三条链路依然经过无线时延模型。ESP-IDF 的 SPI DMA、READY GPIO、ESP-NOW 对端 MAC 验证、应用层确认与实际补发队列仍由硬件适配层实现。硬件适配器应在可信的启动握手后安装会话号，按方向保留未确认数据；本地完成事件需遵守原状态机的阶段和拍号。仿真里的补发触发和时钟仍由主机提供。
