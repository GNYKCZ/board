# IP570 四板无线台架测试

G、P1、P2 各配一颗 ESP32-S3-WROOM-1-N16R8。三对模块在 2.4 GHz 信道 6 上用加密 ESP-NOW 单播直连，业务发送配置为 24 Mbit/s。G–M 继续走原有 SPI。每块 STM32 与本机 ESP 使用 9 MHz SPI、CS、READY 和公共地。第一次测试断开电机动力，保留控制板与传感器供电。实机要分别验收接线、业务截止时间和机构控制效果。

## 烧录与接线

1. 拆掉 G–P1、G–P2 和 P1–P2 的旧板间信号线，保留 G–M。先烧录 STM32，再断电接入模块。旧版 P2 会把 PA8 驱动为输出，接 ESP 的 READY 前务必确认已换成 P2-WifiBench。
2. 用 SWD 将 G、P1、P2 各自的 `*-WifiBench.hex` 写入对应 STM32。M 使用现有配套公开测试种子版 Live52。归档里的 `M-Live52.hex` 为原版配套镜像，已经运行这一版的 M 可直接沿用。不要将 `WifiBridgeCheck` 回显镜像用于业务测试。
3. 三颗 ESP 烧同一份 Arduino 工程。开发板选 ESP32S3 Dev Module，16 MB Flash、OPI PSRAM。上板包预编译镜像对应原生 USB CDC。只有 USB 转 UART 接口的转接板，请在 Arduino 中关闭 USB CDC On Boot 并重新上传，才能从该接口运行配对工具。裸 WROOM 模组需要载板提供 3.3 V 稳压、EN、BOOT、下载接口和对应引脚。直接用 GPIO 编号核对载板丝印。
4. 接线后给各板上控制电源。在 Windows 上分别确认三颗 ESP 的串口号。配对工具使用的三个 USB 端口属于 ESP，另用 G 原有 USART1 调试口观察四板业务日志。G 的调试口速率为 115200。先关闭占用 ESP 串口的 Arduino 串口监视器。

| 信号 | G 或 P2 | P1 | 各自的 ESP32-S3 |
|---|---|---|---|
| SCLK | PB13 | PB3 | GPIO12 |
| MOSI | PB15 | PB5 | GPIO11 |
| MISO | PB14 | PB4 | GPIO13 |
| CS | PB12 | PA15 | GPIO10 |
| READY | PA8 | PB0 | GPIO4 |
| GND | GND | GND | GND |

## 在本机使用预编译包

解压后在解压目录打开 PowerShell。下面的 COM11、COM12、COM13 是占位符，替换为实物上的 G、P1、P2 三个端口。使用本机已安装的 esptool 5 给三颗 ESP 烧录保留 NVS 的分区镜像。原生 USB 进入下载模式时如端口变更，烧录后重新查询。

```powershell
Get-FileHash .\G-WifiBench.hex -Algorithm SHA256
python -X utf8 .\start_bench.py --list
$tool = 'E:\Arduino\BoardPackages\esp32\tools\esptool_py\5.3.1-cn\esptool.exe'
foreach ($port in 'COM11','COM12','COM13') {
  & $tool --chip esp32s3 --port $port write-flash --flash-mode dio --flash-freq 80m --flash-size 16MB 0x0 ESP32.ino.bootloader.bin 0x8000 ESP32.ino.partitions.bin 0xe000 boot_app0.bin 0x10000 ESP32.ino.bin
  if ($LASTEXITCODE) { break }
}
```

将哈希与包内 SHA256SUMS.txt 核对。若用 Arduino 上传，可跳过 esptool 命令。本机已有 pyserial 3.5。给模块配对并启动前，确保三块 STM32 都已运行 WifiBench，M 就绪并保留原启动按键条件。

```powershell
python -X utf8 .\start_bench.py --g COM11 --p1 COM12 --p2 COM13 --pair --monitor 120
```

首次使用 `--pair` 会设置角色，为三对模块分别生成随机密钥，并写入模块的 NVS。脚本先验证六个方向的 759 字节 ping，再用同一随机会话号依次启动 P1、P2、G，并检查每块的本地 SPI 握手。以后全套复位再运行时去掉 `--pair` 即可复用配对。只测无线连通性时加 `--check-only`。模块 LAN 侧不需要手机热点。若用串口手工设置，可按 ESP32/README.md 配置角色、对端，然后分别给 P1、P2、G 发送 `bridge XXXXXXXX`，三处使用同一新生成的非零八位十六进制会话号。

## 首次实机验收

- ESP 三端报告相同 `run`、`rate=24M`、`fault=0`、`spi_online=1`，`cells` 连续增长。记录 `tx`、`rx`、`retries`、`duplicates`、`rx_queue_drops` 和 `max_cell_us`。最后一项为该 ESP 收到的相邻 SPI 事务完成间隔最大值，包含 STM32 执行业务时的空隙。
- G 输出 `FOUR BOARDS READY; PRESS M KEY PA5` 后，保持电机动力断开，按原操作准备传感器与机构，按 M 的 PA5 按键。使用原有传感器捕获、姿态及电压条件。当动力断开使原采样或启动条件无法满足时，记录实际拒绝原因。不要短接就绪信号或跳过截止保护。
- 验收记录包括 4096 拍计数、终态、M 的采样到命令时间及最坏值、每拍约 10 ms 的施加时点、下一拍是否能在 20 ms 开始。G 的 READY 只表示准备就绪。掉包、无线拥塞或局部复位后，结合 M 的 9 ms 截止、G 的错误码和三端状态判断此次实验结果。停机排查后整套复位，用新的会话号启动。
- `g_wifi_fault` 可在对应 STM32 AXF 的 SWD 调试中读取。31–33 表示本地块校验、序号或分段顺序异常，41–43 表示本地 SPI 故障、停顿或启动失败。ESP 的 51 表示无线发送确认超时，61–64 表示 SPI 块或本地队列故障。用逻辑分析仪同时查看 CS、SCLK、READY，核对 9 MHz、每笔 64 字节和相邻事务间隔。结束后保留串口报告和 M 原始日志。

## 软件实现与复测

本次端到端模型在 24 Mbit/s、每帧 200 µs 固定开销叠加 0–50 µs 抖动、每 100 µs 完成一笔本地 SPI 的条件下跑满 4096 拍并完成终态握手。命令 P99 为 7.378 ms，最大 7.478 ms，G 最小下拍准备余量 2.550 ms。每拍控制请求、模拟 PWM 和施加偏移均与有线参考一致。一次丢失数据包或单独确认包的两项 128 拍回归也全部完成，最大命令延迟分别为 8.178 和 8.378 ms。更密集丢失或将无线固定开销提高到 750 µs 时，首拍触发 M 的命令截止保护。将本地 SPI 事务间隔设为 150 µs 时，完成两拍后触发 G 错误 405。模型按 25 µs 推进，不模拟 Cortex-M3 指令执行时间、电机动力学或现场 RF 竞争。

`WifiBench` 从 Live52 的 Keil 工程读取计算代码和编译宏，独立构建板级初始化和三个无线接口。P1–P2 保留全双工业务语义，将全零占位压缩为短消息，接收端按原长度重建并校验。G–P2 的显式结果可由 P2 提前发送，启动阶段保留上一笔 SPI 应答。每个无线方向有序号、会话号和确认，重复数据可再次确认，业务只接收一次。空口收到数据后先存入本地队列，再确认。STM32 继续检查帧内容、长度和状态。M 的采样、PWM 和截止判定使用原版代码。

业务模式等待确认 1.6 ms 后允许一次重发。当前设置优先给短命令留出重发时间。在无注入丢包的 4096 拍模型中，P2 有 3776 次因确认迟到而重发，接收方均已去重。上板需把三端重发计数与截止余量一起记录。

在仓库根目录执行以下命令可重建 STM32 镜像、运行寄存器测试并运行无线业务模型。Keil 工程与带符号 AXF 位于 tests/Build/WifiBench 下各板目录。模型使用真实 G/P1/P2 计算代码、STM32 无线适配器及 Arduino 桥接代码，替代 Wi-Fi 驱动、SPI 硬件和 M 的物理采样及执行过程。

```powershell
python -X utf8 tests/wifi_sim/build_wifi_bench.py
python -X utf8 tests/wifi_sim/build_bridge_probe.py --host-only
python -X utf8 tests/wifi_sim/check_arduino_radio.py
python -X utf8 tests/wifi_sim/simulate.py --slots 4096 --cases wired --output tests/Build/bench-reference
python -X utf8 tests/wifi_sim/bench_sim.py --slots 4096 --cell-us 100 --stagger 300000 --reference tests/Build/bench-reference/wired.csv
```
