# IP570 ESP32-S3 桥接接线与上电核对

当前分支提供主机仿真、P1–P2 可复用编解码，以及独立的 `WifiBridgeCheck` 本地 SPI 联调固件。Keil 的 `Live52` 仍使用有线驱动。STM32 联调 HEX 已用 ARM Compiler 5 构建，ESP32 可使用 [Arduino 共用联调工程](../ESP32/README.md)。下表是联调固件使用的引脚，STM32 作 SPI 主机、ESP32-S3 作 SPI 从机。每块板各有一颗 ESP32-S3。

四板无线业务使用单独的 `WifiBench` 镜像和相同的接线。烧录、配对、启动和验收见[四板无线实测说明](WIFI_BENCH.md)。

## 本地 SPI 候选引脚

适用对象为 ESP32-S3-WROOM-1-N16R8 或引出对应 GPIO 的转接板。表中 GPIO 是芯片信号名，和转接板的排针编号分别核对。

| 信号 | G STM32（SPI2） | P1 STM32（重映射 SPI1） | P2 STM32（SPI2，改主机） | ESP32-S3 | 方向 |
| --- | --- | --- | --- | --- | --- |
| SCLK | PB13 | PB3 | PB13 | GPIO12 | STM32 → ESP32 |
| MOSI | PB15 | PB5 | PB15 | GPIO11 | STM32 → ESP32 |
| MISO | PB14 | PB4 | PB14 | GPIO13 | ESP32 → STM32 |
| CS | PB12 | PA15 | PB12 | GPIO10 | STM32 → ESP32 |
| READY | PA8 | PB0 | PA8 | GPIO4 | ESP32 → STM32 |
| GND | 本板 GND | 本板 GND | 本板 GND | 模块 GND | 本板共地 |

- G 的 SPI1 `PA4–PA7`、`PB8 RESULT_READY` 和 DMA1 Ch2/3 继续给 M。G 本地 ESP32 可使用 SPI2、DMA1 Ch4/5，READY 用默认 PA8。P1 本地 SPI1 使用 Ch2/3 并保留 SWD。P2 本地 SPI2 使用 Ch4/5，切换后释放原 SPI1 板间通道。
- **P2 的 `Live52` 把 PA8 配为推挽输出，同时 SPI2 作为从机。** `WifiBridgeCheck` 把 P2 的 PA8 配为输入、SPI2 配为主机，并跳过旧 P2 SPI1 初始化。使用 ESP32 READY 输出前先确认 P2 运行的是联调镜像，并拆开对应的旧板间信号线。G 保留了 G–M SPI1 驱动，联调期间不给 M 发布控制命令。
- ESP32 候选 GPIO 没用 `GPIO0/3/45/46` 启动绑带、`GPIO19/20` USB 或 N16R8 的 `GPIO35–37` PSRAM 引脚。实际转接板丝印、引脚引出和上电电平仍需核对。CS 空闲高，READY 空闲低，SPI 使用 3.3 V 信号。裸模组另需按规格实现 EN、BOOT、烧录和电源，3.3 V 供电按乐鑫至少 500 mA 的指南设计。 [模组规格书](https://documentation.espressif.com/esp32-s3-wroom-1_wroom-1u_datasheet_en.pdf) · [ESP32-S3 供电指南](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32s3/schematic-checklist.html#power-supply)

## 初始化和接入顺序

1. 上电时 ESP32 的 READY 输出保持低，STM32 配置 READY 为输入、CS 输出为高。配置 SPI 主从后先验证固定测试帧。ESP32 的收发缓冲使用 DMA 可访问的 4 字节对齐存储，每笔本地传输补齐到 4 字节倍数，应用层用有效长度校验。ESP32 预装收发描述符后才置 READY 高。 [ESP-IDF SPI 从机 DMA 约束](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/spi_slave.html#restrictions-and-known-issues)
2. Wi-Fi 启动后在同一 2.4 GHz 信道登记三对 ESP-NOW v2 加密对端，确认角色、MAC、信道和速率，再开放运行队列。用可信的四板启动握手绑定会话号。现有 `PeerRadio_Init` 只初始化 P1–P2 方向序号和会话过滤；配对、SPI DMA、本地 READY 和收发队列由设备应用实现。
3. 运行中按会话、拍号、阶段检查数据。无线断开、任一端复位或会话不一致时撤回 READY，丢弃旧队列，再走新会话和板间握手。M 按原有的 9 ms 截止判定进入停机。实物验收先断开电机动力，测完成 4096 拍以及共同时间基准下的 20 ms 下拍就绪。

## 本地 SPI 联调固件

```powershell
python -X utf8 tests/wifi_sim/build_bridge_probe.py
```

该命令执行寄存器模型并生成 `tests/Build/wifi_registers/{G,P1,P2}/*-WifiBridgeCheck.hex`。可用 `--host-only` 只跑寄存器测试。模型基于 STM32F103 的设备头文件，执行固件的请求循环和 ESP32 回显缓冲交换，由模型注入 GPIO、DMA 和 SPI 寄存器标志。测试覆盖首尾回包损坏、READY 拒发、CS 建立、DMA 收尾、16 位计时回卷、SPI/DMA 故障与超时后的停止。

每块 STM32 连发 4096 个 64 字节请求。首笔忽略 MISO，此后发送第 n 帧时逐字节核对第 n−1 帧，最后追加一笔全零传输读回末帧。DMA 外设地址在初始化时设置。ESP32 等 DMA 完成后交换收发缓冲，短帧或无效请求仍返回全零。每板从 8192 笔减到 4097 笔，保留全部 4096 次校验。按 4.5 MHz 计算，纯移位总时间从 932.07 ms 降至 466.15 ms，另计 READY、CS 和软件处理。这种重叠要求下一帧可以提前生成，业务中依赖上一帧结果的阶段仍需等待。

STM32 每次读到 READY 高并启用传输后，必须先观察该信号拉低才接受下一次 READY。PA8/PB0 的下降沿锁存在 EXTI 挂起位，短低脉冲也能在下一次轮询消费，且保留 G–M 的 EXTI4 配置。CS 建立时间从拉低后的首次轮询开始计，等待至少 2 µs 才开启 SPI DMA 请求。上板仍需用逻辑分析仪核对两端 READY、电平、CS 和 SCLK。 [STM32F103 参考手册](https://www.st.com/resource/en/reference_manual/rm0008-stm32f103xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=213) · [ESP32-S3 SPI 握手](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/spi_slave.html)

ESP32 对端可用 Arduino 工程的初始回显模式，或在 ESP-IDF 5.5 环境下编译 `Platform/WIFI/esp32_probe`。两者都用 READY 和 SPI DMA 将每个 64 字节请求在下一笔传输返回。用 SWD 观察 STM32 的 `g_bridge_probe_completed` 和 `g_bridge_probe_status`，完整通过时分别为 4096 和 2。三链路业务测试使用 WifiBench 和 Arduino 的 bridge 模式。

## 对现有仿真的解读

真实 G/P1/P2 业务代码和桥接 C 编解码已在主机长跑，仍以模拟 M 和无线事件推进。需上板测 STM32 计算、DMA 和中断、ESP32 本地收发、真实信道竞争和确认抖动、复位以及 PWM 物理时序。主机测试可显式加入本地 SPI 两端移位和软件准备的假设，用来判断时序对桥接开销是否敏感。

```powershell
python -X utf8 tests/wifi_sim/simulate.py --slots 128 --output tests/Build/wifi_readiness --cases wifi-peer-bridge wifi-local-spi-2250000 wifi-local-spi-4500000 wifi-local-spi-9000000 retry-peer-bridge retry-peer-bridge-expired
```

本地 SPI 模型按每笔最大帧长度补齐到 4 的倍数，发送端与接收端各计一次移位和 50 µs 准备。以模型里的无线包长近似本地传输长度。两侧准备占用各自本地时间，空口仍串行共享。原 200 µs 固定开销与 0–50 µs 抖动保留，新增 SPI 是敏感度假设，实测分段后应替换原聚合开销，避免重复计入。

| 本地 SPI 假设 | 128 拍最大命令延迟 | G 最小下拍准备余量 |
| --- | ---: | ---: |
| 无独立本地 SPI 开销 | 2.978 ms | 8.150 ms |
| 2.25 MHz | 6.078 ms | 0.500 ms |
| 4.5 MHz | 4.828 ms | 4.675 ms |
| 9 MHz | 4.203 ms | 6.250 ms |

四组 128 拍均完成且逐拍请求和模拟 PWM 与有线一致。G 的准备余量是主机模型中的 G 状态观测。四板联合就绪和 9 MHz 实际信号完整性需另验。
