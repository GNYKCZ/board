# IP570 四板无线控制（M STM32 + G/P1/P2 ESP32-S3）

基于 `E:\secure\board-p25519`（`main` `34f5c94`，半诚实优化基线 `Live52RT07RetryReceiptCompactGuardSharedMG1125GPIO10CPlus`），**不包含 `r3-v45` 主动安全代码**。现已实现并实机验证 **20/11 ms 无线全闭环倒立摆控制（`wlive11`，4,096 / 4,096 步 = 81.92 秒连续满跑，`99.49%–99.54%` 按期交付率，0 故障）**。

## 架构与连接

- **M（STM32F103C8 / C03C + IP570）**：运行实驱或无电机 `M.hex`，保留 20.000 ms 硬件定时采样、±20° 摆角保护、7–14 V 供电保护和 PA5 按键接管流程；无线模式（`FC_WIRELESS_20_13=1, FC_WIRELESS_APPLY_MS=11`）采用 `10,850 µs` 命令截止、`11,000 µs` 精确施加边界（`11,106 µs` 硬件锁存）、`13,000 µs` 确认截止，并在偶发无线长尾时通过 2 槽同步传感器缓存（`WlStashSlot`）保持零畸变 20 ms 观测器递推与安全 0 V 降级。
- **G / P1 / P2（三颗 ESP32-S3-WROOM-1-N16R8）**：直接运行 Live52 两状态 RT07 控制与两方秘密共享计算，**无中间 STM32**。
- **唯一有线连接（M → ESP-G，SPI1 模式 0，1.125 MHz，短帧 `LIVE52_MG1125` + `LIVE52_GUARD`）**：
  - `PB3 → GPIO12` (SCK)
  - `PB5 → GPIO11` (MOSI)
  - `PB4 ← GPIO13` (MISO)
  - `PA15 → GPIO10` (CS)
  - `PA14 ← GPIO4` (READY，高有效)
  - `GND ↔ GND`（每颗 ESP 用自身 USB 供电，不要互连 5V/3.3V 电源脚；运行期间拔掉占用 PA14 的 SWD 线）
- **全部无线连接（ESP-NOW v2 加密直连，无路由器）**：G↔P1、G↔P2、P1↔P2。复用既有 NVS 命名空间 `boardwifi`（`role`、`G`、`P1`、`P2`、`auto`、`fc_ch`、`fc_pwr`、`fc_rate`）及本地私密 `ESP32/BenchPmk.h`（严禁提交）。

## 已落地的跨层计算与无线协议优化

1. **协议与帧精简**（源自 `board-p25519` `34f5c94`）：`LIVE52_RECEIPT`、`LIVE52_COMPACT`、`LIVE52_GUARD`、`LIVE52_SHARED_RETRY`、`LIVE52_MG1125`、`LIVE52_MG_GPIO10`。
2. **ESP32-S3 专项计算优化**（`LIVE52_ESP32_FAST=1`，不影响 STM32 后端）：针对 Xtensa LX7 的 `p25519.c` `mull/muluh` 乘法与无分支约减优化、`IRAM_ATTR` 热路径、`ESP_WIFI_IRAM_OPT=1`、`ESP_COEX_SW_COEXIST_ENABLE=0`、`SPIRAM=0` 及 `-O2/-O3` 性能编译，P1+P2+G 关键路径纯计算总耗时约 `0.45 ms`。
3. **4 跳无线关键路径与合包调度**（`FC_WIRELESS_20_13=1`）：
   - **省去 `P1→P2 0x05 READY1`（5 跳 → 4 跳）**：`P1` 本地完成 0 载荷 `READY1/READY2` 直接发 `0x06 OUTPUT`；`P2` 基于已验证的本步 `TRUNCATION` 帧头本地合成 `READY1`，按 **`PAIR (138 B)` 优先于 `0x38 RESULT (45 B)`** 发包，使 `P2→G 0x38` 与 `P1` 尾段计算并行重叠，网关仍严格双收 `0x06 + 0x38` 才提交。
   - **P2→P1 双帧合包（`TAG_P1P2_PAIR`, 138 B）**：`g_pairWaitUs = 8,000 µs` 配合 G 端先发 `P1 (0x01)` 再发 `P2 (0x36)`，达成 **99.98%–100.00%** 合包率。
   - **G→P2 维护合包（`TAG_GP2_BUNDLE`, 334 B）**：在 `GW_FLOW_APPLY` 期间（`stock > 0`）延迟补料并在 `radio_link.cpp` 启用 `BundleWaitUs = 250 µs`，将 `45 B DRIVE_SHARE` + `289 B REFILL` **100.00%（4,094/4,094）** 合并为单帧发送。
   - **零风暴捎带 ACK 与保守重传**：全链路 `AckHoldPiggyUs = 22 ms` 彻底消除纯 ACK 洪泛；仅在 4 类自带回包捎带 ACK 的请求帧上启用 `12–16 ms`（`onSent` 后计时）快速重传，`macfail` 350 µs 立即补发。
4. **主动多信道/多速率射频探测**：`radio_link.cpp` 内置独立于控制序列号的 `TAG_PROBE_REQ/RSP`（`probe <count> <gap_ms>`），配套 `Esp32FourBoard/probe_rf.py` 自动执行 300 包全信道（1–13）+ 多速率（0–8）主动压测并锁定最优射频参数（当前实验室最优：`ch=10, pwr=78, rate=1 MCS4_LGI`）。

## 构建、烧录与测频

```powershell
# 1. 构建无线带电机 wlive11（或无电机 wbench11）四板产物（ESP-IDF + Keil UV4）
py -3.11 -B -X utf8 Esp32FourBoard/build_idf.py --mode wlive11 --channel 10 --power 78 --rate 1

# 2. 烧录三颗 ESP32-S3（仅写 0x10000 应用区，保留 NVS 配对）与 STM32 M
py -3.11 -B -X utf8 Esp32FourBoard/flash.py --mode wlive11 --role G  --port COM17
py -3.11 -B -X utf8 Esp32FourBoard/flash.py --mode wlive11 --role P1 --port COM18
py -3.11 -B -X utf8 Esp32FourBoard/flash.py --mode wlive11 --role P2 --port COM19
py -3.11 -B -X utf8 Esp32FourBoard/flash_m.py --mode wlive11 --port COM14

# 3. 300 包多信道/多速率主动射频探测并自动锁定最优配置到三板 NVS
py -3.11 -B -X utf8 Esp32FourBoard/probe_rf.py --count 300 --gap 10 --power 78 --lock
```

串口调试命令（115200 8N1）：`status`、`stats`、`clearstats`、`trace`、`scan`、`probe <count> <gap_ms>`、`channel <1..13>`、`power <8..80>`、`rate <0..8>`、`pairwait <0..12000>`、`reset`。

## 实测验证结论

完整实测数据与原始转储归档见 `Esp32FourBoard/results/live_20_11_summary.md`：
- **Run 4 / Run 5（真机带电机 4,096 步 = 81.92 秒，连续两轮）**：四板 `0` 故障，按期交付率 **`99.49%`（`wl_miss=21`） / `99.54%`（`wl_miss=19`）**，`bundle = 4,094/4,094 (100%)`，`pairs = 99.98%–100%`，采样间隔严格 `20,000 µs`，施加边界 `11,106 µs`，稳态小车位置 `-1.95..-0.87 mm`、摆角 `±0.08°` 内。
- 有线与无电机 20/10 基线防回归检查：`py -3.11 -B -X utf8 experiments/wifi2010/verify.py`。
