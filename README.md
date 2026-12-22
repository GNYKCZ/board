# IP570 Profile 52 S2 · RT07 单次重发基线

**C+ 四板移植**　[MG1125 GPIO10 两状态 3×5](docs/LIVE52_CPLUS.md) 的新构建选项为 `--cplus`，无电机版追加 `--bench`。G、P1、P2 使用 Cortex-M3 汇编，M 沿用对应的 GPIO10 镜像。[C+ 无电机和实驱](docs/LIVE52_CPLUS.md#cplus-measured)各通过 4096 拍，实驱会话 25/2 最小命令余量为 5668 µs，运行中无丢拍或重传。

**原版实驱对照**　[MG1125 GPIO10](docs/LIVE52_DRIVE.md#gpio10-drive) 于 2026-12-22 完成 4096 拍，零故障、零重发，最小命令余量 5.359 ms。使用 `python tools/build_live52.py --gpio10` 生成四板实驱包，附加 `--bench` 可构建禁用电机的版本。

默认 Keil 工程和无参数构建的四板实驱基线为 **Live52RT07Retry**，标签为 `live52-rt07-retry`。直接编译下列 Keil 工程，或运行 `python tools/build_live52.py`。使用同一套 [G、M、P1、P2 实测 HEX 和校验清单](firmware/live52-rt07-retry/README.md)。

G↔P1 为 1 Mbit/s，P1↔P2 和 G↔P2 为 4.5 MHz，M↔G 为 2.25 MHz。测量帧仅 CRC 失败时允许一次受时限约束的重发。使用公开测试种子，尚未加入主动篡改防护。

[实驱记录](docs/LIVE52_DRIVE.md)中，同版五次实驱有四次完成 4,096 拍，一次在第 11 拍超时停机，原因待查。最后三轮连续通过，最小命令余量 4.957 ms。另一次自然重发成功，余量 4.126 ms。以上为观测值。参见[计算与通信预算](docs/LIVE52_RT.md)和[无电机对照](docs/LIVE52_BENCH.md)。

四块板分别负责网关调度、传感与电机执行，以及两方协议计算。G 启动时预装 **两拍**，材料池仍为 **四槽**。实驱使用 20 ms 周期，计划运行 4,096 拍。

| 板 | 职责 | Keil 工程 | 目标 |
| --- | --- | --- | --- |
| G | 网关、材料生成与补料调度 | [G.uvprojx](Gateway/G.uvprojx) | `Live52RT07Retry` |
| M | 传感器采样与电机执行 | [M.uvprojx](motor/USER/M.uvprojx) | `Live52RT07Retry` |
| P1 | 协议计算方 1 | [P1.uvprojx](P1/P1.uvprojx) | `Live52RT07Retry` |
| P2 | 协议计算方 2 | [P2.uvprojx](P2/P2.uvprojx) | `Live52RT07Retry` |

连接顺序为 M↔G、G↔P1、G↔P2 和 P1↔P2。源码内部的 `THREE_BOARD` 标识指 G、P1、P2 协议子系统。完整实驱原型还包括 M，四个工程都需参与构建。

## 方案二 · RT07 两状态回执前缀

从仓库根目录执行。默认四个 Keil 工程仍构建上方封存基线。下面两条构建命令各自生成配套的 G、M、P1、P2，沿用链路掩码 7、单次测量重发、两拍预装、四槽和 9 ms 命令截止。

```powershell
python tools/build_live52.py --receipt --bench
python tools/build_live52.py --receipt
python tests/run_live52.py --receipt
python tools/live52_budget.py --receipt
```

无电机包为 `Build/Live52Bench07RetryReceipt/Live52Bench07RetryReceipt.zip`，握手标识 `0x52584232`。实驱候选包为 `Build/Live52RT07RetryReceipt/Live52RT07RetryReceipt.zip`，标识 `0x52584D32`。每包附四板 HEX 和 SHA-256。两版均待上板复测。无电机日志用 `python tools/check_live52_bench.py --receipt <记录目录>` 核验。

[离线生成器](tools/live52_receipt.py) 读取 RT07 的 Q16 矩阵和 Q30 增益，按精确分数合并后一次舍入到 Q16。在 `Build/receipt` 下分别生成网关会话、两方矩阵份额和主机参考。G 仅分发 M 确认的实际电压份额，P1 从同一拍号和启动代号生成掩码，P2 接收互补份额。首拍按接管时的零电压初始化。后续前缀使用两项内部状态和上一拍回执，后缀使用位置和摆角。仅前两行截断并提交，末行输出 Q32 电压请求。此实验使用可复现的公开测试材料，G 固件去除了明文 L，部署保密性仍取决于独立的秘密配发。

| 每拍项目 | RT07 基线 | 方案二 |
| --- | ---: | ---: |
| 主矩阵与状态截断行数 | 4×5，3 行 | 3×5，2 行 |
| G 到 P2 的反馈帧 | 115 B | 51 B |
| 两方前缀 / 截断帧（含 CRC） | 747 / 107 B | 587 / 75 B |
| 单组材料有效载荷 | 320 B | 224 B |
| 命令段纯传输估算 | 1997.8 µs | 1940.9 µs |
| PWM 边界到准备完成纯传输估算 | 1950.0 µs | 1551.8 µs |
| G / P1 / P2 链接 RAM | 14336 / 17616 / 17776 B | 13392 / 15992 / 16144 B |

[五轮基线](docs/live52-rt07-runs.csv)中 4 轮完成，最小实测命令余量 4.126 ms，其中无重发完整轮最小 4.957 ms。会话 38/1 在第 11 拍停机。方案二余量需由 M 的 `9000 - checked_us` 重新计算。按[仿真依赖说明](docs/LIVE52_RT.md)安装依赖并构建两版后，`python tools/bench_live52.py --receipt` 比较 ARM 指令数，`python tests/test_live52_retry.py --receipt` 检查重发状态机。

主机测试可追加多次 `--trace <trace.log>`。在 37/1、39/1、40/1、41/1 的 16,384 拍记录上，[同输入对照](tests/receipt_reference.py)使用零初态、相同截断偏移和显示精度的施加电压。每轮请求电压平均绝对差 1.014–1.104 mV，最大绝对差 5.380 mV。回放固定使用既有轨迹，闭环表现需另测。

## 方案二紧凑版 · RT07 ReceiptCompact

构建参数 `--compact` 自动启用方案二和 RT07 单次重发。四块板使用同一包，保留默认工程和原方案二以便对照。

| 链路或耗时 | 原方案二 | 紧凑版 |
| --- | ---: | ---: |
| M ↔ G 测量 / 读结果 / 施加回执 | 64 / 64 / 64 B | 28 / 24 / 40 B |
| G ↔ P1 输入 / 输出 / 前缀完成确认 | 75 / 43 / 19 B | 69 / 37 / 13 B |
| G ↔ P2 许可 / 输出 / 施加份额 | 19 / 51 / 51 B | 13 / 45 / 45 B |
| P1 ↔ P2 前缀 / 后缀 / 截断 / 每个 READY | 587 / 75 / 75 / 11 B | 581 / 69 / 69 / 5 B |
| G ↔ P2 材料分片 / 查询 / 库存 | 75 / 19 / 31 B | 69 / 13 / 25 B |
| 采样到命令的纯传输估算 | 1940.9 µs | 1508.0 µs |
| PWM 边界到准备完成的纯传输估算 | 1551.8 µs | 1385.1 µs |
| 一组补料的纯传输估算 | 622.2 µs | 558.2 µs |

M 与 G 在启动时确认完整配置。HELLO 和预览保留 64 B。运行帧保留 2 B 拍号、1 B 模式、1 B 类型、8 B 会话和末尾 CRC32。测量省去角度采样年龄和离散度，回执省去原始电源读数。M 仍做本地检查，G 仍核对请求、PWM、供电和时间。仅测量 CRC 单独失败允许一次限时重发。

G 与两块计算板使用启动版本 9。控制拍号以 2³² 为起点传输 0–4095 的偏移，解码后恢复完整拍号，越界拒绝。库存查询序号独立计数，范围 1–65535。保留原有会话绑定、启动代号、CRC16 和两次 READY 提交检查。采用公开测试种子，CRC 只用于检错，当前原型没有主动认证。

```powershell
python tools/build_live52.py --compact --bench
python tools/build_live52.py --compact
python tests/run_live52.py --compact
python tools/live52_budget.py --compact
python tools/bench_live52.py --compact
python tests/test_live52_cs.py --compact
python tests/test_live52_retry.py --compact
python tests/test_live52_reject.py Live52RT07RetryReceiptCompact Live52Bench07RetryReceiptCompact
```

无电机包在 `Build/Live52Bench07RetryReceiptCompact`，握手标识为 `0x52584233`。实驱候选包在 `Build/Live52RT07RetryReceiptCompact`，标识为 `0x52584D33`。无电机版已完成两轮四板测试，实驱候选版两轮均在 M↔G 读取结果阶段保护停机，尚未通过 4096 拍实驱验证，见[实驱故障记录](docs/LIVE52_DRIVE.md#compact-drive)。无电机日志用 `python tools/check_live52_bench.py --compact <记录目录>` 核验，预期 4096 拍和 32 次故障注入恢复。

主机测试追加 `--trace <trace.log>` 会同时构建原方案二做逐拍比较。四份历史轨迹的 16,384 拍 Q32 请求和两路截断偏移完全一致。ARM 仿真中，等长 60 B 的 CRC32 从 669 条指令降到 489 条，截断准备从 3044 条降到 2656 条。仿真指令数与传输预算均不能代替上板测得的命令余量。各段允许重叠，实测余量按 M 的 `9000 - checked_us` 计算。

### 2026-12-21 四板无电机实测

三组均为 RT07、20 ms 周期、4,096 拍，固定输入，每 128 拍注入一次测量 CRC 错误。首行为归档的三状态对照。后两行使用同一套两状态紧凑版 HEX，两轮之间复位四板。时间单位为 µs。

| 版本及会话 | M 最晚检查 | 最小命令余量 | G 最长准备 | G 最短拍间隔 | M 最晚确认 | 最小确认余量 | 最晚虚拟 PWM 边界 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Bench07Retry 33/1 | 4947 | 4053 | 4874 | 4950 | 10404 | 1596 | 10106 |
| Bench07RetryReceiptCompact 45/1 | 3555 | 5445 | 3425 | 6439 | 10300 | 1700 | 10106 |
| Bench07RetryReceiptCompact 46/1 | 3560 | 5440 | 3421 | 6441 | 10300 | 1700 | 10106 |

两轮分别在第 1408、3840 拍达到最晚检查，均为注入拍。64 次重发全部恢复，无缺拍、断料、无效补料和 SPI 故障。虚拟 PWM 边界距 10150 µs 上限仍只有 44 µs。与归档三状态对照相比，最小命令余量增加 1387 µs，包含控制器降维和帧压缩等全部变更。未单独测量每项优化的收益。

两轮 4096 行位置、角度和虚拟施加电压记录逐行一致。按数值行加 LF 计算的 SHA-256 为 `03c74e010fe365d14bd085f9b4b98863454406c646339db396704a5a5a7645e6`。同输入下，与三状态对照的虚拟施加电压显示值相比，平均绝对差 1.259 mV，最大 6.6 mV。原始记录和四板备份存放于工作区 `outputs/live52-compact-20261221-214852`。

[构建说明](docs/IP570_PROFILE52_S2.md) · [主控与底板原理图、芯片手册](docs/hardware/ip570/README.md)

### 方案二 Guard 候选版

`--guard` 基于 `--compact`，在 G 校验 READ 后增加 24 B 确认。M 核对同一会话、拍号和 Q32 指令后才安排施加。计算板协议、9 ms 截止和默认 RT07 工程保持不变。新旧 G、M 不能混用。当前仅完成离线验证，详见[确认流程、验证命令和故障快照](docs/LIVE52_DRIVE.md#guard-drive)。

### 方案二 Guard Shared 候选版

`--shared` 让 MEAS、READ、RESULT 和 CONFIRM 每拍共用一次限时重发。正常拍沿用 Guard 的帧长和传输次数。M 在 2 ms 前发起测量重发，或在 7.5 ms 前发起结果重读，最终截止仍为 9 ms。双端版本标识已更新。详见[重发条件、时序和离线验证](docs/LIVE52_DRIVE.md#shared-retry)。无电机已通过 4096 拍，实驱在第 3924 拍触发保护，见[四板实测和双端错位快照](docs/LIVE52_DRIVE.md#shared-drive)。

### 方案二 MG1125 候选版

使用 `--mg1125` 可在 Guard Shared 上保留 2 B 拍号、将会话与模式纳入本地 CRC 校验、压缩时间戳并将 M–G SPI 降至 1.125 MHz。正常拍 74 B，其他三条链路保持原速。G、M 需同步更新，P1、P2 与上一版一致。实驱首轮在第 33 拍保护停机，详见[帧格式和验证命令](docs/LIVE52_DRIVE.md#mg1125)。

### MG1125 GPIO10 对照版

使用 `--gpio10` 将 G、M 的 SCK、MOSI、MISO、READY 降至 10 MHz 输出档，CS 保持 2 MHz。SPI 仍为 1.125 MHz。独立生成固件包，未改变片选保护。详见[引脚配置与片选回归测试](docs/LIVE52_DRIVE.md#gpio10)。
