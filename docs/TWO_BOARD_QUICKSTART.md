# P1/P2 两板测试与 Type-C 导出

此测试构建使用公开固定测试向量和测试身份，只用于两板无电机回放。板载 USB 转 TTL 按 USART1 PA9 TX／PA10 RX 接入。用户已确认两板各有 Type-C 转串口，尚需以实际 COM 导出确认映射。P1 与客户端之间的串口线须断开后再使用板载桥接。

## 构建与接线

从 `E:\secure` 执行，测试固件输出到各自 `BuildTest`，普通构建输出到 `Build`。

```powershell
.\secure_pid_hvac\.venv\Scripts\python.exe board/build.py --two-board-test
.\secure_pid_hvac\.venv\Scripts\python.exe board/verify_build.py --two-board-test
```

脚本构建可用 ST-Link 分别烧录 `board/P1/BuildTest/P1.hex` 和 `board/P2/BuildTest/P2.hex`。自行用 Keil 构建时，确认 `Platform/two_board_test.h` 的 `BOARD_TWO_BOARD_TEST` 默认值为 `1`，再分别重新编译。用 FlyMCU 烧录各自 `Build` 下刚生成的 HEX，烧录后恢复正常启动模式并关闭 FlyMCU。

| P1 | P2 | 用途 |
|---|---|---|
| GND | GND | 共地 |
| PB3 | PB3 | SPI SCK |
| PB5 | PB5 | SPI MOSI |
| PB4 | PB4 | SPI MISO |
| PA15 | PA15 | CS |
| PB0 | PB0 | READY |

断电接上表六根线，两板各通过自己的 Type-C 供电时只共地，板间电源脚留空。G 和电机主控暂时脱离测试。若 OLED 仍接在原厂 PB3/PB4/PB5/PA15 的屏口，先拔掉。按本项目迁移到 PB8/PB9/PA0/PA1 的屏可以保留。

两块 Type-C 分别接电脑。P1 是 SPI 主机，P2 驱动 PB0 READY。测试上电自动运行，首笔握手超时为 30 秒。两板供电后先复位 P2，再紧接着复位 P1。超时进入 FAIL 后先导出记录。导出完成前保持两板供电。

若有逻辑分析仪，可同时观察 PB0、PA15、PB3。正常开始时 P2 先置 READY，随后 P1 拉低 CS 并输出约 1.125 MHz 的 SCK。测不到 READY 优先检查 P2 的镜像、复位和 PB0。READY 已起但无 SCK 时优先检查 P1 及片选。能看到事务但板上报错时先保留导出，再检查 PB4/PB5 是否接反以及 CS 边界。

## 自动运行和板上判定

启动后依次完成资源自检、公开测试会话装载、双方控制器和向量摘要握手、24 步 SPI 运行和逐步状态/输出核验。数据阶段保持顺序传输，附加 CRC16。测试注入本方客户端输入和材料，额外通过 SPI 交换已提交状态及输出供核验。

两板均显示 PASS 后可导出。FAIL 也应先导出。DONE 表示记录齐全但尚未发布终态。主循环只在通信终止后刷新 OLED。若只有板号且长时间无变化，检查烧录的是否为 BuildTest 测试 HEX、配对上电、SPI/READY 接线和上电自检。

`g_two_board_test` 保存阶段、步数、首错、事务数、最大整轮毫秒值和超过 25 ms 的轮数。正常为 24 步、193 笔测试事务。PASS 对应 24 步数值核验，轮耗时超限另记，不能据 PASS 宣称已完成 25 ms 实时验收。此模式额外交换测试状态，也不覆盖真实客户端 UART／I²C 链路。

## Type-C 导出

测试停止后才启用导出，115200、8N1。电脑发送 ASCII `D`，板子回传 `P2DUMP01`、角色、长度、2432 B 冻结记录及 CRC16，共 2447 B。可以重复读取同一份记录。正常运行期间不输出日志。当前串口导出依赖主循环推进，不能从串口导出一个已经卡死的 CPU；这种情况保留 SWD 入口。

在 PowerShell 列出端口。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File board/tests/collect_usb_records.ps1 -List
```

通过设备管理器或逐个插拔确认哪个 COM 对应 P1/P2。关掉占用这些端口的串口助手、Keil 串口窗口等。以下假设 P1 为 COM5，P2 为 COM6，需要替换为实际端口。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File board/tests/collect_usb_records.ps1 -P1 COM5 -P2 COM6 -OutPath E:\secure\board\results\run-001
```

脚本使用 Windows 自带串口功能，不依赖 pyserial。DTR/RTS 关闭，避免主动通过握手线复位。每板开始时会显示等待提示，最多等待 30 秒，每秒重发一次导出请求，收到数据后停止重发。一块板失败后仍会尝试读取另一块，分别报告结果。若板卡把端口打开行为接到复位电路，需确认实际表现，避免反复从头运行。发送 `D` 只用于读取终态记录，两板回放本身在正确烧录并复位后自动启动。

脚本将原始串口包保存至 `run-001-capture`，随后生成 `run-001`，包含原始包、二进制记录、对比 CSV、summary、manifest 和对应固件。默认归档 `BuildTest` 固件。若烧录的是自己用 Keil 编译的 HEX，导出命令加 `-KeilBuild`，归档各板 `Build` 下的 HEX、AXF 和 `Listings` 下的 MAP。每次导出用新目录，旧的 `-capture` 目录也会阻止重用同名输出。失败或超时也保留已收数据，可通过 SWD 补充现场。

预期汇总为 `passed=true`、`compared_fields=120`，两板状态均为 3、count 均为 24、first_error 均为 0。串口可传数据只说明导出链路畅通，仍以归档器逐字段结果为准。收到后核对实际烧录的 HEX 与归档文件来自同一构建，再复位或断电。

已有串口包时可重复离线归档。

```powershell
.\secure_pid_hvac\.venv\Scripts\python.exe board/tests/archive_board_records.py --p1 board/results/run-001-capture/p1-usb.packet --p2 board/results/run-001-capture/p2-usb.packet --out board/results/run-001-recheck --test-build
```

仍可用 SWD 导出。当前测试固件的地址通过下面命令获取。

```powershell
.\secure_pid_hvac\.venv\Scripts\python.exe board/tests/archive_board_records.py --dump-commands --test-build
```

## 主机复核与重生成

`tests/check_two_board_test.py` 用两份实际测试主循环代码模拟 SPI 数据交换，验证全部记录、串口包和错误冻结。它不模拟电气时序和 DMA 外设。

公开测试 fixture 由 `check_round_runtime.py --write-two-board-fixture` 生成，包含每板自己的矩阵、初态和 24 组独立材料/测量份额。测试身份固定，是已知向量回放标签。归档目录标识具体实测批次。正式会话不能沿用这些公开材料与身份。
