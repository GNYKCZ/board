# C+ · MG1125 GPIO10 两状态 3×5

基于 `ec5cca8`。提交 `c51d43a` 已通过 ARM 镜像核验和[四板实测](#cplus-measured)。无电机与实驱各完成 4096 拍。

## 构建

在仓库根目录使用 Python 3.11、Keil µVision 5 和 ARMCC 5.06 update 6。两条命令分别生成无电机版和实驱版。

```powershell
py -3.11 tools/build_live52.py --cplus --bench
py -3.11 tools/build_live52.py --cplus
```

`--cplus` 自动启用 `--gpio10` 及其依赖。只使用 `--gpio10` 仍生成原版。原四个默认 Keil 工程仍指向封存的 RT07Retry。每次生成 C+ 时，在原工程旁写入相应的 `板名_目标名.uvprojx`，可以用 Keil 单独打开。项目文件由脚本生成，再次构建会覆盖它们。

| 用途 | 目标名 | 线协议标识 |
|---|---|---|
| 无电机、固定输入、保留故障注入 | Live52Bench07RetryReceiptCompactGuardSharedMG1125GPIO10CPlus | 0x52584236 |
| 实驱 | Live52RT07RetryReceiptCompactGuardSharedMG1125GPIO10CPlus | 0x52584D36 |

`Build/<目标名>/` 下有 manifest.json 及同名 ZIP，含四板 HEX、清单和 SHA-256。协议标识不能区分原 GPIO10 与 C+。核对清单的 `cplus` 和各 HEX 哈希，并按同一套包配板。M 在相同模式下与原 GPIO10 的 HEX 一致，实驱和无电机模式的 M 不能互换。

## 移植范围

[汇编内核](../experiments/p25519/p25519_m3.s) 直接提供原有 `p255_acc_add`、`p255_acc_finish`、`p255_add`、`p255_sub` 四个接口。仅在 G、P1、P2 的新目标中定义 `LIVE52_CPLUS=1`。沿用 8 字规范元素、17 字累加器、Q16 缩放和原输入检查。主机 GCC 与其余 Keil 目标继续编译便携 C 后端。

- G 在 [dealer.c](../Gateway/MATERIAL/dealer.c) 中逐行累加 5 项。
- P1、P2 在 [secure_compute.c](../Common/secure_compute.c) 中各累加 8 项前缀、2 项带基值的后缀。两行状态截断、末行输出 Q32 请求。状态回执和前后缀边界保持原样。共用加减接口也覆盖掩码和截断路径。
- M 继续执行原 GPIO10 的采样与执行逻辑。未修改矩阵、控制周期、GPIO、通信、重试或停机判据。

GPIO10 本来就按段归约。移植针对各段调用的底层运算，不重复计算减少归约次数的收益。实验二单板结果不能直接换算为四板端到端时延。

## 验证

ARM 测试使用 Unicorn 和 pyelftools，主机测试需要 GCC。构建两套 C+ 后执行下列命令。给 test_live52_cplus.py 追加 `--trace <路径>` 可读取原工程 4096 拍的 trace.log。只在最后一条指令数对照中需要另有原 `--gpio10` 实驱 AXF。

```powershell
py -3.11 tests/check_live52_baseline.py
py -3.11 tests/run_live52.py --mg1125
py -3.11 tests/test_live52_cplus.py
py -3.11 tests/test_live52_cplus.py --bench
py -3.11 tests/test_live52_guard.py --cplus
py -3.11 tests/test_live52_guard.py --cplus --bench
py -3.11 tests/test_live52_cs.py --cplus
py -3.11 tests/test_live52_retry.py --cplus
py -3.11 tests/test_live52_reject.py Live52RT07RetryReceiptCompactGuardSharedMG1125GPIO10CPlus Live52Bench07RetryReceiptCompactGuardSharedMG1125GPIO10CPlus
py -3.11 tools/bench_live52.py --cplus
```

[镜像测试](../tests/test_live52_cplus.py) 核对打包文件、链接映射、别名操作、满进位和最多 10 个乘积的接口上界。测试直接运行 G 的材料生成与两方前缀、后缀、截断的 Thumb 代码，使用模拟传输交换份额。原 GPIO10 会话 17/2 的 4096 拍显示精度回放中，每拍三行未截断值和两个截断状态都与整数参考相符。该回放只核验数值。四板时序见下文，运行栈峰值未测。

ARMCC -O1 实驱链接结果如下，单位为字节。

| 板 | 原 ROM | C+ ROM | 两版静态 RAM |
|---|---:|---:|---:|
| G | 48892 | 49076 | 13552 |
| M | 17064 | 17064 | 6032 |
| P1 | 38152 | 38336 | 15912 |
| P2 | 39812 | 39988 | 16040 |

两套固件中 G、P1、P2 的 `.text.m3` 均为 692 字节，与实验二 C+ 的指令字节相同，SHA-256 为 `2f1609c08c8e0b6611ac6fc61d15a1908fce8097629f0af4cff7d2397bdded8b`。同一组测试输入下，P1 的 `sc_open_prefix` 模拟指令数由 32380 降至 13874，`sc_finish` 由 7715 降至 3767。这些是指令条数，四板实验测量了截止余量，未单独测量各内核的 CPU 周期。

<a id="cplus-measured"></a>

## 四板实测 · 2026-12-22

[时序对照表 CSV](results/live52-cplus-20261222/comparison.csv) · [实测归档 ZIP](results/live52-cplus-20261222/evidence.zip)

解压后打开 `report.html` 可切换三组轨迹。`bench/round1/`、`live/round1/` 和 `reference/` 分别保存 C+ 无电机、C+ 实驱和原版实驱数据。各目录的 `data.csv`、`trace.log`、`summary.log` 分别记录逐拍数据、串口原文和板端统计。归档内的 `SHA256SUMS.txt` 可校验各文件。

实测归档 SHA-256 `1a80fdb20279516cded3768458c7ee62ac4238993e4f68c84d299046bb7d79d7`

两轮均核对四板各 64 KiB 读回，采样间隔最小值和最大值均为 20000 µs。无电机会话 21/1 使用固定输入和虚拟 PWM，32 次预设重传均完成。4096 行串口数值与原两状态固定输入记录逐行一致。切换实驱时改写 G、M，P1、P2 镜像相同。

实驱预检后出现一次启动连接重试，四板重新握手并就绪。M 板 PA5 启动，会话 25/2 确认实际 PWM。运行中零重传、零丢拍，无 SPI、片选或帧错误，补料 4094 次，未缺料。结束时 G 报告 phase=7，M 报告 state=8、fault=0。最大绝对位置偏移 11.963 mm，最大绝对摆角 0.32435°，末拍位置 +1.419 mm。

| 板端时间（µs） | C+ 无电机 21/1 | [原版实驱 17/2](LIVE52_DRIVE.md#gpio10-drive) | C+ 实驱 25/2 |
|---|---:|---:|---:|
| M 最晚完成命令检查 | 4030 | 3641 | 3332 |
| 距 9000 µs 截止的最小余量 | 4970 | 5359 | 5668 |
| G 最大准备耗时 | 2883 | 3432 | 2881 |
| G 就绪至下次接收的最短间隔 | 6960 | 6514 | 7068 |
| 最晚施加边界（上限 10150） | 10106 | 10006 | 10006 |
| 最晚回执（截止 12000） | 10336 | 10236 | 10236 |

与原版实驱各取一轮比较，M 最晚命令检查提前 309 µs（8.49%），G 最大准备耗时缩短 551 µs（16.05%）。这两项发生在不同阶段，不能相加。实驱输入随运动变化，峰值差只描述这两轮观测，不能据此推算纯算术加速比或长期最坏时延。

实测固件包 SHA-256（含四板 HEX 和清单）

- 无电机 `74e183d2fde61dd244a36852c93a5d00643152b6a5e41a2cf1f18c573227ca9a`
- 实驱 `f983505813eb034188819b432ea1f45a29afaef6067be4c671e49624c129e09a`
