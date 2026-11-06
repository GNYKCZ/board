# 255 位独立实验

三板实机工作在 `E:\secure\board-p25519` 的 `experiment/p25519-three-board` 分支推进。回退步骤和原实测镜像见 [M127 回退](../../rollback/m127-spi225/README.md)。

首个实机入口是 P2 算术周期测试。打开本仓库的 `P2/P2.uvprojx`，在 C/C++ 预处理宏中追加 `P25519_CYCLE_BENCH`，Rebuild 并按原操作烧录 P2。也可以用下面的命令构建带原启动代码、调试符号和向量的探针 AXF。

```powershell
Set-Location E:\secure\board-p25519
& E:\secure\secure_pid_hvac\.venv\Scripts\python.exe -X utf8 tests/check_peer_build.py --p25519-cycle-bench
```

该命令输出 `tests/Build/p25519/board-probe/P2/P2.axf`。也可通过 USART1 查看实测周期，无需调试器。使用 3.3 V USB-TTL，P2 PA9 TX 接适配器 RX，PA10 RX 接适配器 TX，并共地。终端设置为 115200、8N1、无流控。上电自动回报，发送单字符 `?` 重读结果，发送 `R` 重新计时。串口格式化和发送都在计时结束之后执行。

```text
P25519 OK core_hz=<Hz> prefix50=<cycles> dealer30=<cycles> suffix10=<cycles> scale8=<cycles>
```

失败行使用 `ERR BOARD_INIT code=<decimal>`、`ERR SELF_CHECK` 或 `ERR DWT_UNAVAILABLE`。BOARD_INIT 的数值是 P2 板初始化返回的错误位图。SELF_CHECK 覆盖缩放往返和十项极值融合乘累加。DWT_UNAVAILABLE 表示周期计数器没有推进。亦可在调试器中读取 `p255_cycle_report`。将周期乘以 1,000,000 再除以 core_hz 得到微秒。

探针模式只执行 P2 单板算术。删除该宏再 Rebuild 即进入本分支的默认 P25519 三板程序。M127 通过基线分支或归档 HEX 恢复。

三板线格式和材料流已接入并通过主机联调及 ARM 构建。实机步骤见 [255 位三板实测交接](../../docs/HANDOFF_2026-11-06_P25519_THREE_BOARD.md)。

运行方式

```powershell
& E:\secure\secure_pid_hvac\.venv\Scripts\python.exe board/experiments/p25519/check.py
& E:\secure\secure_pid_hvac\.venv\Scripts\python.exe board/experiments/p25519/build_arm.py
```

默认路径使用 P25519 公共回放。周期探针由编译期宏选择，主机和 ARM 实验产物写到 `tests/Build/p25519`。

Python 内核参考使用独立大整数运算，覆盖候选拒绝上限和 24 拍公开测量下的 Beaver 前后缀与截断递推。三板公开会话由 `tests/export_gateway_session.py` 生成，使用独立域分离的公开 ChaCha20 密钥并对照明文递推。

C 内核使用 8 个 32 位字、17 字融合累加器及两次折叠。O0/O2 各检查 10,010 组标量样本、5,000 组点积和 2,000 组双份额截断。域候选与严格线解码分别验证。内核只接受规范运算数，累加器由调用方保证最多十项。

ARMCC Cortex-M3 已编译并链接 `probe.axf`，反汇编可见乘累加路径使用 UMULL。它是独立的链接检查产物，入口是探针函数，缺少板级启动代码。实机测量时，将 `p25519.c` 和 `cycle_probe.c` 编入独立板级测试目标，在时钟初始化之后调用 `p255_bench_run()`，再用调试器读 `p255_cycle_report`。先确认 available 与 self_check 都为 1。prefix50、dealer30、suffix10、scale8 分别是五行 10/6/2 项点积及四对缩放/逆缩放的实测 CPU 周期。测量包含循环和结果写入，建议重复采样并记录时钟与中断条件。当前没有实机周期值。

原 P2 候选布局在主机和 ARM 下均为 12,648 B，旧估算总预算为 19,827 B。以下保留当时的布局假设，实际链接结果以三板实测交接为准。本次实际实现把解码临时区移到有界栈帧。

- 前缀直接编码到 1,100 B DMA TX 缓冲，DMA 结束后直接从 RX 分元素解码，省掉独立帧副本和 34 元素解码 scratch。
- 矩阵工作区与截断区互斥使用。在线依赖的少量结果须在切换前保存，异步 DMA 不得借用已经切换用途的区域。
- 保留四个补偿槽和 24 行全份额记录。首次布局先省掉独立的下拍前缀缓存，保留一个 36 元素材料区。
- 512 B SPI2 及 owner 工作区是预算项，需要用真实结构和 DMA 所有权再核对。ARM 目前验证的是布局类型的大小，完整运行时仍需重新链接，并检查实际栈峰值。
