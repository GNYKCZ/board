# 255 位独立实验

IP570 控制器采用小车位置、摆杆角度和确认的执行电压三个外部输入。现行状态方程、分时计算和通信预算见[三维输入与分时实现优化](IP570_THREE_INPUT_OPTIMIZATION.md)。

运行方式

```powershell
& E:\secure\secure_pid_hvac\.venv\Scripts\python.exe board/experiments/p25519/check.py
& E:\secure\secure_pid_hvac\.venv\Scripts\python.exe board/experiments/p25519/build_arm.py
```

独立探针构建写到 `tests/Build/p25519`。本目录的 G、P1、P2 正式 Keil 目标也使用同一 P25519 内核，三维 IP570 运行见 [驱动说明](../../docs/IP570_DRIVE_RUN.md)。

Python 参考使用独立大整数运算，覆盖候选拒绝上限和 24 拍公开测量下的 Beaver 前后缀与截断递推。回放使用确定性测试随机数，供数学对拍。固件使用独立 P25519 ChaCha20 材料域。

C 内核使用 8 个 32 位字、17 字融合累加器及两次折叠。O0/O2 各检查 10,010 组标量样本、5,000 组点积和 2,000 组双份额截断。域候选与严格线解码分别验证。内核只接受规范运算数，累加器由调用方保证最多十项。

ARMCC Cortex-M3 已编译并链接 `probe.axf`，反汇编可见乘累加路径使用 UMULL。它是独立的链接检查产物，入口是探针函数，缺少板级启动代码。实机测量时，将 `p25519.c` 和 `cycle_probe.c` 编入独立板级测试目标，在时钟初始化之后调用 `p255_bench_run()`，再用调试器读 `p255_cycle_report`。先确认 available 与 self_check 都为 1。prefix50、dealer30、suffix10、scale8 分别是五行 10/6/2 项点积及四对缩放/逆缩放的实测 CPU 周期。测量包含循环和结果写入，建议重复采样并记录时钟与中断条件。当前没有实机周期值。

P2 候选布局在主机和 ARM 下均为 12,648 B。用 P2 map 的 15,864 B 减去计划替换的 8,785 B，再预留 100 B 元数据，总预算为 19,827 B，包含原 4 KB 栈，余额 653 B。这个估算依赖以下布局。

- 前缀直接编码到 1,100 B DMA TX 缓冲，DMA 结束后直接从 RX 分元素解码，省掉独立帧副本和 34 元素解码 scratch。
- 矩阵工作区与截断区互斥使用。在线依赖的少量结果须在切换前保存，异步 DMA 不得借用已经切换用途的区域。
- 保留四个补偿槽和 24 行全份额记录。首次布局先省掉独立的下拍前缀缓存，保留一个 36 元素材料区。
- 512 B SPI2 及 owner 工作区是预算项，需要用真实结构和 DMA 所有权再核对。ARM 目前验证的是布局类型的大小，完整运行时仍需重新链接，并检查实际栈峰值。
