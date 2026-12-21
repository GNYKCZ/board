# Profile 52 S2 · Live52RT07Retry

2026-12-21 实驱基线，使用公开测试种子。四板须配套。M 板允许电机输出，使用 PA5 启动，详见[实驱与故障记录](../../docs/LIVE52_DRIVE.md)。无电机实验需另行构建。

| 板 | 烧录文件 | 用途 |
|---|---|---|
| G | [G.hex](G.hex) | 网关 |
| M | [M.hex](M.hex) | 采样和电机执行 |
| P1 | [P1.hex](P1.hex) | 计算方 1 |
| P2 | [P2.hex](P2.hex) | 计算方 2 |

[SHA256SUMS.txt](SHA256SUMS.txt) 校验 HEX 文件本身。[build.json](build.json) 另列实驱时的固件源码提交和逐板回读的程序区长度及 SHA-256，程序区包含末页填充。校验清单不包含设备序列号或整片 Flash 内容。

在仓库根目录运行 `python tools/build_live52.py`，再执行 `python tests/check_live52_baseline.py --built` 对照实际烧录镜像。构建工具只编译，不烧录。保留[原速旧版归档](../live52-s2/README.md)供整套回退。
