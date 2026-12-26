# boardWiFi 20/10 无电机实验

基于当前四板代码构建独立的台架配置 0x52585730。保持 20 ms 采样、9 ms 校验截止、10 ms 虚拟施加和 12 ms 正常回执截止。沿用无线版本的迟到拍置零及停机保护。构建脚本不访问串口，不生成实驱版。

| 版本 | 变化 |
|---|---|
| A | 20/10 无线基线 |
| B | 网关对 P1 结果优先捎带普通确认，等待上限 21 ms |
| C | 在 B 上单独测试 P1 的前缀发送时机 |
| D | 在 B 上单独测试慢拍回执优先，C 的变化不包含在内 |

在此目录使用系统现有的 Python 3.11、Keil 和 ESP-IDF 环境。构建使用本地配对头文件，固件仅供本机台架。运行构建命令将更新工作区 tmp/wifi2010 中同名的候选固件，原 20/13 构建目录不变。A、B 先构建，C、D 各自依赖 B。verify.py 另外校验已有 20/13 文件。summary.py 从现有实测记录重算 CSV。

```powershell
python -B build_ab.py
python -B build_c.py
python -B build_d.py
python -B verify.py
python -B summary.py
```

[实测报告](../../../tmp/wifi2010/实测报告.md) · [指标表](../../../tmp/wifi2010/results.csv) · [本地台架脚本](../../../tmp/wifi2010/series.py)
