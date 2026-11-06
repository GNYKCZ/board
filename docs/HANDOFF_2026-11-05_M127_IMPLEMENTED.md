# 三板M127 / ChaCha20接入交接

2026-11-05。当前唯一G/P1/P2工程已接入M127域、ChaCha20材料及融合计算，主机实际C业务联调和ARMCC编译通过。未烧录、未完成新版本实板验收，未证明25ms周期。

## 已实现

- `Common/field.c`：q=2^127−1，规范16B大端输入/输出，4×32位域值；最多10项乘积的9字累加，两次M127折叠；127位旋转。累加数值载荷36B，另有4B项数检查，实际对象40B。Gateway包含同一份实现，避免两个副本漂移。
- `Common/secure_compute.c`：每行10项前缀、2项后缀统一约减；截断乘2^16及逆元2^111改旋转，截断消息可见性和原递推不变。
- `Common/m127_stream.inc`：20轮ChaCha、HKDF-SHA256、5类流、顺序游标、4候选硬上限、失败锁定。计数器/字节/元素预算检查均已接入。Gateway复用同一份代码。
- `Gateway/MATERIAL/dealer.c`：G改为按U→V的冻结顺序生成；每行6乘积后约减；109位r及16位r′来自流4的64B块。公开回放在G上实际计算流4，没有把掩码表作为随机源。
- `Platform/peer_service.c`：P1/P2分别使用流1/2；P2测量使用流3。材料失败停止本板，初次测量材料失败也不再重试准备。
- `Gateway/TEST/three_board_test.c`：G材料失败保留失败状态，不能被上层启动重连逻辑自动重试。链路启动复位恢复继续保留。
- 三板公开初始份额、派生流密钥、控制器摘要、会话指纹和golden同步更新。旧数学KAT保留，新文件为`tests/cart_pole_m127_kat.json`。
- USB归档根据板包内KAT摘要选择新旧参考；三包核验和G/P1部分分析支持新参考，旧记录可指定旧归档里的session文件。部分分析已去掉旧实验写死的时间结论。

当前公开运行manifest：`4f70c9cc69c894ebc9fcfb2463a8eeceacf0e3de401f44c3dca764ec2a4466f1`。

冻结材料profile：`54dea7d3764f6f5d616534fe31d49a1db5676288a684cf846e483160e46e7465`，与数学规范相同。

## 本轮验证

| 验证 | 结果 |
|---|---|
| 域C实现对拍，O0/O2 | 每档57715项断言、6296组操作数，通过边界、别名及错误不覆盖输出 |
| ChaCha/HKDF及材料C实现，O0/O2 | 5条派生密钥、全部24步流1/2/3及13项补偿、静态流5与冻结向量一致 |
| 旋转及融合C实现，O0/O2 | 每档2016次旋转、2000组融合（含最大值进位）通过 |
| 有界拒绝 | 第1至4次成功、4次失败、预算耗尽、错序、晚期失败不发布、失败后不允许重新begin通过 |
| 三板真实C owner + 模拟传输 | 24输出、120字段、193次SPI1事务、96片补料、三包联合核验通过 |
| 三板故障/调度 | 材料包损坏、输出丢失、启动指纹损坏恢复、不对称调度通过 |
| 启动v2回归 | 11场景通过：间隔上电、先P后G、丢帧、P1/P2/G复位、G备份电源丢失、迟到重连、READY等待65秒、轮询跨SysTick |
| G材料失败上层锁定 | 注入业务材料失败106，40000次轮询不重试、不输出，S被拒绝 |
| ARMCC | 当前三板工程编译、链接、向量及静态栈预算检查通过 |

模拟传输产生的毫秒数字不能当实板耗时。新材料改变随机截断末位，必须使用新golden，不能用旧轨迹判断新版本正确性。

证据入口：`tests/Build/field/report.json`、`tests/Build/m127-native/summary.json`、`tests/Build/three_gateway/summary.json`、`tests/Build/three_gateway/startup-v2/`、`tests/Build/three_gateway/m127-terminal.json`。

## 资源

ARMCC -O1、MicroLIB，保持原项目及4KB栈：

| 板 | ROM字节 | RAM字节（含栈） | 剩余RAM |
|---|---:|---:|---:|
| G | 31184 | 11712 | 8768 |
| P1 | 31068 | 15664 | 4816 |
| P2 | 32972 | 16000 | 4480 |

最终编译若小幅改变ROM，以`tests/Build/Gateway/default/G.map`与`tests/Build/peers/P1/P1.map`、`P2/P2.map`为准。G保留30个重构U以遵循串行流并按行融合，常驻RAM比旧版增加312B；P1/P2各减少80B。静态已知调用深度G1216、P1 832、P2 1232B；不代表实板中断叠加后的栈峰值。

## 当前适用范围

这是现有三板公开无电机回放的接入版本。公开测试根、派生密钥、初态份额可重复使用，仅用于可重复验收，不具有真实会话保密性。

HKDF和静态流5已经在C中对拍；本公开固件的密钥和初态份额由导出器预先生成再编译进各板，启动时不重复派生。真实会话的新鲜session_id、私密密钥分发、持久化防复用与重新配置通道尚未接入。G的正常session接口接收已经派生的流密钥，调用方必须按冻结契约提供流4块；现有接口不负责建立这些密钥的可信来源。

因此不能将“此次公开工程接入完成”表述为“私密实物控制会话已可部署”。本轮没有接电机、没有新增RTOS、没有修改物理链路或降低500ms功能回放超时。旧client及旧双板独立回放脚本不是本次验收入口；不要启用Gateway已经关闭的旧PUBLIC_REPLAY/DEALER测试选项，它们的旧域夹具未迁移。

## 烧录与实板验收

1. 分别打开原`Gateway/G.uvprojx`、`P1/P1.uvprojx`、`P2/P2.uvprojx`并Rebuild，烧录三个新镜像。新旧模数和指纹不兼容，不能只更新一板。未新增工程或测试main。
2. 沿用当前接线。等待G完成P1连接、P2连接、P1–P2握手、PRELOAD，出现READY后发送S。
3. 期望三板24步完成、G输出PASS、done=24、err=0。先保留完整启动及运行日志，再在复位前分别导出G/P1/P2原包，注明是同一次运行。
4. 继续使用现有collect_gateway_records.ps1与collect_usb_records.ps1采集；后者会自动识别新KAT。P2导出若仍失败，保留零字节/残缺原文件，不能用推导数据冒充第三包。
5. 三包齐全后运行`verify_three_gateway_records.py --g <G包> --p1 <P1包> --p2 <P2包> --out <新的目录>`。当前默认session是新版本；分析旧实验请提供该实验归档的`--session`。

实板先完成同轮数值验收，然后才比较软件时序。采样到输出的最慢延迟、相邻提交间隔以及维护阶段仍以G记录计算；传感器到PWM及计算/通信的微秒拆分尚未测量。

## 可重复检查命令

以下用`secure_pid_hvac/.venv/Scripts/python.exe -X utf8`运行：

```
board/tests/check_field.py
board/tests/check_m127_native.py
board/tests/check_three_gateway.py
board/tests/check_startup_v2.py
board/tests/check_m127_terminal.py
board/tests/check_peer_build.py
```

Gateway ARM检查入口为`check_gateway.check_arm()`；旧`check_gateway.py`中的legacy主机夹具没有整体迁移，不应把运行所有历史脚本作为新版本验收入口。`check_m127_terminal.py`使用Build目录里的测试包装注入失败，结束后正式源码不变；再次普通联调会重新构建正常主机库。
