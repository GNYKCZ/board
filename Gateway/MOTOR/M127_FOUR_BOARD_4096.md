# M127 四板 4096 拍无电机回放

M 以固定 20 ms 定时沿发起一拍，发送 24 项公开输入中的下一项，读取 G 结果，在虚拟施加边界后回传确认。G/P1/P2 的控制状态和材料步号持续递推，共 4096 拍，约 82 秒。20 ms 是运行节拍，数值核验沿用原 25 ms CTMS 控制器参考。M 的 PWM 输出保持关闭。

| 板 | 工程内目标 | 本轮 HEX |
|---|---|---|
| G | `GM4096` | [GM4096.hex](tests/Build/four-board-4096/firmware/GM4096.hex) |
| M | `M4096` | [M4096.hex](tests/Build/four-board-4096/firmware/M4096.hex) |
| P1 | `P14096` | [P14096.hex](tests/Build/four-board-4096/firmware/P14096.hex) |
| P2 | `P24096` | [P24096.hex](tests/Build/four-board-4096/firmware/P24096.hex) |

四份镜像配套使用。G 工程原 `G` 目标仍对应 24 拍 M 接入，`G4096` 对应 25 ms 三板回放。四板长跑使用单独的 M–G 协议标识，长度或模式混用会卡在准备阶段。接线见 [四板接线卡](WIRING_2026-11-06.md)，构建结果和 HEX 哈希见 [构建摘要](tests/Build/four-board-4096/firmware/summary.json)。

1. 四块板可按任意顺序上电。G 自动与 P1/P2 连接，预装首拍所需的材料并等待双方准备完成。M 上电后约每 100 ms 发送带启动代号的 `HELLO`，即使 G 尚未上电也会继续尝试。
2. G 返回 `PREPARED` 和准备会话号，M 在下一次 `HELLO` 中回显该会话。G 只有在三板业务已准备、M 确认当前会话后才提示 `FOUR BOARDS READY; SEND S`。等待 `S` 时四板保持准备状态。
3. 给 G 发一次大写 `S`。G 再检查 P1/P2 和 M 的新鲜握手，向当前 M 启动代号发 `START`。M 验证该会话并启动定时采样。准备或按 `S` 后尚未开跑时复位，旧会话和旧 `S` 失效，等新的 READY 再发 `S`。
4. 开跑后遇到复位或故障，本轮终止。先导出可读的终态记录，再重置四板。复位先后顺序不限，重新看到四板 READY 后开新一轮。

沿用无电机接线与供电方式，核对四个 COM 口。采集脚本会等待 READY 并提示输入 `S`，然后保存同轮四份原始记录。如果已手动完成一轮，可加 `-ExportOnly` 读取终态。

```powershell
$motor = 'E:\secure\board\Gateway\MOTOR'
& "$motor\capture.ps1" -LongRun -GPort COM_G -MPort COM_M -P1Port COM_P1 -P2Port COM_P2
```

把 `COM_G` 等替换为实际端口，用脚本输出的目录联合核验。

```powershell
$run = 'E:\secure\board\Gateway\MOTOR\runs\本轮目录'
python "$motor\verify_run.py" --long-run --g "$run\g.packet" --p1 "$run\p1.packet" --p2 "$run\p2.packet" --m "$run\m.txt"
```

验收查看 G `done=4096 err=0`、M `count=4096` 且无故障或超拍、G/P1/P2 尾窗 120 字段、M 尾窗 24 个输出与 G 匹配。M 的 2432 字符终态包包括最近 24 拍、全程采样间隔极值、采样至虚拟边界峰值和至回执发完峰值。M 原 9 ms 本地截止和 G 原 12 ms 等待限制沿用，实际余量由四板联调测量。四包应由操作者在同一轮终态采集。

主机已验证全部 24 种上电顺序、最后一块延迟 70 秒上电、准备期间复位、旧 `S` 失效、READY 等待 65 秒，以及正常结束或运行中错峰复位后再跑完整一轮。M 寄存器模型覆盖 4096 拍、计时回绕、超时和 PWM 禁止。四板实物上电及 20 ms 时序仍待同轮采集。[四包模型验证](tests/Build/four-board-4096/long-run/four-packet-model-summary.json)
