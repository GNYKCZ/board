# IP570 电压模型四板公开验收

四板目标为 20 ms、4096 拍、虚拟施加。M 的公开输入由 IP570 名义植物的 1° 接管轨迹生成，设备循环读取前 24 个样本。P1/P2 用 IP570 观测器控制器递推状态，G 用有符号整数参考逐拍校验电压。全程仅使用固定容量记录。设备回放样本预先生成，独立闭环仿真由实际算出的电压重新推进植物。

原厂 `5.LQR控制MATLAB程序源码.zip` 中 GMR 和电阻式两份 `parameter.m` 给出相同的电压植物、20 ms ZOH 和不同的 LQR 位置权重 12000、6000。现有接线资料标明 M 使用 PA3 电位器，选择电阻式权重 6000。重算反馈 K 约为 `[-64.324633, -51.706939, -109.481185, -19.562042]`，与原厂 LQR C 常数在其公布精度一致。旧 `IP570_20MS_DESIGN.md` 的权重对应另一变体。接线资料尚需与手边实物核对，物理符号和尺度待标定。

植物 `xp[k+1] = Ap xp[k] + Bp u[k]`，`y[k] = Cp xp[k]`。从厂商连续电压模型通过块指数求 `Ap/Bp`，用独立 ZOH 接口交叉核对。观测器极点衰减率 12、14、16、18 s⁻¹ 为本候选的设计选择。`A=Ap−BpK−LCp`，`B=L`，`C=−K`，`D=0`。检查可控与可观秩、Riccati 残差、反馈及观测器极点，量化后另核对名义固定施加延迟矩阵。完整矩阵、Q16 系数和对照增益见 [模型参数](../../tests/ip570_voltage_model.json)。计算方法见 [SciPy 离散 Riccati 方程](https://docs.scipy.org/doc/scipy/reference/generated/scipy.linalg.solve_discrete_are.html) 和 [零阶保持](https://docs.scipy.org/doc/scipy-1.11.4/reference/generated/scipy.signal.cont2discrete.html)。

配置的模型摘要、20 ms 控制器摘要、会话标识、公开材料、启动指纹和终态参考互相对应。M–G 模式为 `0x49503230`，P1/P2 有对应独立绑定。混用原 CTMS 固件会阻止启动。当前 6 V 是公开回放异常边界。回放首拍估计由夹具装入，运行时的真实接管和现场电压限值仍待验收。

| 板 | 构建目标 | HEX |
|---|---|---|
| G | `GM_IP570` | [GM_IP570.hex](tests/Build/ip570-4096/firmware/GM_IP570.hex) |
| M | `M_IP570` | [M_IP570.hex](tests/Build/ip570-4096/firmware/M_IP570.hex) |
| P1 | `P1_IP570` | [P1_IP570.hex](tests/Build/ip570-4096/firmware/P1_IP570.hex) |
| P2 | `P2_IP570` | [P2_IP570.hex](tests/Build/ip570-4096/firmware/P2_IP570.hex) |

四板构建均为 O1，向量、Flash、RAM 与静态栈预算通过。按既有无电机接线配套烧录，任意次序上电。G 启动行应出现 `STEPS=4096 PERIOD_MS=20 PROFILE=IP570-V`。等待 `FOUR BOARDS READY; SEND S`，再发一次大写 `S`。约 82 秒后保留同一轮四包。按原流程在准备阶段复位后须等新 READY 再发 S。[构建及哈希](tests/Build/ip570-4096/firmware/summary.json) · [接线](WIRING_2026-11-06.md)

```powershell
$motor = 'E:\secure\board\Gateway\MOTOR'
& "$motor\capture.ps1" -LongRun -GPort COM_G -MPort COM_M -P1Port COM_P1 -P2Port COM_P2
$run = 'E:\secure\board\Gateway\MOTOR\runs\本轮目录'
python "$motor\verify_run.py" --ip570 --g "$run\g.packet" --p1 "$run\p1.packet" --p2 "$run\p2.packet" --m "$run\m.txt"
```

主机实际 G/P owner 核对 4096 个输出、4096 组材料及 120 个尾窗字段，覆盖 24 种上电顺序及延迟、复位场景。M 寄存器模型另核对 4096 拍、计时回绕、截止和 PWM 保持关闭。三板协议模型和 M 寄存器模型的终态导出均可经 IP570 四包核验。独立闭环在名义 1°、初速零、合适初始估计下，模拟 0/8/12 ms 固定延迟，峰值电压约 1.911 V，末一秒摆角峰值不超过 0.011°。这些数字属于模型。真实角度和位置接入、运行初态装载、物理按键授权、PWM 生效回执及捕获范围均需要下一阶段验收。当前实板回放可先用于核对通信和 20 ms 时序。[模型四包验证](tests/Build/ip570-4096/long-run/four-packet-model-summary.json) · [闭环仿真](../../tests/Build/ip570-voltage/closed-loop.json)

生成配置和离线复核可从工作区根目录执行。

```powershell
& .\secure_pid_hvac\.venv\Scripts\python.exe board/tests/export_gateway_session.py --steps 4096 --ip570
python board/tests/export_records_kat.py --ip570
& .\secure_pid_hvac\.venv\Scripts\python.exe board/tests/check_ip570_voltage_model.py
$env:BOARD_MOTOR_IP570 = '1'
python board/Gateway/MOTOR/tests/check_startup_v4.py
```
