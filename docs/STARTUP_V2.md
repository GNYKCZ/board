# 三板自动启动与重试协议 v2

更新：2026-11-05。适用 G/P1/P2 无电机公开 24 步回放。替代旧的先 S、再复位 P2/P1 启动方式。三份现有 Keil 工程均需 Rebuild 并烧录；没有新增固件 main 或工程目标。

## 操作

1. 三块板任意先后上电，G 电脑串口为 115200、8N1、无流控。也可以先打开串口再复位 G，以记录完整启动文字。
2. 等 G 输出 `BUSINESS PREPARATION COMPLETE; READY; SEND S`。
3. 发一次 ASCII 大写 S。G 接受后再确认两板状态，随后输出 `REPLAY STARTED`。
4. 观察 `REPLAY COMPLETE` 和最终 `RUN COMPLETE: PASS` 或 `RUN COMPLETE: FAIL`。中途故障可能没有 REPLAY COMPLETE。
5. 保持供电，不复位，关闭串口助手后用原有脚本导出三份记录。整体通过仍须联合验证 24 输出、120 字段；文字提示不能替代记录。

READY 可以等待超过 30 秒。准备过程中缺板、迟上电、单板复位会重新连接；不会因用户没有及时上电而直接永久 FAIL。运行开始后不自动重放已提交步骤。新一轮试验需要先保存记录再复位三板，顺序不限。PASS/FAIL 终态保留导出功能，不自动擦除记录重新接入。

S 在未准备好时被拒绝，不排队自动运行。READY 时如果恰好在检查链路，可接受 S 并等检查完成。S 接受后若发现对端已复位，重新准备并清除开始请求，需要在新 READY 后重新发 S。

## 状态和顺序

| 顺序 | G | P1/P2 |
|---|---|---|
| 资源初始化 | 时钟、GPIO、DMA、USART2、SPI2、USART1 诊断 | 初始化资源，自检，准备业务接收口；不自行开始 SPI1 握手 |
| 连接 P1 | CONNECT，请求直到得到匹配确认 | P1 记录启动代号，回复 CONNECTED |
| 连接 P2 | 同样 CONNECT；SPI 每笔均有有效请求 | P2 回复 CONNECTED；初次 READY 已高也可接入 |
| 通知板间握手 | 先通知 P2 从机，再通知 P1 主机 | SPI1 核对角色、first step、完整 manifest 和启动代号 |
| 核对板间成功 | 分别查询 P1 和 P2 | 双方都回复 PEER_OK 才继续 |
| 业务准备 | 先通知 P2，再通知 P1；查询双方状态 | 装载运行时、生成首步种子、交换首步前缀，报告 PREPARED |
| 材料准备 | 正式业务 BIND 完成，生成材料，查询空库存，预装四槽并确认信用 | P2 接收材料，P1 等首步输入 |
| 等待操作者 | 显示 READY，每轮状态检查完成后隔 500 ms 再检查两板 | 不因等 S 超时，不自行发输入 |
| 接受 S | 再查询两板状态，提交启动后才发首步 | 接到首步输入／许可后进入严格运行期 |

G 的逐条里程碑：

```text
G INIT OK; AUTO CONNECT; READY=PA8 SPI2=2250000
G CONNECTING P1
G P1 CONNECTION COMPLETE
G CONNECTING P2
G P2 CONNECTION COMPLETE
G P1-P2 HANDSHAKE COMPLETE
G BUSINESS PREPARATION COMPLETE; READY; SEND S
G START ACCEPTED; CHECKING LINKS
G REPLAY STARTED
G REPLAY COMPLETE
G RUN COMPLETE: PASS
```

失败结果为 `G RUN COMPLETE: FAIL`，普通状态行仍附错误码。重试提示 `G STARTUP RETRY; WAITING FOR BOARDS`。里程碑在主循环入 32 槽有界队列（有效容量 31，满时丢最旧项），串口每 poll 最多发一个字节；没有在 IRQ 打印或使用 DMA。一般状态继续最多每 250 ms 一行。可设 `GW_ENABLE_AUTO_PROGRESS=0` 关闭自动文字。

两屏 WAIT 000=等 G，001=已连接 G，002=板间握手中，003=板间握手完成，004=业务准备中，005=首步前缀就绪。005 不表示 G 已装好四槽，最终开始条件看 G 的 READY。RUN 表示本板已收到首步输入／许可。屏幕状态更新会合并短暂状态。

## 启动帧

G–P1 USART2 和 G–P2 SPI2 的启动请求、回复统一为 43 B。运行期格式不变。

| 字节偏移 | 长度 | 内容 |
|---|---:|---|
| 0 | 1 | 请求 0xB0、回复 0xB1 |
| 1 | 1 | 协议版本 2 |
| 2 | 1 | CONNECT=1、PEER=2、PREPARE=3、STATUS=4 |
| 3 | 1 | 接收／回复角色 1 或 2 |
| 4 | 4 | 请求序号，大端；重试使用相同序号 |
| 8 | 8 | 启动代号，大端 |
| 16 | 16 | 角色配置指纹前 16 B（来自固定公开 manifest） |
| 32 | 1 | 状态 WAIT=0、CONNECTED=1、PEER_WAIT=2、PEER_OK=3、PREPARING=4、PREPARED=5、RUNNING=6 |
| 33 | 1 | 启动处理错误，0 表示正常 |
| 34 | 7 | 保留零 |
| 41 | 2 | CRC16/CCITT-FALSE，大端，覆盖前 41 B |

UART 一请求一回复。SPI 从机预装上一次响应，所以收到的回复通常对应上一次请求；G 校验类型、角色、指纹、启动代号、命令和序号，不把任意 43 B 当作确认。重发相同命令是幂等的，阶段状态可以继续更新；不会重复初始化、重复发起同一次板间交换。

SPI 每次都发送完整有效请求，不再用全零读事务获取启动 ACK。P2 刚复位也能识别 STATUS，回复 WAIT；G 因此重建连接而非继续旧 ACK 阶段。初次接触允许 READY 已高；CS 下降后的 READY 撤销、DMA 装载、末字节及 CS 上升核对继续保留。

P1/P2 板间启动 HELLO 为 52 B：原 42 B 角色／首步／manifest 内容 + 8 B 启动代号 + CRC16。G 必须收到两板的 PEER_OK 才报告握手完成。每个普通业务周期的板间帧不增加字段。

## 超时与重新连接

- 单次 G 启动请求预算 500 ms，失败后间隔 250 ms 重试。SPI 流水响应可能需要重复同一请求才能取回确认。
- 单个启动阶段 30 秒无进展，重新协商启动代号并从连接 P1 开始；整个缺板等待没有 30 秒终止限制。
- 启动期板间 HELLO／前缀事务预算 30 秒。G 两路已连接后才启动它们。
- READY 时双板健康检查每个阶段最多 3 秒；复位或持续无响应则撤销准备，重新连接和预装材料。
- 首步尚未发出时，材料预装或链路故障可丢弃整轮准备重新开始。首步输入／许可发出后，维持原 500 ms 功能截止和运行期失败退出；不把失败会话的材料继续用于另一轮。
- G NRST 后用 BKP DR1～DR3 的启动计数形成新代号；保留这三个寄存器，不供其他功能复用，不写 Flash。备份域也丢电时，G 会依据尚在线 P 板的旧代号重新协商，不能直接接受旧 PREPARED。
- 已处理 CONNECT 的重复帧不回退阶段；过期序号不推进业务。显式新代号会清理尚未开始的准备，P1/P2 的 SPI1 HELLO 再核对相同代号。

启动代号和 CRC 不是认证、不是随机种子。当前是固定公开夹具的功能试验，不能据此主张真实私有会话跨复位安全或密码学材料可复用。

## 实现位置与验证

- `Gateway/PROTOCOL/session_wire.c/.h`：启动帧编解码；旧启动 v1 helper 仅留作历史格式引用，实际适配器不再调用。
- `Gateway/PROTOCOL/hardware_links.c/.h`：按顺序连接、重试、SPI 响应关联、板间成功查询、READY 健康检查。
- `Platform/peer_service.c/.h`：两板被动等待、幂等命令、板间握手、准备和启动期恢复；实际计算核心不变。
- `Platform/peer_spi2.c/.h`：命令接收与预装回复同笔全双工 DMA。
- `Gateway/TEST/three_board_test.c/.h`、`APP/gateway.c/.h`：上电准备、S 开始、首步前恢复、运行后严格退出。
- `Gateway/DIAGNOSTICS/records.c/.h`、`HARDWARE/USART1_DEBUG/usart1_debug.c`：阶段事件和英文提示；二进制包长度、数值记录格式不变。
- `Gateway/HARDWARE/BOARD/board.c`：备份域启动计数。
- 三板原有 main：仅更新启动说明、修改时间及两板 WAIT 显示映射。

`check_startup_v2.py` 连接实际三份 C owner，以模型替代物理传输边界，测试延迟上电、丢请求／确认、握手与准备中复位、READY 后复位 G/P2、G 备份域丢失、延迟重复 CONNECT、READY 等待 65 秒。恢复后的每个案例均要求完整 24 输出、120 字段及三包联合验证通过。`check_three_gateway.py` 保留运行期故障和异步调度压力验证；`check_gateway_console.py` 检查所有英文里程碑及 d/D 导出；主从驱动寄存器测试核对 DMA、CS、READY 和尾字节。

这些是软件模型与 ARM 编译证据，不能替代真实杜邦线波形、上电引脚瞬态和并发 IRQ／DMA 实测。部署用原三个 Keil 工程自行 Rebuild；不要混用旧启动固件。
