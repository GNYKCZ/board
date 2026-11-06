# 论文—仿真—实机一致性审计

日期：2026-11-05。审计对象：
- 理论：`Client-Aided_Secure_Two-Party_Computation_of_Dynamic_Controllers.pdf`（已提取全文 `board/tests/Build/m127-protocol/paper.txt`）
- 仿真：`secure_pid_hvac/src/secure_control/{crypto,protocol,execution}`
- 实机：`board/{Common,Platform,Gateway,P1,P2}` 的 G/P1/P2 三板 M127 固件

## 0. 结论摘要

**协议算法没有走偏。** 实机的矩阵 Beaver 前缀/后缀、Protocol 2 安全截断、双份额、G 作为 client/dealer 的材料分发、READY 提交与输出重构，与论文 Protocol 1/2/3 以及仿真的 `MatrixPrefix`、`SecureTruncation`、`seeded_material` 逐项等价。我逐行核对了 C 公式与 Python 参考，未发现数学错误或“偷偷明文计算”。

**但当前固件不是安全会话。** 它是公开测试夹具：流密钥、mask 密钥、初始份额、会话标识、步号起点全部固定并编译进固件，`export_gateway_session.py` 明确写出 `public_test_only=True`。文档本身也承认“公开测试根、派生密钥、初态份额可重复使用，仅用于可重复验收，不具有真实会话保密性”（`HANDOFF_2026-11-05_M127_IMPLEMENTED.md:52`）。

**因此：**
- 作为公开 24 步功能回放：协议正确、数值正确、失败路径闭合。
- 作为真实控制部署：不满足论文的保密性前提；且存在跨会话材料重用、P1-P2 链路明文、固定参数份额等实质退化。
- 用户担心的“已经不安全/没有走协议”：**协议走了，安全壳还没装上；把公开夹具当生产配置，就是“已经不安全”的直接原因。**

## 1. 论文的不可违背点

| 编号 | 论文要求 | 位置 |
|---|---|---|
| T1 | 2-out-of-2 秘密共享，模素数 q，份额在 Zq | Def. 1, §IV-A |
| T2 | 乘法用 Beaver triple；打开 d=x−a、e=y−b；z=e[[a]]+d[[b]]+[[c]]+de | Protocol 1 |
| T3 | 截断用随机掩码 [[r]]、[[r']]；P2 只发 [[mr]]2；输出误差 w∈{−1,0,1}；统计安全 λ | Protocol 2, Remark 2 |
| T4 | Client 离线分发参数份额；在线发 [[y]] 与 aux；两方计算；client 重构 u | Protocol 3 |
| T5 | 两方半诚实且不共谋；peer-to-peer secure channel；client 可信 | Assumption 3, §II |
| T6 | q 满足 Lemma 2 的 (14)；ℓ 满足 Theorem 1 的 (15) | Lemma 2, Theorem 1 |
| T7 | PRF 优化必须刷新 key；PCF 优化是 future work | §VI-B, §VI-C |
| T8 | 不揭秘状态、不重加密输入；参数/状态/输入/输出对服务器保密 | Abstract, §I |

## 2. 逐项对照

| 论文点 | 仿真 | 实机 | 判定 |
|---|---|---|---|
| T1 q 素数、Zq | `TwoPartySharing(Q)` | `field.c` q=2^127−1；Lucas–Lehmer 125 次 residue=0 | ✅ |
| T2 Beaver | `beaver.py` Protocol 1 | `secure_compute.c` 矩阵版 | ✅ 公式等价 |
| T2 矩阵化 | `matrix_beaver.py:MatrixPrefix` | `sc_prefix/sc_open_prefix/sc_suffix/sc_finish` | ✅ 1:1 移植 |
| T3 Trunc | `truncation.py:SecureTruncation` | `sc_trunc_prepare/sc_trunc_p2_message/sc_trunc_finish` | ✅ 公式等价 |
| T3 参数 | λ、κ、r/r' 位宽 | λ=64，κ=61，r 109b，r' 16b | ✅（但 r 来源见 §4） |
| T4 client 分发 | `coordinator/roles` | G 经 USART2/SPI2 发输入、许可、材料 | ✅ |
| T4 两方计算 | P1/P2 | P1/P2 经 SPI1 交换 E/D、suffix、截断、READY | ✅ |
| T4 输出重构 | client Reconst | G 加两方输出份额并限幅 | ✅ |
| T5 半诚实不共谋 | 角色隔离 | P1/P2 独立板；G 持两方 key | ⚠️ 模型内，但 G 是单点 |
| T5 secure channel | 仿真传输层有保护/本地进程 | SPI1/UART 明文 + CRC16，无 MAC/加密 | ❌ 未实现 |
| T6 (14) | range contract | 证书 RHS=120 < log2 q≈127 | ✅ |
| T6 (15) | error bound | ℓ=16，误差界约 0.02 m/0.019 rad | ⚠️ 工程取舍，非论文数值例子 |
| T7 PRF 刷新 | session/epoch/round 域分离 | 固定 key、固定 step、无 session 绑定 | ❌ 实质偏离 |
| T8 不泄密 | 份额隔离 | 公式层面隔离；但公开 key/链路见 §4 | ⚠️ |

## 3. 关键公式核对

### 3.1 矩阵 Beaver 前缀/后缀

论文矩阵版：`z = M·[x;y] = (U+E)(V+D) = W + E·V + U·D + E·D`，其中 `E=M−U`、`D=[x;y]−V`。

实机 `sc_open_prefix`（`Common/secure_compute.c:59-96`）：
- `e = prefix_i + peer_i`（打开 E）
- `left = u_i + (i==P1 ? e : 0)`
- `base = e·v_i + left·D_state`
- `suffix_rows = left`（测量列）

P1 的 `left = u_1 + E`，因此 `left·D = u_1·D + E·D`，正好补上论文中 P1 独占的 `E·D` 交叉项；P2 的 `left = u_2`。两方相加为 `W + E·V + U·D + E·D`。**正确。**

这与仿真 `matrix_beaver.py:193-206` 完全一致（同样的 `left = u + (party==0 ? e : 0)`、同样的 `h = e·v + left[:, :n]·fx`、同样的 `suffix_rows = left[:, n:]`）。

### 3.2 Protocol 2 截断

实机 `sc_trunc_prepare`（`Common/secure_compute.c:132-153`）：
- `base = raw + r'`
- `mask = 2^16·r + base + (P1 ? 2^15 : 0)`
- P2 导出 mask，P1 收到后 `opened = mask1 + mask2`
- P1：`low = centered_low_bits(opened,16)`，再平移到 `(opened − 2^15) mod 2^16` 的中心代表元
- `numerator = base − correction`；`out = numerator·2^111 mod q`

对应论文 `m' = inv(2^16,q)(m + r' − (mr − 2^15 mod 2^16))`。`2^111 = inv(2^16,q)` 因为 `2^127 ≡ 1 (mod 2^127−1)`。P2 侧 `out = (raw + r')·2^111`，不含 correction，与论文 P2 分支一致。**正确。**

这与仿真 `truncation.py:267-337` 完全一致（`mask_input` 仅 party 0 加 `scale//2`；`finish_p1` 用 `centered_mod(mr − 2^15, 2^16)`；`finish_p2` 不含 correction）。

### 3.3 材料分发

M127 规范（`docs/M127_CHACHA20_PROTOCOL_V1.md:106-118`）：
- 流 1 GP1 → G、P1：U1 30、V1 6、W1 5、r1/r'1 8（49）
- 流 2 GP2 → G、P2：U2 30、V2 6（36）
- 流 3 GP2 → G、P2：测量 P2 份额 2
- 流 4 G：r/r' 64B
- 流 5 GP1 → G、P1：参数 P1 份额 34（实机改为编译期固定）

实机 `Gateway/MATERIAL/dealer.c:41-65`：
- 交错读 U1/U2、V1/V2，`dest = u1 + u2 = U`、`v1 + v2 = V`
- `W2 = U·V − W1`
- `r2 = r − r1`、`r'2 = r' − r'1`
- P2 correction = W2 + r2/r'2（13 个域元素 = 208B）

`Platform/peer_service.c:98-133`：
- P1 seed 生成 49 个：U1/V1/W1/r1/r'1
- P1 从 `words[36..40]` 取 W1、`words[41..48]` 取 r1/r'1 存材料池
- P2 seed 生成 36 个：U2/V2；correction 从 G 的 208B 取

**与规范一致。** G 知道 U、V、W、r 的完整值，是可信 client/dealer；论文 Remark 4 允许 trusted dealer，且 client 本来就知道明文，所以模型内成立。

### 3.4 提交与输出

`Common/round_runtime.c:166-174`：只有 `READY_SENT | READY_RECEIVED` 都置位才 `commit_if_ready`，把 pending 状态写入 state，再进入 OUTPUT。

`round_runtime.c:214-231`：P1 在 READY2（收到 P2 READY）后 commit，再 `runtime_emit(WIRE_OUTPUT)`；P2 在 `runtime_sent(READY)` 时 commit，再 `p2_client_publish`。**两方都在 commit 后输出，没有提前泄露。**

`peer_service.c` 的 `SNAPSHOT` 枚举仍存在，但 `READY2` 直接进入 `WAIT_OUTPUT`，没有交换快照；`test_records_append_local` 只记录本板份额，不交换对方的。**生产流程没有把 91B 公开快照放进在线路径。** 这与 `docs/SUBMIT_TO_OUTPUT_OPTIMIZATION_AUDIT.md:48` 的要求一致。

### 3.5 融合点积与旋转

`Common/field.c:116-137` 的 `field_acc_finish`：
- 9×32 位累加器（288 位），支持 10 个乘积 + canonical base（<2^258）
- 第一次折叠：`hi = acc[i+3]>>31 | acc[i+4]<<1`，即 `acc >> 127`
- 第二次折叠：`carry = folded[3]>>31 | folded[4]<<1`
- 一次条件减 q

`field_rotate127`（`field.c:147-169`）实现 127 位循环移位，即乘 2^shift mod q；`shift=16` 为乘 2^16，`shift=111` 为乘 2^111。**等价于论文的模乘，且避免一般乘法。**

`check_m127_fusion_math.py` 通过 15015 项精确整数检查（10/6/2 项点积、2^16/2^111 旋转），`check_field.py` 通过 57715×2 项 C 断言。**融合/旋转在数学与 C 实现层面都有证据。**

## 4. 实机确实走偏的地方

### 4.1 高：公开测试 profile，不是私密会话

证据：
- `Platform/peer_profile.inc:1` 注释 “Public three-board profile”
- `Platform/peer_profile.inc:8,13` 的 `peer_seed_key` 是固定 32B
- `Gateway/TEST/three_session.inc:1` 注释 “Public test-only correlated session”
- `Gateway/TEST/three_session.inc:6` 的 `three_keys` 与 `peer_profile.inc` 的 `peer_seed_key` 完全相同
- `Gateway/TEST/three_session.inc:12` 的 `three_mask_key`
- `tests/export_gateway_session.py:50` 明确 `public_test_only=True`
- `tests/export_client_fixture.py:14` 的 `KEY = bytes(range(32))`

后果：任何拿到固件/仓库的人可以生成 P1/P2 的全部材料（U/V/W/r/r'）和初始份额；若再能物理监听 P1-P2 SPI1 的 E/D 帧，可直接重构控制器矩阵和状态。即使不能监听，公开 mask key 使截断掩码 r 可预测，P1 若知道该 key 就能从 `mr` 恢复未截断的 `m`，论文 λ=64 的统计安全失效。

这**不是 Beaver/Trunc 公式错误**，而是“为了可重复验收而固定种子”的部署选择。文档已承认（`HANDOFF...:52-54`、`STARTUP_V2.md:85`）。

### 4.2 高：无 session 绑定，重启重用同一组材料

证据：
- `Common/m127_stream.inc:65-75`：`wire_seed_stream_init_id` 只接收 key 和 step；nonce = `"SC01" || LE64(step)`；没有 session_id。
- `Platform/peer_service.c:90`：直接用 `peer_seed_key` 初始化流，未调用 `wire_m127_key`。
- `Common/wire_identity.c:32` 定义了 `wire_m127_key`，但全仓库没有调用点（grep 只找到定义）。
- `peer_first = 4294967296`（2^32）固定；`three_first` 同样固定。
- `boot_epoch` 只用于启动握手，不参与材料密钥。

后果：每次上电，P1/P2 从 step=2^32 重新生成完全相同的 U/V/W/r/r'；固定参数份额也不变。对真实控制轨迹：
- P1 两次会话看到同一 `V` 下的 `D1 = z1−V`、`D2 = z2−V`，可得 `D1−D2 = z1−z2`，泄露状态差。
- P1 两次会话看到同一 `r/r'` 下的 `mr1`、`mr2`，可得 `mr1−mr2 = m1−m2`，泄露截断前的状态差。

论文 §VI-B 明确要求 PRF key 定期刷新；仿真 `roles.py:1416-1430` 也明确用 session/epoch/round 做域分离，避免相同 seed 重播时复用 Beaver/Trunc。**实机没有做到这一点。**

### 4.3 高：P1-P2 链路明文，CRC16 不是认证

证据：
- `Common/wire.c:23-87`：帧只有 1B tag、8B step、N 个 16B 残基、CRC16；没有 MAC、没有加密。
- `docs/FOUR_BOARD_ARCHITECTURE.md:64`：“软件片选和 CRC 都不提供物理链路保密性……若实际部署允许第三方探测导线，需另外确定认证和链路保密机制。”
- `docs/STARTUP_V2.md:85`：“启动代号和 CRC 不是认证、不是随机种子。”

论文 Assumption 3 的模型是 peer-to-peer secure channel（可用标准对称加密实现）。实机的 SPI1/UART 是明文；在“两方不共谋”的模型内，P1/P2 仍只能看到自己的份额，但**链路窃听者**可以直接拿到 E/D、suffix、截断消息，结合公开 key 或已知 U/V 即可重构。这不是论文的半诚实方模型，而是额外的物理威胁；当前没有防护。

### 4.4 中：参数份额固定，不是每会话重新 Share

论文 Protocol 3 第 1-3 行要求 client 每次离线 `Share(A,B,C,D,x0)` 并分发。实机的 `peer_initial_bytes`（`peer_profile.inc:7,12`）是编译期固定的 544B 份额，P1/P2 启动时直接 `load`，没有每会话重新生成。

单次会话内，固定份额仍是均匀随机的一份，不泄露 M；但跨会话不新鲜，且固件被读后长期有效。仿真支持 `preauthorized` profile（`seeded_material.py:15-18`），但也有 session/epoch 绑定；实机没有。

### 4.5 中：G 同时持有两方流密钥和 r

`three_session.inc:6` 的 `three_keys[2]` 同时包含 P1/P2 的 key；`three_mask_key` 也在 G 固件里。G 是可信 client/dealer，论文模型允许 client 知道明文；但 G 是独立板，物理上与 M 同属“可信客户端边界”（`FOUR_BOARD_ARCHITECTURE.md:15`）。若 G 被攻破，等价于 client 被攻破，协议本来就不保护 client。**模型内可接受，但不能把 G 当作“一个普通网关”**；它的信任等级与 M 相同。

### 4.6 中：ℓ=16 的控制精度与初态域

`docs/QUANTIZED_STABILITY.md:36-42`：ℓ=16 时位置误差界约 0.02184 m、摆角约 0.01940 rad；默认约 5° 初态不在证书椭球内。论文数值例子用 ℓ=32/40/48/56 达到 ε=2^-10。实机的 ℓ=16 是工程取舍，**不是安全偏离，但确实偏离论文例子的精度条件**；Theorem 1 的 ε 可以选择更宽的值，但当前证书没有给出与论文例子同量级的 ε。

### 4.7 中：验收证据缺口

实际运行结果：
- `check_field.py`：通过（O0/O2 各 57715 断言，6296 组操作数）。
- `check_m127_fusion_math.py`：通过（15015 项精确整数检查）。
- `check_m127_protocol.py`：通过，但输出明确 `production_firmware_changed: false`、`mcu_performance_verified: false`；它是 Python 参考，不是 C 固件验证。
- `check_three_gateway.py`：通过（24 输出、120 字段、121 次 SPI1、96 片补料、故障注入）。
- `check_secure_compute.py`：**失败**。它仍用 `configs/mcu_prime_128_pocklington.yaml` 的旧素数证据（modulus 170141183631304285516341429987394736183），与 M127 的 Q=2^127−1 不一致，`PrimeVerificationError: candidate_mismatch`。
- `check_round_runtime.py`：**失败**。`Common/wire.c:131` 在 `-Werror -Wconversion` 下有 sign-conversion 警告，主机库编译不通过。

这意味着：**M127 的 C 截断/单轮状态机对拍当前不可复现**；域运算和融合数学有独立证据，但 `secure_compute.c` 的 M127 截断没有当前通过的测试记录。这不是说 C 代码错（我逐行核对与仿真一致），而是验收链没有闭合。

### 4.8 低：P2 栈历史溢出

`docs/STARTUP_HANDSHAKE_RESET_AUDIT.md:9-42` 确认旧 1024B 栈小于 1432B 调用深度，可能破坏 `g_peer_spi2`。后续已改为 4KB 栈（`HANDOFF...:40`），静态深度 P2 1232B，余量足够；但实板中断叠加后的栈峰值仍未实测。

## 5. 优化项逐条判定

| 优化 | 位置 | 判定 |
|---|---|---|
| 矩阵 Beaver 前缀/后缀 | `secure_compute.c` | ✅ 等价，P1 的 `u1+E` 正确补 E·D |
| 每行 10 项融合点积 | `field_acc_*` | ✅ 等价；条件（canonical、9 limb、两次折叠）满足 |
| 2^16/2^111 旋转 | `field_rotate127` | ✅ 等价（2^127≡1） |
| 截断中心化低 16 位 | `field_centered_low_bits` | ✅ 与仿真 `centered_mod` 等价 |
| 前缀预计算 E | `peer_service.c:107-110` | ✅ 只提前不依赖状态的 E=M−U |
| 下一步 seed 预生成 | `peer_service.c:212` | ✅ 只生成 U/V，不依赖状态 |
| READY 提交 | `round_runtime.c` | ✅ 增强，不破坏安全 |
| 移除在线 SNAPSHOT | `peer_service.c` | ✅ 生产流程未交换 |
| 全双工合并 | 文档规划 | ⚠️ 未落地；当前仍单方向发送，无风险 |
| 固定矩阵 E 缓存 | 文档明确不做 | ✅ 未实现，避免协议分析缺口 |
| 截断消息缩成 2B | 文档明确拒绝 | ✅ 未实现 |
| CRC 表 | `wire.c` | ⚠️ 只影响 CPU；CRC 不是认证 |
| M127 素数 | `field.c` | ✅ 素数；λ=64 的会话级界 < 2^-42（文档自述），非 2^-64 |

## 6. 修复优先级

**高（安全）**
1. 接入每会话新鲜 `session_id`（32B 真随机/持久化），用 `wire_m127_key(root, session, controller_hash, stream_id)` 派生每会话流密钥；C 代码已有函数，只是没接线。
2. 每会话新 step 起点/epoch，禁止重启从同一 nonce 重放；nonce 必须绑定 session。
3. 私密根/密钥分发；不要把 `peer_seed_key`、`three_mask_key`、初始份额编译成公开常量；每会话重新 Share 参数，或至少 session 绑定。
4. P1-P2 链路加认证加密（或明确物理封闭边界并写进威胁模型）；CRC16 不能替代 MAC。
5. 生产固件关闭公开 golden、`three_expected`、份额导出；公开回放与私密运行用不同构建目标。

**中（验证）**
6. 把 `check_secure_compute.py` 的素数证据更新到 M127；修复 `check_round_runtime.py` 的 `-Werror` 编译，恢复 C 截断/单轮对拍。
7. 实板测栈峰值、25ms 周期、侧信道（Cortex-M3 长乘法数据相关时序）。
8. 复核 ℓ=16 的误差界与 5° 初态域；接真实传感器/PWM 后重新做闭环验收。

**低（工程）**
9. 把 `SNAPSHOT` 枚举清理掉，避免误用。
10. 记录 G 的信任等级：G 与 M 同属可信客户端，不是普通网关。

## 7. 实际验证记录

| 命令 | 结果 |
|---|---|
| `check_field.py` | PASS：O0/O2 各 57715 断言，6296 组操作数 |
| `check_m127_fusion_math.py` | PASS：15015 项精确整数检查 |
| `check_m127_protocol.py` | PASS：Python 参考；`production_firmware_changed=false` |
| `check_three_gateway.py` | PASS：24 输出、120 字段、121 次 SPI1、96 片补料、故障注入 |
| `check_secure_compute.py` | FAIL：旧素数证据 `candidate_mismatch` |
| `check_round_runtime.py` | FAIL：`wire.c:131` sign-conversion（`-Werror`） |
| `results/three-004-g/comparison.csv` | 24/24 `match=True`，采样到输出 9–24 ms |
| `results/duplex-three-005-006-analysis` | 优化后在线约 6 ms，25 ms 采样/输出间隔，missed_periods=0 |

## 8. 最终回答

**有没有走偏协议？** 没有。Beaver、Trunc、双份额、client/dealer、提交顺序都与论文和仿真一致；实机是仿真的 1:1 移植，不是“看起来像”的复现。

**有没有走错？** 有，但不在密码学公式，而在“安全壳”：
- 公开测试根/固定密钥/固定 session/固定 step → 跨会话材料重用、截断掩码可预测；
- P1-P2 链路明文 + CRC16 → 论文 secure channel 前提未实现；
- 参数份额固定 → 不是每会话重新 Share；
- G 持两方 key → 信任边界扩大；
- ℓ=16 → 控制精度不是论文例子；
- 测试脚本过期 → M127 C 截断/单轮对拍当前不可复现。

**一句话：协议是对的，安全壳还没装上；把公开测试 profile 当生产配置，就是“已经不安全”的直接原因。**
