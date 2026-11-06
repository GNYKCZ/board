# P1 / P2 标准库工程

**当前三板无电机入口：** [G / P1 / P2 三板验收说明](G_THREE_BOARD_ACCEPTANCE.md)。G 已改为 `board/Gateway/G.uvprojx`；P1/P2 原工程分别接 USART2 与 SPI2，旧自动两板回放不再编入这两份工程。下文保留历史移植资料，旧 I²C、client 与 BuildTest 操作不作为本轮入口。

倒立摆实板改用屏口接独立网关，后续接线与四板架构以 [IP570 四板通信架构重规划](FOUR_BOARD_ARCHITECTURE.md) 为准。以下记录原三板固件与验证基线。

已完成资源初始化和六针 OLED 启动板号显示，用户已确认两块屏幕实测正常。现已安装 UART、SPI、I²C 板级通信驱动和中断入口，上电后等待会话调度器装载配置并启动事务。[驱动接口与测试边界](Platform/README.md) 给出调用顺序和接板验收内容。

测试记录保存于每板 `g_test_records`，24 步公开向量逐项核验后可记录 PASS，并在终态显示 DONE/PASS/FAIL。PC 导出后进行二次重构和归档，参见 [两板测试数据操作](TWO_BOARD_TEST_PLAN.md)。启动自检成功不会被标成 24 步测试通过。

已提供独立 `--two-board-test` 测试构建，上电自动装载公开会话并运行 24 步，结束后通过两块板各自的 Type-C 转 TTL 导出。烧录和采集步骤见 [两板测试快速操作](TWO_BOARD_QUICKSTART.md)。

后续移植以 [P1 P2 单片机移植实施基线](MCU_PORTING_BASELINE.md) 的首版方案为准。首轮按 25 ms、300 kHz I²C 目标、P2 本地生成测量份额和低水位 2 联调。本文区分当前上电功能和已在电脑端验证的运行模块。I2C 提速和材料预装链路扩展待实施。

P2 预装分片、信用查询与测量写入的主机契约已冻结，见 [P2 预装材料和信用反馈字节规范](P2_PRELOAD_WIRE_V1.md)。

客户端已提供独立的裸板回放和三板公开测试入口。三板 24 步通过主机模拟事务，接线实测待完成。构建、接线和验收见 [客户端实施方案](CLIENT_IMPLEMENTATION_PLAN.md)。原厂工程仍可作为本地 PD 对照，硬件、单位和模型核对见 [客户端调研](CLIENT_PORTING_RESEARCH.md)。

P1、P2 工程使用 STM32F103C8T6、SPL V3.5.0、CMSIS V1.30、中容量 STM32F10X_MD 启动文件，64 KB Flash / 20 KB RAM，无 HAL/RTOS。两套工程共用 `Common/field.c`，移动工程时需保留 `Common` 相对于工程目录的位置。按原理图的外部 8 MHz 晶振配置，HCLK/PCLK2 为 72 MHz，PCLK1 为 36 MHz，SysTick 为 1 ms。

## 工程和构建

打开 `P1/P1.uvprojx` 或 `P2/P2.uvprojx`。Keil 使用 ARM Compiler 5、MicroLIB、本机已有的 STM32F1xx_DFP 2.4.1。旧 CMSIS 未适配 Compiler 6。从 E:/secure 执行：

```powershell
python board/build.py
python board/verify_build.py
python board/tests/check_field.py
python board/tests/check_oled.py
```

构建器默认使用 D:/Keil_v5/ARM/ARMCC，可用 --toolchain 指定位置；生成的 HEX、BIN、AXF、MAP、日志在各工程 Build 目录。构建不连接或烧录硬件。verify_build 检查项目源文件、C8 内存范围、启动向量、HEX 校验和及 HEX/BIN 一致性。

## 六针 OLED 的新接线：两块板相同

用户确认实物为 GND/VCC/SCL/SDA/RES/D/C 六针 OLED，属于原参考的写入式 SPI，不是四针 I2C。按丝印连接，不按排针位置猜测。

| OLED 丝印 | 各自单片机连接 | 功能 |
|---|---|---|
| GND | GND | 共地 |
| VCC | 按模块额定电压供电 | 确认支持 3.3 V 供电后可接板上 3V3；信号为 3.3 V |
| SCL / D0 | PB8 | 软件 SPI 时钟，空闲低 |
| SDA / D1 | PB9 | 串行数据输入，MSB 先发 |
| RES / RST | PA0 | 低有效复位 |
| D/C / DC（口述 DSC） | PA1 | 低=命令，高=显存数据 |

**不能继续插原 OLED 插座。**参考屏原来的 PB3=RES、PA15=D/C、PB5=SCL、PB4=SDA 与板间 SPI1 冲突，必须移接上表。六针屏无需增加片选线。原先的 OLED I2C2 初始化已取消，P1/P2 的 PB10/PB11 留空。OLED 不占硬件 SPI、I2C 或 DMA，只启动刷新一次。

## 三块板资源

客户端为原倒立摆板；P1、P2 是额外两块 F103C8T6。不同芯片的同名引脚不是冲突。

| 功能 | 客户端 | P1 | P2 |
|---|---|---|---|
| 客户端—P1 | USART3 PB10 TX/PB11 RX | USART1 PA9 TX/PA10 RX | — |
| 客户端—P2 | I2C1 重映射 PB8 SCL/PB9 SDA，主机 | — | I2C1 PB6 SCL/PB7 SDA，从机 |
| 板间 SCK | — | PB3 输出 | PB3 输入 |
| 板间 MOSI | — | PB5 输出 | PB5 输入 |
| 板间 MISO | — | PB4 输入 | PB4 输出 |
| 板间 CS/NSS | — | PA15 输出，高空闲 | PA15 硬件 NSS，上拉输入 |
| READY | — | PB0 下拉输入 | PB0 输出，初始低 |
| 六针 OLED | 保留客户端原屏 | PB8/PB9/PA0/PA1 | PB8/PB9/PA0/PA1 |
| SWD | 保留 | PA13/PA14 | PA13/PA14 |

客户端 PB10→P1 PA10；客户端 PB11←P1 PA9。客户端 PB8↔P2 PB6，客户端 PB9↔P2 PB7。P1/P2 的 PB3、PB4、PB5、PA15、PB0 各自同名连接。三板共地。

每块 P 板用 11 根业务信号脚（板间 SPI 4、READY 1、客户端 2、OLED 4），另保留 SWD 2 根。SPI1 先重映射，最后关闭 JTAG、保留 SWD，之后不再修改 MAPR；SWJ_CFG 读回不可靠，不用于自检。

P1 如果是带板载 CH9102/CH340 的 C03C，外接客户端 TX 前需隔离 PA10 上的板载转串口 TX，不能仅靠不插 USB 认定已隔离。客户端—P2 的 I2C 需上拉至 3.3 V（短线可从 4.7 kΩ 开始，结合现有上拉调整）；这不涉及 OLED。

## 外设与 DMA

板间 SPI1：P1 主机/P2 从机，Mode 0、8 位、MSB、全双工，72 MHz/64=1.125 MHz。P1 USART1=115200 8N1。P2 I2C1 的 7 位地址为 0x32，SPL OwnAddress1=0x64，客户端可先用 100 kHz。

| 板卡/外设 | DMA1 RX | DMA1 TX |
|---|---|---|
| P1 SPI1 | Channel 2 | Channel 3 |
| P1 USART1 | Channel 5 | Channel 4 |
| P2 SPI1 | Channel 2 | Channel 3 |
| P2 I2C1 | Channel 7 | Channel 6 |

每块芯片内部四个通道无冲突，通信缓冲区 4×64=256 字节，OLED 显存另占 1024 字节。DMA 地址、方向、长度、字节宽度、内存递增、普通模式和优先级均已配置，但通道、中断、外设 DMA 请求保持关闭；尚无协议 IRQ，不能直接启用它们。

SPI1 SPE 关闭、P1 CS 高、P2 READY 低；P1 USART1 的 UE 关闭；P2 I2C1 外设已开、ACK 关闭，因此当前访问 NACK 是预期。后续仍需补齐协议、DMA/外设事件中断、帧边界、超时和错误恢复。

## 显示及上板检查

Source/board.c 初始化资源。Source/oled.c 沿用原屏复位、初始化命令、页寻址和扫描方向；oled_graphics.c 提取 P、1、2 字模（8×16 放大两倍）居中显示。先写完整显存，再打开显示，不复制电机或无关后备域操作。

启动路径为 `Board_Init` 自检、`OLED_ShowBootRole`、再次自检外设、运行公开数值向量，最后进入待机。屏幕稳定和复位约 210 ms，再加发送时间。

用 SWD 下载对应固件（BOOT0=0），按新接线接屏。调试器检查 g_board：

- initialized=1、errors=0、fault=0、assert_line=0。
- field_self_test_errors=0，且 initialized=1 时表示公开数值自检通过。`errors` bit8 表示数值自检失败。
 wire_self_test_errors=0，且 initialized=1 时表示极简应用帧自检通过。`errors` bit9 表示帧自检失败。
- hclk_hz=72000000、pclk1_hz=36000000、pclk2_hz=72000000，systick_ms 持续增长。
- oled_status=1 表示发送序列完成。六针 SPI 无 ACK/读回，此值不证明屏幕存在或已点亮，必须实物观察 P1/P2。

errors：bit0 时钟，bit1 重映射，bit2 通信 GPIO，bit3 SPI，bit4 DMA，bit5 客户端，bit6 OLED GPIO，bit7 SysTick。自检用于当前通信待命阶段，收发启动后不要比较动态寄存器。时钟启动失败会停止后续初始化；实际供电/晶振异常仍须排查。

黑屏先检查供电、GND、RES、D/C、新信号线，确认没有还插旧 OLED 接口。板号显示成功也不能替代通信验收。

## 参考和电脑端验证

用户指定的 HARDWARE/LED 只控制 PA4 指示灯，显示参考是同工程相邻 HARDWARE/OLED（WHEELTEC Version 1.0，2021-12-09），代码保留来源说明。标准库和启动文件来自资料中的 Tb6612demo，保留原厂版权。MCU 映射参见 [ST RM0008](https://www.st.com/resource/en/reference_manual/rm0008-stm32f101xx-stm32f102xx-stm32f103xx-advanced-arm-based-mcus-stmicroelectronics.pdf)。

tests/check_oled.py 使用 MinGW GCC（默认 D:/mingw64/bin/gcc.exe，可 --compiler 指定）编译实际 OLED 驱动，在 GPIO 模型上检查复位、1073 个发送字节、位序、D/C、完整显存、两种板号及板间引脚隔离。测试目录不会加入固件。

编译、固件校验和电脑端 GPIO/显存测试通过只证明相关软件检查通过；用户另已确认 P1/P2 屏幕实测正常，通信和算法尚未验收。预期显示图是实际生成显存的解码预览，不是实物照片。

## 当前数值移植进度

`Common/field.c` 实现候选固定模数的 128 位模加、模减、模乘、取负、16 字节大端编解码、中心化整数转换和中心化低位。模乘采用 Montgomery 约简，对外输入和输出始终为 `[0,q)`。此实现尚无侧信道验收。

主机测试分别以 `-O0` 和 `-O2` 编译同一份 C 源码。每档对照 6,849 对操作数，通过 61,761 项断言。两套 ARM 固件均已生成并验证启动向量、内存范围和自检函数链接。实际板上的 `field_self_test_errors` 和运算耗时待烧录测量。

## 极简应用帧对照

本地参考版本为 main 的 `ca15468`，已核实包含 `fe596a4` 与 `181303a`。运行以下命令检查固件向量是否仍与 Python oracle 一致，同时导出含步号、整数、期望字节、round ID 与 binding 的公开 JSON。

```powershell
.\secure_pid_hvac\.venv\Scripts\python.exe board/tests/export_wire_kat.py --check
```

`Common/wire.c` 实现固定候选尺寸的九字节应用头和残基编码。向量覆盖六种 tag、11 条有效方向和大于 32 位的步号。tag 6 线上为二进制，Python 内部兼容对象使用 base64。C 分开解析回执头和验证输出份额，协议层负责在二者之间登记提交事实。上板自检时，`wire_self_test_errors` 的 bit0–10 对应 11 条向量，bit11–13 对应错误方向、坏长度、非法输出和旧版 P2 输入长度校验。

上电自检也会计算候选配置的规范化 context digest、binding 及各向量的 round ID。bit14 对应 context digest 或 binding 不匹配，bit15 对应 round ID 不匹配。身份计算接口接收有效 UTF-8 的 NUL 结尾字符串。外层长度、链路 CRC、会话状态机和材料预装扩展仍待接入。

## 矩阵 Beaver 与安全截断

`Common/secure_compute.c` 实现固定 5×6 矩阵的单方前缀、后缀计算，以及对前四个状态分量执行的 Protocol 2 截断。控制输出份额保持原尺度。截断中 P2 导出四个掩码，P1 打开遮蔽值，先按 q 中心化再求带半单位校正的低 16 位。两方输出为本地计算结果，跨步材料身份、READY 与提交由后续会话层管理。

矩阵前缀接口返回 34 个元素的只读视图。必须在打开前缀之前编码，打开后该视图失效。打开前缀后可复用整组 U/V 的存储，计算对象已保存后缀所需的两个 V 分量。

```powershell
.\secure_pid_hvac\.venv\Scripts\python.exe board/tests/check_secure_compute.py
```

主机对拍覆盖 80 轮双参与方矩阵运算、332 行截断，以及中心化边界和非法、重复操作。

## 两方单轮运行入口

`Common/round_runtime.c` 将原 profile 的 tag 1–6 串成可连续推进的单方状态机。P2 按既有 tag 1 布局读取校正数据，P1 从本地池领取本步材料。矩阵与截断复用一块工作区，当前状态与待提交状态独立保存。前缀和后缀都要求本方物理传输完成才接收对方帧。P2 完成截断帧传输后进入 READY。本方 READY 传输完成且对方 READY 校验成功后提交状态，然后导出 tag 6。输出帧传输结束后开放下一轮。坏步号、提前 READY、重复 READY 或错误传输完成事件会封闭运行对象，已提交状态保留。

调用方负责验证 RX 会话绑定、生成和绑定 U/V、按物理顺序交付事件。SPI 同事务的 TX 完成与 RX 都就绪时，先交付 TX 完成。TX 缓冲由调用方持有，发完前不得覆盖。

`Common/material_pool.c` 提供四槽材料池，每槽保存 208 字节校正载荷及步号和状态。P1 在启动前缀前领取本步材料，绑定后清除载荷并保留已消费标记，输出发完后才滑动窗口和释放信用。未来窗口内允许乱序预填；重复、旧步、越窗、错绑定和非法残基均被拒绝。运行故障封闭整个池。材料池 API 当前接收完整记录，I2C 分片组装与信用查询需在新的预装 profile 中定义，P2 现有 253 B 帧保持原布局。

当前运行入口由电脑端测试驱动，DMA 驱动、材料预装 profile 及固件主循环接入属于后续阶段。

```powershell
.\secure_pid_hvac\.venv\Scripts\python.exe board/tests/check_round_runtime.py
```

对拍从大于 32 位的步号连续运行 24 轮，比较原版 Python 应用帧、双方控制输出份额及每轮提交的状态份额，同时覆盖四槽预填与循环补货、重复材料、错绑定、失效池和发送完成门槛。
