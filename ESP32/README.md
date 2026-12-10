# Arduino ESP32-S3 三板共用联调工程

打开 `ESP32.ino`。G、P1、P2 使用同一份程序，串口设置各自角色，对端配置保存在各模块的 NVS。这个工程提供两项联调。本地 SPI 回显对应 STM32 的 `WifiBridgeCheck`。ESP-NOW 加密回显用于独立试验三对无线链路和不同包长，G、P1、P2 的实驱控制报文仍需通过后续桥接层接入。

## 编译选项

- 开发板 `ESP32S3 Dev Module`。
- `Flash Size` 选 16 MB，`PSRAM` 选 OPI PSRAM，适用于 `ESP32-S3-WROOM-1-N16R8`。
- 使用原生 USB 线时打开 `USB CDC On Boot`。使用外接 USB 转串口接 UART0 时关闭它。
- 板卡核心选乐鑫 Arduino ESP32 3.3.12。官方中国镜像的版本标记为 `3.3.12-cn`。Arduino 自带该核心使用的 SDK，无需单独安装 ESP-IDF。旧核心 2.0.9 的 ESP-NOW 上限为 250 字节，可用于短包联调。 [乐鑫 Arduino 发布记录](https://github.com/espressif/arduino-esp32/releases/tag/3.3.12)

## 本地 SPI 和无线分别联调

ESP32 的 SPI2 从机使用 GPIO12、11、13、10 对应 SCLK、MOSI、MISO、CS，GPIO4 为高有效 READY。一个 64 字节请求的内容在下一笔 SPI 事务返回。STM32 侧接线和联调镜像见 [IP570 接线说明](../docs/IP570_WIFI_BRINGUP.md)。

串口监视器设为 115200 波特，发送带换行的命令。刚烧录时用 `status` 查看每个模块的 MAC、角色和 ESP-NOW 包长上限。分别设置 `role G`、`role P1`、`role P2`。三块模块在 2.4 GHz 信道 6 直接收发。

每对模块相互配置站点 MAC 和相同的 16 字节 LMK。不同对使用不同的 LMK。下例占位符需替换成本地实物值；不要把使用的 LMK 写进仓库。每个模块配置两个对端。

```text
peer P1 <P1 的 MAC，冒号分隔> <32 个十六进制字符的 LMK>
ping P1 64
```

先分别测试 G–P1、G–P2、P1–P2，再测试较长的包。对现有 P1–P2 资料，可试 `ping P2 759`，对应 747 字节的帧加 12 字节桥接头。输出 `PONG` 的往返时间从本端提交发送量到本端收包回调，包含对端的排队与回显处理。联调规定 1 秒截止，按本端收包回调的时间判定。联调工程目前使用 SDK 默认 ESP-NOW 速率，这个时间不用于 9 ms 闭环验收。

## 无硬件检查

在仓库根目录运行 `python tests/wifi_sim/check_arduino_radio.py`。同一份 `RadioProbe.cpp` 建模运行在 G、P1、P2 三个实例中，测试六种收发方向、64/759/1470 字节、重复/旧包、错误 MAC/密钥、超时和 32 位微秒计时回卷。SDK 模型提供事件队列和对端校验。真实射频、ESP32-S3 内部硬件寄存器、SPI 电气时序及整套控制业务仍需实测。
