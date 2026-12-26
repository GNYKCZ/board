# Profile 52 S2 四板编译产物

ARM Compiler 5.06 update 6，`-O1`，四板目标均为 `Live52`。G 预装两拍，G、P1、P2 各分配四槽。此归档为公开测试种子构建，烧录时使用同一套四板镜像。

| 板 | AXF（ELF） | 链接映射 | 烧录镜像 | 编译日志 |
| --- | --- | --- | --- | --- |
| G | [G.axf](G.axf) | [G.map](G.map) | [G.hex](G.hex) | [G.build.log](G.build.log) |
| M | [M.axf](M.axf) | [M.map](M.map) | [M.hex](M.hex) | [M.build.log](M.build.log) |
| P1 | [P1.axf](P1.axf) | [P1.map](P1.map) | [P1.hex](P1.hex) | [P1.build.log](P1.build.log) |
| P2 | [P2.axf](P2.axf) | [P2.map](P2.map) | [P2.hex](P2.hex) | [P2.build.log](P2.build.log) |

[构建及 SHA-256 清单](build.json) · [重编和私有配置说明](../../docs/IP570_PROFILE52_S2.md)
