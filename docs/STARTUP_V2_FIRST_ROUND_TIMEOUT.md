# 启动 v2 首步超时排查

2026-11-05 20:09 UTC+8。

用户提供 19:56 实物日志，READY 后 S，首步约 500 ms 后 G 103、pending=3。results/three-003-g 和 three-002-peers 已被本轮记录覆盖；交接文件中对它们属于旧固件的描述不再适用。

联合证据保存在 results/startup-v2-001-combined：G first_error=103、business_error=3、applied=0、fragments=16、credit_queries=5；P1/P2 first_error=400、count=0。G count=1 是未完成的时间线行，不是一个有效输出。失败行中的巨大 sample-to-output 数字包含未写终点的无符号差值，不作为实测延迟。

发现并修复 Platform/peer_service.c 的时间快照缺陷：PeerService_Poll 入口读取 now，随后 uart_poll/spi_poll 可以在 SysTick 跨毫秒后更新 round_started 或 waiting_started；使用旧 now 做无符号相减可立即误报超时。现改为在轮询完成后、超时判断前刷新 now。两板共用此修复，G 未修改。

tests/peer_service_host.c 新增可控的轮询内 SysTick 推进；check_startup_v2.py 新增 systick_during_poll。修复前该案例复现两板 400、G 103；修复后完成 24 输出、120 字段及三包联合核验。其余十个启动案例通过。check_peer_build.py ARM5 链接、向量和栈预算检查通过，P1 ROM/RAM=30060/15744，P2=32228/16080，栈各 4096 B。

上述是软件复现，不证明实物所有因果。下一步用户在原工程 Rebuild 并烧录 P1/P2；G 若仍为本轮 v2 镜像可沿用。全部三板复位，等 READY，再发 S。保持供电导出到新的批次目录，避免覆盖本轮原包。实物尚未通过，不接电机、不宣称稳定 25 ms。
