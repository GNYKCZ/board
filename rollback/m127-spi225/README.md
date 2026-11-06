# M127 实测基线与回退

此目录保存 2.25 MHz SPI1 联合回放通过那轮的三块板烧录镜像和会话文件。来源分别是原工作目录的 `results/three-006-g` 和 `results/three-007-peers`。镜像直接从实验归档复制，`SHA256SUMS` 记录文件校验值。

源码基线标签为 `m127-spi225-tested-baseline`，分支为 `m127-baseline`。要查看或恢复基线源码，先保存实验分支的工作，再执行

```powershell
git -C E:\secure\board-p25519 switch m127-baseline
```

板上回退使用本目录的原始 HEX。若只烧过 P2 周期探针，只需将 P2 恢复为 `P2.hex`。若三板均升级到将来的宽域协议，按板号分别烧录本目录的 `G.hex`、`P1.hex`、`P2.hex`，重新上电并按旧会话做一轮联合核验。切换 Git 分支不会改变已经烧录的固件。
