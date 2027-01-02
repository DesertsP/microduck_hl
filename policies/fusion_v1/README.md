# `fusion_v1` — Fusion 联合步行 / 恢复 / 坐立冻结策略包

本目录保存经盲测验收的纯 C 旗舰控制策略（零运行时神经网络依赖）：

- [walk.c.gz](walk.c.gz)：冻结联合步行、连续倒地起身与 7 项独立技能 C 核心
- [sit.c.gz](sit.c.gz)：冻结坐立与交接（`brake_transfer`）C 核心
- [constants.bin](constants.bin)：小端 float64 常量表（3,837,565 doubles）
- [gains.json](gains.json)：12 个锁定 G37 步行增益
- [lock.json](lock.json)：`walk.c.gz` 与 `sit.c.gz` 解压后的 SHA-256 冻结校验清单
- [manifest.json](manifest.json)：策略常量、仿真引擎与物理参数核心校验清单

叠加 [../supervisor/](../supervisor/)（`command_supervisor.c` 与 `rise_damping.c`）后即生成真机 `fusion-m02` / `fusion-m03` 服务源码（见 [../../real/build_overlay.py](../../real/build_overlay.py) 与 [../../real/reports/DEPLOY.md](../../real/reports/DEPLOY.md)）。

在仓库根目录运行 `python -I -B -S policies/verify.py` 可离线核对全部 SHA-256 摘要。
