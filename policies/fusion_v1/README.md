# `fusion_v1` — Fusion 联合步行 / 恢复 / 坐立冻结策略包

本目录保存经盲测验收的旗舰纯 C 控制策略（零运行时神经网络依赖）：

- [walk.c.gz](walk.c.gz)：冻结联合步行与连续倒地起身 C 核心
- [sit.c.gz](sit.c.gz)：冻结坐立与交接（`brake_transfer`）C 核心
- [gains.json](gains.json)：12 个锁定 G37 步行增益（与 `policies/night01_main/constants.bin` 摘要绑定）
- [lock.json](lock.json)：原始解压后 SHA-256 冻结校验清单

叠加 [../supervisor/](../supervisor/)（`command_supervisor.c` 与 `rise_damping.c`）后即生成真机 `fusion-m02` / `fusion-m03` 服务源码（见 [../../real/fusion/build_overlay.py](../../real/fusion/build_overlay.py) 与 [../../real/fusion/DEPLOY.md](../../real/fusion/DEPLOY.md)）。

在仓库根目录运行 `python -I -B -S policies/verify.py` 可离线核对全部 SHA-256 摘要。
