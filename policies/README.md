# 控制策略与指令监管层（`policies/`）

[离线仿真](../sim/README.md)与[真机部署](../real/README.md)共同从本目录读取冻结的纯 C **Fusion v1** 策略内核与通用实时指令监管源码。运行时零神经网络依赖。

## 1. 冻结策略内核（`kind = policy`）：[`fusion_v1/`](fusion_v1/README.md)

| 文件 | 用途 |
|---|---|
| [walk.c.gz](fusion_v1/walk.c.gz) | 冻结 Fusion 联合步行、连续倒地起身与 7 项独立技能 C 核心 |
| [sit.c.gz](fusion_v1/sit.c.gz) | 冻结坐立与交接（`brake_transfer`）C 核心 |
| [constants.bin](fusion_v1/constants.bin) | 小端 float64 常量表（3,837,565 doubles，30.7 MB） |
| [gains.json](fusion_v1/gains.json) | 12 个锁定 G37 步行增益 |
| [lock.json](fusion_v1/lock.json) | `walk.c.gz` 与 `sit.c.gz` 解压后的 SHA-256 冻结清单 |
| [manifest.json](fusion_v1/manifest.json) | `fusion_v1`、`sim/engine/engine.c`、`sim/physics.json` 与 `assets.lock.json` 核心校验锁 |

## 2. 活跃实时指令监管与起身阻尼层（`kind = supervisor`）：[`supervisor/`](supervisor/)

源无关的实时指令监管 C11 模块（叠加在 `fusion_v1/walk.c.gz` 外层，适用于手柄、网页或上层规划器等任意实时速度指令源）：
- 公共契约头文件：[abi.h](supervisor/abi.h)、[fusion_state.h](supervisor/fusion_state.h)、[command_session.h](supervisor/command_session.h)、[rise_damping.h](supervisor/rise_damping.h)
- C 实现与纯标准库拼装器：[command_supervisor.c](supervisor/command_supervisor.c)（m02）、[rise_damping.c](supervisor/rise_damping.c)（m03）、[compose.py](supervisor/compose.py)

## 离线核验（100% Python 标准库）

```sh
python -I -B -S policies/verify.py --list
```

策略注册表见 [registry.py](registry.py)。首轮 V1 基线 `night01_main` 完整保存在只读标签 `archive/dual-policy-20270102` 与 `archive/research-20270102` 中。
