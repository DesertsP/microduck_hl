# 控制策略与指令监管层（`policies/`）

[离线仿真](../sim/README.md)与[真机部署](../real/README.md)共同从本目录读取冻结的纯 C 控制策略与实时指令监管源码。运行时无需神经网络。各策略的研发溯源与局限见[策略来源](../docs/POLICY_PROVENANCE.md)。

## 1. 冻结策略内核（`kind = policy`）

### [`night01_main`](night01_main/manifest.json)（V1 基线：步行 + 8 项技能 + 四向起身）
| 文件 | 用途 |
|---|---|
| [controller.c](night01_main/controller.c) | 61 维观测，14 关节输出，50 Hz（42 KB） |
| [constants.bin](night01_main/constants.bin) | 小端 float64 常量（3,837,565 doubles，30.7 MB），由 `night01_main` 与 `fusion_v1` 共享 |
| [manifest.json](night01_main/manifest.json) | 冻结版本、各技能选型、槽位顺序与摘要 |
| [frozen.lock.json](night01_main/frozen.lock.json) | `night01_main`、`sim/engine/*` 与 `assets.lock.json` 核心冻结摘要 |

### [`fusion_v1`](fusion_v1/README.md)（旗舰：联合步行 / 跌倒保护 / 起身 / 坐立交接）
| 文件 | 用途 |
|---|---|
| [walk.c.gz](fusion_v1/walk.c.gz) | 冻结 Fusion 步行与倒地起身核心 C 源码 |
| [sit.c.gz](fusion_v1/sit.c.gz) | 冻结坐立与交接（`brake_transfer`）C 源码 |
| [gains.json](fusion_v1/gains.json) | 12 个锁定 G37 步行增益，与 `night01_main/constants.bin` 摘要绑定 |
| [lock.json](fusion_v1/lock.json) | `walk.c.gz` 与 `sit.c.gz` 解压后的 SHA-256 冻结清单 |

## 2. 活跃指令监管与起身阻尼层（`kind = supervisor`，[`supervisor/`](supervisor/)）

源无关的实时指令监管 C11 模块（叠加在 `fusion_v1/walk.c.gz` 外层，适用于手柄、网页或上层规划器等任意实时速度指令源）：
- 公共契约头文件：[abi.h](supervisor/abi.h)、[fusion_state.h](supervisor/fusion_state.h)、[command_session.h](supervisor/command_session.h)、[rise_damping.h](supervisor/rise_damping.h)
- C 实现与纯标准库拼装器：[command_supervisor.c](supervisor/command_supervisor.c)（m02）、[rise_damping.c](supervisor/rise_damping.c)（m03）、[compose.py](supervisor/compose.py)

## 离线核验

在项目根目录运行以下命令核对全部冻结策略、C 引擎与清单（只读，100% Python 标准库）：

```sh
python -I -B -S policies/verify.py --list
```

策略与监管变体注册表见 [registry.py](registry.py)。历史交付副本保留于只读标签 [`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/release/night01_main/manifest.json)。
