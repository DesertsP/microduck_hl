# 共享控制策略

[仿真](../sim/README.md)与[真机部署](../real/README.md)从本目录读取已冻结的纯 C 控制策略包。运行时无需神经网络。各策略的研发溯源与局限见[策略来源](../docs/POLICY_PROVENANCE.md)。

## 策略目录

### 1. [`night01_main`](night01_main/manifest.json)（V1 全套步行 + 技能 + 四向起身基线）

| 文件 | 用途 |
|---|---|
| [controller.c](night01_main/controller.c) | 61 维观测，14 个关节输出，50 Hz |
| [constants.bin](night01_main/constants.bin) | 小端 float64 常量（3,837,565 doubles），按清单核对长度和 SHA-256 |
| [manifest.json](night01_main/manifest.json) | 冻结版本、各技能选型、槽位顺序与摘要 |
| [frozen.lock.json](night01_main/frozen.lock.json) | `night01_main`、`csrc/engine/*` 与 `assets.lock.json` 的核心冻结摘要 |

### 2. [`fusion_v1`](fusion_v1/README.md)（Fusion 联合步行 / 跌倒保护 / 起身 / 坐立，支持 m02 & m03）

| 文件 | 用途 |
|---|---|
| [walk.c.gz](fusion_v1/walk.c.gz) | 冻结 Fusion 步行与倒地起身核心 C 源码（叠加 [csrc/manual/](../csrc/manual/) 生成 m02/m03） |
| [sit.c.gz](fusion_v1/sit.c.gz) | 冻结坐立与交接（`brake_transfer`）C 源码 |
| [gains.json](fusion_v1/gains.json) | 12 个锁定 G37 步行增益，与 `night01_main/constants.bin` 摘要绑定 |
| [lock.json](fusion_v1/lock.json) | `walk.c.gz` 与 `sit.c.gz` 解压后的 SHA-256 冻结清单 |

## 离线核验

在项目根目录运行以下命令核对全部冻结策略与锁文件（只读，仅使用 Python 标准库）：

```sh
python -I -B -S policies/verify.py
```

原始阶段实验交付副本保存在只读归档标签 [`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/release/night01_main/manifest.json) 中。新策略请以独立子目录加入 `policies/` 并登记到 [registry.py](../src/microduck/controllers/registry.py)，保留既有冻结版本不动。
