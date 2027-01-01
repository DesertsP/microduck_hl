# 四组资格证据核对

将同一候选的主面板、压力、前进、后退与坐起回归放在一起检查。可并列多套完整开发归档。最终审计时可另传一套锁定后的独立结果，必须能追溯到其中一套开发证据。工具仅核对记录及相互关系，不运行控制器、仿真、训练或部署，不修改既有评分。

## 已验证的开发示例

[示例报告](pre29_31/REPORT.md)和[结构化结果](pre29_31/review.json)覆盖两套完整开发归档。两套采用相同的 8,368 个 q09 工况，逐案轨迹哈希与关键评分一致，不能合并分母。

| 归档 | 保护 | 主面板标准垫 | 对判断有影响的事实 |
|---|---|---|---|
| pre29 · U08M | 满足 | 62→53 跌，降幅 14.52% | 保护满足，低于 30% 目标 |
| pre31 · B45M | 否决 | 62→41 跌，降幅 33.87% | 9660061 的 short20 / splitR 新增滑移。9662041 的 long20 / enter 新增航向失败，完整穿越 6→5 |

在仓库根目录用项目 Python 复核。`--check` 逐字节核对两个文件，未提供时只允许写入新目录。这里预期退出码为 **1**，因为 pre31 确有保护否决。若证据不一致，程序会报告异常并退出 2。

```powershell
$py = '.\sim\.venv\Scripts\python.exe'
& $py -B -m unittest -v v2.qualification_review.test_review
& $py -B -m v2.qualification_review --archive pre29 --archive pre31 --out v2/qualification_review/pre29_31 --check
```

## 输入

- `--archive PREFIX` 按 `v2/evidence/PREFIX_main`、`PREFIX_stresses`、`PREFIX_forward` 和 `v2/regress/evidence/PREFIX_regress` 定位四组开发归档，可重复。
- `--dev MAIN STRESSES FORWARD REGRESS` 依次显式给出四个开发批次目录，可重复。前三组支持原始 `stats.jsonl` 或归档 `stats.jsonl.gz`，二者只能有一个。回归使用 `stats.jsonl.gz` 和 `summary.json`。
- 每套只接受一个非参考候选。不同候选可以并列。同名候选必须使用相同的完整 C 源码 SHA-256 和 12 个参数。所有统计只在本套和同面板内配对。
- 缺省只检查开发数据。**唯一冻结包和全部独立结果均已完成后**，可附加一次 `--frozen FREEZE_JSON MAIN STRESSES FORWARD REGRESS` 及明确的 `--regress-count N`。N 是独立回归开跑前确定的 `--count`，请勿根据结果调整。冻结清单同级目录须含 `source.c` 和 `knobs.json`。可用 `--protocol FILE` 额外核验冻结时的协议副本，否则只保留归档声明的协议哈希。

下例中的变量应取真实提名来源前缀、已完成的四个批次路径、冻结时锁定的回归数量及协议副本。`$reviewOut` 必须为新目录。终验入口不搜索目录或自动选择候选。

```powershell
$argsReview = @(
    '--archive', $nominatedPrefix,
    '--frozen', $freezeJson, $mainDir, $stressDir, $forwardDir, $regressDir,
    '--regress-count', $lockedCount,
    '--protocol', $protocolCopy,
    '--out', $reviewOut
)
& $py -B -m v2.qualification_review @argsReview
```

首次生成后，追加 `--check` 可只读复算。开发示例已验证，独立数据入口仅用内存中的开发清单检查分支逻辑，未读取独立结果。

## 判断和失败处理

| 退出码 | 判断 |
|---|---|
| 0 | 仅开发时，所有输入套保护满足。含独立结果时，独立保护满足且主面板标准垫降幅达到 30% |
| 1 | 仅开发时，任一套保护被否决。含独立结果时，独立保护否决 |
| 2 | 参数、归档、工况、哈希、跨套身份或复算异常，不能按成绩解释 |
| 3 | 独立保护满足，主面板标准垫未达到 30% 或基线零跌无法计算降幅 |

有独立结果时，只用独立套给出终验判断。提供的历史失败开发对照保留自身结论。提名来源本身必须满足保护且标准垫有改善，且其四组记录必须与冻结清单逐项相符。工具不会将多个候选拼成一套结果，也不会判定硬件准入。

## 核查范围

- [输入检查](inputs.py)先核验设计与完成清单、候选源码和参数、参考版本、仿真平台、套内评测文件指纹、分配区间及完整工况网格。复用[三面板网格](../summary/evidence.py)，单独列出回归历史网格，避免加载物理引擎。检查对象为归档内的指纹，相邻套的评测器指纹变化在 `evaluator_variations` 单列。无需当前工作区的物理和控制器源码与历史版本一致。
- [逐案统计](review.py)调用 [v2.check](../check.py) 和 [regress.audit](../regress/audit.py) 复核原始记录、评分一致性和保护，再按面板、地面检查新增硬失败、滑移、动作突变、木地原通过的 96 列哈希和完整穿越。穿越降幅与通过降幅按各地面判断，保留逐案丢失明细。滑移只统计已有 `slide` 或 `walk_slide`，坐起只覆盖行走窗。早停回合仍留在分母。新增硬失败包含新增跌倒。标准垫 30/60/90% 用原始整数计数逐档比较。
- [输出](report.py)中 `review.json` 按套保留分面板、分地面、故障原因、异常工况、评测和控制器指纹。`nomination` 字段为核对 [nominate.py](../nominate.py) 所需的归档摘要。重复工况核对关键字段及轨迹哈希，归档仅有哈希时不能据此重建逐帧轨迹。更细的区间、尾部和双参考解释见[三面板统计](../summary/README.md)。
- 单进程运行，限制常用数学库为单线程。只比较已存在的本地文件，不读取 Git 状态或设备。哈希用于检测记录不一致，不能证明数据来源可信或实验从未重复执行。
