# Microduck-HL — 0 NN, 0 RL and Code only as Policy

[English](README.en.md) · [独立仿真](repro/README.md) · [动作与起身](repro/ACTIONS.md) · [LLM 使用记录](docs/LLM_USAGE.md) · [许可](LICENSE)

我们的目标是让 Microduck 仅靠可读的控制程序学会站稳、行走、受扰后恢复平衡，并能完成没有现成示范的新动作。AI 负责写代码、分析失败和改进算法。机器人每一帧的动作都由本地程序根据机载观测、指令和自身状态计算。

**首轮实验已实现纯代码运行，研发阶段仍使用了神经网络。** 冻结版 `night01_main` 运行时无需神经网络。部分行走和收步反馈系数由原版 ONNX 的动作输出离线拟合得到。短程直行通过仿真验收，整套替换未通过。保留原版，冻结包未获真机准入。

## 从 GitHub 跑第一次仿真

Microduck HD1910 的双足步态实验。冻结策略每 20 ms 读取 61 维观测，用 C 代码和参数表生成 14 个关节目标。完整部署程序不在这项运行时结论的范围内。

准备 [Git](https://git-scm.com/downloads) 和 [uv](https://docs.astral.sh/uv/getting-started/installation/)。仓库仍为私有，克隆需要有读取权限的 GitHub 账号。以下命令从仓库根目录启动，不需要本地模型包、机器人、显卡或其他项目。

```sh
git clone --depth 1 https://github.com/DesertsP/microduck_hl.git
cd microduck_hl
uv run --project repro --locked python -m repro --require-pass
```

首次运行会安装依赖并编译 C 源码。默认在 CPU 上重新计算 7 秒 MuJoCo 仿真。标称机在 1 秒准备后按 0.20 m/s 指令走 4 秒，再用 2 秒收步。成功时 JSON 的 `results.code.success` 为 `true`。Windows 参考运行得到 350 帧、前移约 49.9 cm、停距约 12.8 mm。这里的前移量是实际计算值，指令速度不等于实测速度。

| 接下来可以做什么 | 在仓库根目录执行 |
|---|---|
| 在浏览器逐个看 13 项标称演示及翻滚对照 | `uv run --project repro --locked --extra video python -m repro.gallery`，打开输出的 `index.html` |
| 半速观看左脚踢球 | `uv run --project repro --locked python -m repro --task kick_left --view --rate 0.5` |
| 观看前倒自主起身 | `uv run --project repro --locked python -m repro --task rise_front --view` |
| 在图形桌面看原地换向 | `uv run --project repro --locked python -m repro --task pivot --view` |
| 在地面与时延扰动下走 10 米 | `uv run --project repro --locked python -m repro --task long --speed 0.16 --seed 73 --family 3` |
| 重算一个真实记录过的仿真跌倒 | `uv run --project repro --locked python -m repro --case r004852` |
| 在参考环境复核 11 个成功和失败案例 | `uv run --project repro --locked python -m repro.check --extended --exact` |

**精确对照使用 Windows x64。** Linux 已验证可以运行默认仿真，跨平台轨迹和任务结局会有差异。验证范围、参数、可选 ONNX 基准与平台实测见[独立运行说明](repro/README.md)。本入口覆盖核心步态、14 类全向指令、[八个技能、承重坐姿起立及四向起身](repro/ACTIONS.md)。用 `--list` 查看任务名。手柄连续压力测试和完整部署程序另见研究报告。

**动作演示与复验。** Windows 标称机上 13 项演示中有 12 项通过。前滚翻约 272° 后没能站稳，回放页另列同一版本在指定工况 `r023296` 完成约 360° 的片段。对 9,216 个技能试验和 10,240 个起身试验逐例复算，轨迹摘要、判定和可比指标均与原记录一致，其中包含原始失败。

## 许可与复核范围

原创内容使用 [MIT + NO CLAUDE（MITNC-1.0）](LICENSE)。此许可排除特定使用主体，按源码可见项目说明。机器人几何和第三方代码分别保留原许可，详见 [NOTICE](NOTICE) 和[资产来源](docs/references.md)。完整历史包含归档和少量回放样本。全部额外原始轨迹留在本地。查看首夜提交与标签时请使用完整 Git 历史。

## 我们如何定义这条路线

| 原则 | 在 Microduck-HL 中的含义 |
|---|---|
| **0 NN（零神经网络）** | 从设计、调参到运行，运动策略都独立于神经网络。不用神经网络生成示范、提供训练标签或搜索参数，不通过模仿学习、蒸馏或继承旧参数引入原版策略。大语言模型只作为开发工具，不充当动作教师，也不进入控制回路。 |
| **0 RL（零强化学习）** | 离线和在线都不用强化学习训练策略或价值函数。允许用物理仿真比较明确写出的候选控制律，通过数值优化、参数扫描或进化搜索调整增益、姿态和时序。 |
| **Code only as Policy（纯代码策略）** | 从状态估计、步态生成、动作切换到保护与恢复，每一步都能追溯到源码和来源明确的常量。允许物理公式、反馈控制、状态机和插值。检查范围包括环境、SDK 和上层服务中实际决定动作的逻辑，禁止隐藏模型调用、硬编码网络权重或用神经网络兜底。 |
| **Heuristic Learning（启发式学习）** | AI 从失败轨迹提出可检验的假设，修改策略代码，在相同工况下比较改动前后，再用未参与调参的虚拟机器检验泛化。记录改进、退化、失败和保留或回退的理由。 |

**如何区分独立研发与对照评测？** 按最终目标，先锁定任务标准，独立开发并冻结代码和参数，再让原版 ONNX 在相同条件下参加对照。原版输出不回流到策略开发。即使某个动作没有对应的 ONNX，也要核查它的初始化、共用平衡控制和收尾参数来自哪里。

**一次启发式迭代。** 我们发现机器人收到停令后仍会前后摇晃，幅度越来越大，于是尝试用机载角速度预测 15 ms 后的姿态。在[同一批 512 台虚拟机器的 4,608 次开发测试](night01/PROGRESS.md#1-月-1-日-0239)中，跌倒从 48 次降到 27 次。另一种延续步态相位的方案将跌倒降到 24 次，却有 355 次刹停不达标。两种方案都基于同一个行走控制器，因此这组结果只说明改动对稳定性和停距的影响。

## 实验范围

本轮实验覆盖全向 `walk`、跌倒保护与四向起身，以及另外八项动作。优先解决跌倒、起停与跨机器泛化。以下记录沿用当时的任务书和验收口径。

[现行挑战任务书](CHALLENGE.current.md) · [现行验收标准与判定](docs/acceptance.current.md) · [主线进度](night01/PROGRESS.md) · [揭盲后独立研究](night01/RESCUE.md)

## 交付与复现

[正式验收报告](night01/REPORT.md) · [V2 独立复算](night01/V2_COMPARISON.md) · [离线交互页](night01/REVIEW.html) · [复现与运行](night01/REPRODUCE.md)

- 正式实验分支 `experiment/night01`，唯一主候选 `night01_main`，冻结标签 `night01/frozen`（`04378a3`），成绩归档 `fd575d4`。[控制器](night01/release/night01_main/controller.c) 和 [常量](night01/release/night01_main/constants.bin) 运行时不依赖神经网络，部分反馈系数通过离线参考原版动作辨识。
- 3,072 条短测全部通过。两档 10 m 正式横偏上限 50 cm，分别通过 848/1,024 和 891/1,024。进阶上限 30 cm，分别通过 597 和 646 条。七项核心任务共 9 次跌倒，原版两种配置均无跌倒。按原标准保留失败，V2 为同一批数据的事后敏感性分析。
- `research/night01-rescue` 从 `04668bd` 分出，用新开发个体复核高延迟收步和起步反馈。[研究版 8](night01/RESCUE.md) 独立留出已完成，192 台 × 39 项 × 4 种控制配置共 29,952 条。常规 50 次起停新增 2 次跌倒，连续手柄合计多 4 次。**不采纳 8 号**，仅合入研究记录与复现材料。正式验收、研究与交付共用 2026-12-31 22:22:26 至 2027-01-01 10:22:26（UTC+8）的 12 小时离线预算。
- [里程碑](night01/MILESTONES.md) · [实验登记](night01/EXPERIMENT_REGISTRY.csv) · [优化与失败记录](night01/OPTIMIZATION_LOG.md) · [控制器谱系](night01/CONTROLLER_EVOLUTION.md)

## 从这里开始

1. [现行挑战任务书](CHALLENGE.current.md) 列出优先级、九项动作、起身与历次授权变更。
2. [现行验收标准](docs/acceptance.current.md) 汇总正式 V1、10 m 双门槛与 V2 的区别。两档全程最大绝对横偏均为 **50 cm 正式、30 cm 进阶**。
3. [开放研究路线](docs/plan.md) 汇总可组合的算法、在线适应与能力边界探索。
4. [实验安排与资源使用](docs/night-01.md) 区分原计划、实际仿真覆盖和揭盲后研究。
5. [Sim2Real 证据](docs/sim2real.md) 区分历史现场观察、冻结包仿真与尚缺的实机证据。
6. [参考项目](docs/references.md) 记录参考仓库、模型来源与对照链路。

> [开跑前任务书](CHALLENGE.md) 和 [原验收条文](docs/acceptance.md) 是 [冻结清单](night01/FROZEN.json) 校验的输入，保留当时的措辞。启动状态、动作范围与长测横偏请以上方现行版为准。

## 验收结论

- **耐久四项均未通过。** 600 秒站立通过 819/1,024，50 次连续起停通过 304/1,024。两档短测停距 P95 较导出基线下降 15.37% 和 15.15%，均未达到 20% 的超越目标。
- **能力仍有缺口。** 全向 14 项中 8 项达标，四向已倒地恢复确认 3,048/3,072。crouch 和 idle_chest 达到自定动作门槛，缺同契约原版对照。其他动作见[逐项判定](night01/REPORT.md)。
- **实机证据不足。** 现场静止片段来自另一个早期版本。冻结包缺独立实测留出、目标板时序和独立停机证据，详见[迁移诊断](night01/TRANSFER.md)。

## 既有探索的边界

以下数据来自正式实验前的 M0 离线探索，仅用于提出问题。**实机预测能力尚未验证**。正式成绩与基线见[验收报告](night01/REPORT.md)。

- 同一 ONNX 有不同的倍率与滤波记录。标称条件下 0.20 m/s 指令持续 4 秒，四种设置的前进量约 0.26–0.44 m。优先核实真实运行链。
- 在导出配置下，16 个开发场景中 0.12 m/s 有 9 次达到初步起步判据（前移 30 mm 且至少两次支撑切换）。0.20 m/s 全部达到，但横漂绝对值中位数约 165 mm。必须分开评价起步、方向和停止。
- 64 个随机工况 ONNX 回合中有 31 个出现髋侧摆目标超出包内标定区间，最大约 0.057 rad。记录的是仿真目标，不能据此推断实际关节越界。板端限幅、动作缩放及当前标定需要独立核实。

本地探索记录为 `runs/sweep-002` 与 `runs/dev-002`，生成版本 `9f94eb7`，逐回合表见[回溯归档清单](night01/checkpoints/retro02/manifest.json)。这些开发回合未计入正式盲测。
