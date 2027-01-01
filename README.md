# Microduck-HL — 0 NN, 0 RL and Code only as Policy

[English](README.en.md) · [独立仿真](repro/README.md) · [LLM 使用记录](docs/LLM_USAGE.md) · [挑战核对表](docs/RELEASE_CHECKLIST.md) · [许可](LICENSE)

Microduck HD1910 的双足步态实验。冻结策略每 20 ms 读取 61 维观测，用 C 代码和参数表生成 14 个关节目标。标题中的 0 NN、0 RL 指受测策略的运行路径。研发时曾离线查询 velstand 并辨识局部反馈，也将它作为独立基准。完整部署程序不在这项运行时结论的范围内。

## 从 GitHub 跑第一次仿真

准备 [Git](https://git-scm.com/downloads) 和 [uv](https://docs.astral.sh/uv/getting-started/installation/)。仓库仍为私有，克隆需要有读取权限的 GitHub 账号。以下命令从仓库根目录启动，不需要本地模型包、机器人、显卡或其他项目。

```sh
git clone --depth 1 https://github.com/DesertsP/microduck_hl.git
cd microduck_hl
uv run --project repro --locked python -m repro --require-pass
```

首次运行会安装依赖并编译 C 源码。默认在 CPU 上重新计算 7 秒 MuJoCo 仿真。标称机在 1 秒准备后按 0.20 m/s 指令走 4 秒，再用 2 秒收步。成功时 JSON 的 `results.code.success` 为 `true`。Windows 参考运行得到 350 帧、前移约 49.9 cm、停距约 12.8 mm。这里的前移量是实际计算值，指令速度不等于实测速度。

| 接下来可以做什么 | 在仓库根目录执行 |
|---|---|
| 在图形桌面看原地换向 | `uv run --project repro --locked python -m repro --task pivot --view` |
| 在地面与时延扰动下走 10 米 | `uv run --project repro --locked python -m repro --task long --speed 0.16 --seed 73 --family 3` |
| 重算一个真实记录过的仿真跌倒 | `uv run --project repro --locked python -m repro --case r004852` |
| 在参考环境复核 11 个成功和失败案例 | `uv run --project repro --locked python -m repro.check --extended --exact` |

**精确对照使用 Windows x64。** Linux 已验证可以运行默认仿真，跨平台轨迹和任务结局会有差异。验证范围、参数、可选 ONNX 基准与平台实测见[独立运行说明](repro/README.md)。本入口覆盖核心步态和 14 类全向指令。其他技能、起身及手柄压力测试见研究报告，不在这个入口中。

## 许可与复核范围

原创内容使用 [MIT + NO CLAUDE（MITNC-1.0）](LICENSE)。此许可排除特定使用主体，按源码可见项目说明。机器人几何和第三方代码分别保留原许可，详见 [NOTICE](NOTICE) 和[资产来源](docs/references.md)。完整历史包含归档和少量回放样本。全部额外原始轨迹留在本地。查看首夜提交与标签时请使用完整 Git 历史。

## 研究状态

**首夜正式验收已结束。纯代码短程直行通过，整套替换未通过。** 本轮覆盖全向 walk、跌倒保护与四向起身，以及另外八项动作。优先解决跌倒、起停与跨机器泛化。保留原版，冻结包未获真机准入。

[现行挑战任务书](CHALLENGE.current.md) · [现行验收标准与判定](docs/acceptance.current.md) · [主线进度](night01/PROGRESS.md) · [揭盲后独立研究](night01/RESCUE.md)

## 首夜交付

[正式验收报告](night01/REPORT.md) · [V2 独立复算](night01/V2_COMPARISON.md) · [离线交互页](night01/REVIEW.html) · [复现与运行](night01/REPRODUCE.md)

- 正式实验分支 `experiment/night01`，唯一主候选 `night01_main`，冻结标签 `night01/frozen`（`04378a3`），成绩归档 `fd575d4`。[控制器](night01/release/night01_main/controller.c) 和 [常量](night01/release/night01_main/constants.bin) 运行时不依赖神经网络，部分反馈系数通过离线参考原版动作辨识。
- 3,072 条短测全部通过。两档 10 m 正式横偏上限 50 cm，分别通过 848/1,024 和 891/1,024。进阶上限 30 cm，分别通过 597 和 646 条。七项核心任务共 9 次跌倒，原版两种配置均无跌倒。按原标准保留失败，V2 为同一批数据的事后敏感性分析。
- `research/night01-rescue` 从 `04668bd` 分出，用新开发个体复核高延迟收步和起步反馈。[研究版 8](night01/RESCUE.md) 独立留出已完成，192 台 × 39 项 × 4 种控制配置共 29,952 条。常规 50 次起停新增 2 次跌倒，连续手柄合计多 4 次。**不采纳 8 号**，仅合入研究记录与复现材料。正式验收、研究与交付共用 2026-12-31 22:22:26 至 2027-01-01 10:22:26（UTC+8）的 12 小时离线预算。
- [里程碑](night01/MILESTONES.md) · [实验登记](night01/EXPERIMENT_REGISTRY.csv) · [优化与失败记录](night01/OPTIMIZATION_LOG.md) · [控制器谱系](night01/CONTROLLER_EVOLUTION.md)

## 从这里开始

1. [现行挑战任务书](CHALLENGE.current.md) 列出优先级、九项动作、起身与历次授权变更。
2. [现行验收标准](docs/acceptance.current.md) 汇总正式 V1、10 m 双门槛与 V2 的区别。两档全程最大绝对横偏均为 **50 cm 正式、30 cm 进阶**。
3. [开放研究路线](docs/plan.md) 汇总可组合的算法、在线适应与能力边界探索。
4. [首夜执行与资源](docs/night-01.md) 区分原计划、实际仿真覆盖和揭盲后研究。
5. [Sim2Real 证据](docs/sim2real.md) 区分历史现场观察、冻结包仿真与尚缺的实机证据。
6. [参考项目](docs/references.md) 记录参考仓库、模型来源与对照链路。

> [开跑前任务书](CHALLENGE.md) 和 [原验收条文](docs/acceptance.md) 是 [冻结清单](night01/FROZEN.json) 校验的输入，保留当时的措辞。启动状态、动作范围与长测横偏请以上方现行版为准。

## 首夜结论

- **耐久四项均未通过。** 600 秒站立通过 819/1,024，50 次连续起停通过 304/1,024。两档短测停距 P95 较导出基线下降 15.37% 和 15.15%，均未达到 20% 的超越目标。
- **能力仍有缺口。** 全向 14 项中 8 项达标，四向已倒地恢复确认 3,048/3,072。crouch 和 idle_chest 达到自定动作门槛，缺同契约原版对照。其他动作见[逐项判定](night01/REPORT.md)。
- **实机证据不足。** 现场静止片段来自另一个早期版本。冻结包缺独立实测留出、目标板时序和独立停机证据，详见[迁移诊断](night01/TRANSFER.md)。

## 既有探索的边界

以下数据来自首夜开跑前的 M0 离线探索，仅用于提出问题。**实机预测能力尚未验证**。正式成绩与基线以首夜报告为准。

- 同一 ONNX 有不同的倍率与滤波记录。标称条件下 0.20 m/s 指令持续 4 秒，四种设置的前进量约 0.26–0.44 m。优先核实真实运行链。
- 在导出配置下，16 个开发场景中 0.12 m/s 有 9 次达到初步起步判据（前移 30 mm 且至少两次支撑切换）。0.20 m/s 全部达到，但横漂绝对值中位数约 165 mm。必须分开评价起步、方向和停止。
- 64 个随机工况 ONNX 回合中有 31 个出现髋侧摆目标超出包内标定区间，最大约 0.057 rad。记录的是仿真目标，不能据此推断实际关节越界。板端限幅、动作缩放及当前标定需要独立核实。

本地探索记录为 `runs/sweep-002` 与 `runs/dev-002`，生成版本 `9f94eb7`，逐回合表见[回溯归档清单](night01/checkpoints/retro02/manifest.json)。这些开发回合未计入首夜盲测。
