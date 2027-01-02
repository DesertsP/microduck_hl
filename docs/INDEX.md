# Microduck-HL 文档索引

[中文首页](../README.md) · [English overview](../README.en.md) · [项目架构指南](ARCHITECTURE.md) · [复现指南 / Reproduction](REPRODUCE.md)

## 从目标出发

| 我想做什么 | 从哪里开始 |
|---|---|
| 了解代码分层架构、C11 监管头文件与验证命令 | [项目架构指南](ARCHITECTURE.md) · [基准真值清单](../benchmarks/README.md) · [研究归档总览](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/README.md) |
| 在 MuJoCo 中跑一步、看动作或导出视频 | [仿真入口](../sim/README.md) · [动作回放与渲染](../sim/ACTIONS.md) |
| 读控制算法与参数 | [控制策略与监管层](../policies/README.md) · [开发版控制原理](night01/controller_walkthrough.md) · [策略来源](POLICY_PROVENANCE.md) |
| 了解 AI 如何改进策略 | [项目原则](PRINCIPLES.md) · [LLM 使用记录](night01/LLM_USAGE.md) · [优化日志](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/OPTIMIZATION_LOG.md) · [版本谱系](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/CONTROLLER_EVOLUTION.md) |
| 检查真机证据及适配范围 | [运行时与离线构建](../real/README.md) · [q08 试走](../real/q09/Q08.md) · [q09 主机测试](../real/q09/Q09.md) · [Fusion m01–m03 部署与起身阻尼](../real/fusion/PROGRESS.md) · [后续现场反馈](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/terrain/FIELD.md) |
| 复算首页表格 | 在仓库根目录运行 `python docs/check_readme.py`，从[归档记录逐项计数](check_readme.py) |
| 查看全程任务、复跌及坐立结果 | [交互对照](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/dashboard.html) · [同步回放](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/replay.html) · [盲测结论](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REPORT.md) · [核验与导出](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/README.md) |
| 回看早期受推、起身和停止测试 | [离线看板](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/advance/dashboard.html) · [24 秒同步回放](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/advance/journey.html) · [使用入口](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/advance/README.md) · [归档复核](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/advance/REPRODUCE.md) |
| 研究仿真与实机差异 | [迁移假设](sim2real.md) · [分件与驱动测试](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/TRANSFER.md) · [软地面模型](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/terrain/CONTACT.md) · [坐起现场重建](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/sit/TIGHT.md) |

## 版本与证据范围

| 名称 | 含义 | 适用范围 |
|---|---|---|
| `night01_main` / V1 | [首轮正式评测](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPORT.md) | 12 小时挑战冻结策略，也是首页仿真默认版本 |
| [首轮 V2 复算](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/V2_COMPARISON.md) | 对同一批结果重算综合评分，站立含位置要求，起停含停距要求 | 不增加样本，不改变 V1 结论 |
| [v2/](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/v2/README.md) | 后续三小时稳定性挑战 | 独立研发，包含 G37 等步行候选 |
| [sit/](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/sit/README.md) 的 V2–V6 | 坐姿站起控制器的迭代编号 | 仅在各自配对组内比较，区别于倒地起身 |
| [起身与行走联合优化](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/README.md) | 将受推、坐立、跌倒保护、起身与续行一起优化 | 仅离线评测，区分自然首跌和同倒姿接管。保留独立的[验收口径](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/ACCEPTANCE.md)与[奖励映射](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REWARDS.md) |
| q08、q09 等 | 真机服务及适配版本 | 每次现场记录仅说明当次配置，无法据此判断设备现状 |

**English guide.** Run `python docs/check_readme.py` at the repository root to recount the comparison table. The default demo uses the first frozen controller. The V2 comparison re-scores that same experiment. The `v2/` directory covers a later walking study, while `sit/` has its own version sequence for sit-to-stand. Hardware observations and simulation results have separate scopes.

## 按动作追踪后续研究

| 方向 | 早期探索 | 后续验证 |
|---|---|---|
| 行走、地面与收步 | [首轮跌倒分析](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/FAILURES.md) · [揭盲后研究](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/RESCUE.md) · [地面适应](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/terrain/README.md) | [三小时报告](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/v2/REPORT.md) · [G37 盲测](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/v2/g37/BLIND.md) · [交互对照](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/v2/dashboard/index.html) |
| 全程联合控制 | [双教师与连续反馈](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/README.md) · [研究记录](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/RECORD.md) | [逐项结果](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/results.json) · [同起点与全程计时](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REPORT.md) · [纯 C 复跑](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/static_recheck.json) |
| 抗扰动与自主恢复 | [前期三方试验](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/impulse/README.md) · [步态分叉](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/advance/PHASE.md) | [九档首跌](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/advance/REPORT.md) · [起身、续行与复跌](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/advance/LONG.md) · [轻推扩样及后退](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/advance/CHECKS.md) |
| 后退 | [B01 轻拨](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/reverse/README.md) · [RR01 独立研究](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/rr/README.md) | [G37 + RR01 联合验收](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/v2/g37/README.md) · [逐例对比](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/v2/g37/original/comparison.csv) |
| 坐姿站起 | [R01 承重转移](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/rise/README.md) · [轨迹蒸馏](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/sit/TRANSFER.md) | [V5](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/sit/V5.md) · [V6](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/sit/V6.md) · [批次与决策](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/sit/PROGRESS.md) |
| 离地与落稳 | [动作评测](../sim/ACTIONS.md) | [前跳距离专项](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/hop/README.md) |
| 单脚平衡 | [Flamingo V1–V3](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/flamingo/README.md) | [配对结果和髋部余量](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/flamingo/REPORT.md) · [开发记录](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/flamingo/PROGRESS.md) |

## 首轮档案

- **计划与评分**　[首轮任务书](../CHALLENGE.current.md) · [研究路线](night01/plan.md) · [12 小时安排](night01/schedule.md) · [最终验收口径](acceptance.current.md)
- **冻结输入**　[开跑前任务书](../CHALLENGE.md) · [原验收条文](acceptance.md) · [冻结清单](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/FROZEN.json)。这些文件保留冻结时的措辞。
- **执行证据**　[前期探索](references.md#m0-开发记录) · [进度](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PROGRESS.md) · [里程碑](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/MILESTONES.md) · [批次登记](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/EXPERIMENT_REGISTRY.csv) · [离线交互页](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REVIEW.html)
- **复核**　[首轮归档说明](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPRODUCE.md) · [策略来源与限制](POLICY_PROVENANCE.md) · [第三方资料](references.md)
