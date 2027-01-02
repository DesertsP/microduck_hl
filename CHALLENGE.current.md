# Microduck HD1910 · 首轮实验任务书（含修订）

[项目首页](README.md) · [验收口径](docs/acceptance.current.md) · [进度](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PROGRESS.md) · [正式报告](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPORT.md) · [揭盲后研究](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/RESCUE.md)

**目标是用独立运行的纯代码策略覆盖原版能力，争取在跨机器稳定性和任务效果上超越 RL。** 取舍时优先考虑将来首次受保护真机试验能否成功。先看跌倒、越界、突变、控制时序和其他硬失败，再看最弱工况、泛化与可靠起停，最后比较精度、速度和效率。

正式盲测已经结束。冻结包通过短程直行，未通过四项耐久挑战和完整替换要求。本页合并[开跑前原件](CHALLENGE.md)与其后授权，保留原件供[完整性校验](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/FROZEN.json)。本页不触发新实验、续时或部署。

本页中的“纯代码”按首轮约定指**运行时**，允许研发阶段离线查询原版。哪些参数用过教师，见[逐动作来源](docs/POLICY_PROVENANCE.md)。项目[最终目标](docs/PRINCIPLES.md)另要求策略研发独立于神经网络和强化学习。

## 首轮范围

| 优先级 | 动作 | 必须回答的问题 |
|---|---|---|
| P0 | `walk` | 在机身坐标跟踪前后、横向与偏航角速度。验证静止、抗扰、低速起步、双向原地转、弧线、混合、反向、连续手柄与不同支撑相位下收步。保留直行回归 |
| P0 | 跌倒检测、保护与四向自主起身 | 分开验证前、后、左、右倒地。净空未确认、反馈不新鲜、读写失败或缺许可时保护退出。记录重试限制与恢复后的稳定性 |
| P1 | `sitstand`、`crouch`、`idle_chest`、`ground_pick` | 分开测坐稳与承重起立、下蹲深度、胸部运动幅度、触达与真实抓取，检查交接和恢复 |
| P2 | `kick_left`、`kick_right` | 左右脚分别检验触球、球速、方向、距离、冲击与踢后平衡 |
| P3 | `hop_stable`、`roulade` | 核实双脚真实离地与落地，翻滚须有完整翻转与恢复 |

九项按 walk 加八个技能计。四向起身属于独立的 P0 恢复评测。HOME、从坐姿进入起立的 `from_seated` 和倒地恢复分别记录。即使成功起身，原任务的跌倒仍计失败。独立 `stand`、`roller_stand`、`handstand` 不在替换范围，walk 仍须完成 600 秒受扰站立。力度可调的踢球、不同深度下蹲、连续跳或组合动作只作附加探索，不挤占 P0 和终验。

## 哪些决定发生了变化

各时间均为 UTC+8。实验从 2026-12-31 22:22:26 至 2027-01-01 10:22:26，包含初始化、研发、故障恢复、终验与交付。

| 时间与依据 | 早期约定 | 本轮生效的决定 |
|---|---|---|
| 12-31 22:22 [开跑登记](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PROTOCOL.md) | 等待明确开跑 | 时钟和评测输入已登记。原件的“尚未开跑”只描述规划时点 |
| 23:16 [修订 01](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REVISION-01.md) | 两档 10 m 最大横偏 ≤30 cm | 两档全程最大绝对横偏均为 **≤50 cm 正式、≤30 cm 进阶**。只改这一项，两套原版与代码同口径 |
| 23:22 [优先级](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PRIORITIES.md) | 多目标并行探索 | 先处置硬失败和最弱工况，稳定起停与迁移优先。投入比例随风险和实测收益调整 |
| 01-01 00:38 [P0 扩展](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/P0.md) | 直行主导，方向与恢复可选 | 全向与恢复并列 P0。停止新开只优化前行、横偏或航向的搜索，保留原评分与直行回归 |
| 02:02 [九项动作](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/NINE.md) | 其余原版技能暂缓替换 | 增加 P1–P3，按动作核实对应模型与契约。保留所有原版文件和独立回退能力 |
| 07:03 [冻结](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/FROZEN.json)与[揭盲](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/DISCLOSED.json) | 可并行保留专项版本 | 唯一正式包为 `assembly17 → night01_main`，标签 `night01/frozen`，提交 `04378a3`。禁止拼接各专项最佳成绩 |
| 揭盲后 [V2 复算](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/V2_COMPARISON.md) | V1 按严格门槛判定 | 另用同一批数据分析规则敏感性，保留 V1、所有失败和物理限幅 |
| 09:44 [独立研究](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/RESCUE.md) | 正式选版已封闭 | 从 `04668bd` 分出 `research/night01-rescue`，用新开发个体研究起步、延迟与动态收步。原截止和正式身份不变 |
| 09:56 [研究选版](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/review/rescue_choice.json) | 研究组有多套反馈变体 | 固定 8 号方案（`7ad3f2b`）参与独立开发留出，同场对比冻结包与两种 velstand。开发筛选和留出成绩分列 |
| 10:10 [研究结论](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/RESCUE.md) | 8 号已先行固定 | 192 台新个体各 39 项，四配置配对共 29,952 条。冻结包、8 号、导出、执行分别跌倒 52、57、0、1 次。原版多项未完成指令。8 号常规起停与连续手柄退化，淘汰。正式包仍为 night01_main |

## 首轮研发权限与证据边界

- **首轮允许的方法。** 当时可以从物理推导、离线轨迹、程序搜索、参数辨识或有界自适应出发。首轮允许用 ONNX 离线查询和分析动作，披露样本来源、辅助学习与拟合方法。按有效吞吐调度本机资源，无逐阶段配额或仿真回合上限。见[研究路线](docs/night01/plan.md)与[执行记录](docs/night01/schedule.md)。
- **运行时纯代码。** 初始化、估计、控制、切换、恢复和异常退出均不能调用网络模型或教师，也不得转写网络权重。输入限机载可获得的因果信号，排除真值、未来命令、种子及真实注入延迟。原版保留用于独立对照和回退。受测模块的结论不能外推到仍可能加载其他技能的完整 robotd。
- **只做离线研发。** 不连接、改写、部署或驱动机器人，不要求补采或反复试机。原始模型、标定和现场记录只读。早期另行授权的现场片段仅支持对应版本。冻结包缺[迁移与首试证据](docs/sim2real.md)，试验须另行授权。
- **独立验证。** 同一虚拟机器、初值、地面、命令和扰动配对，分列常规、压力、盲测及现场证据。九个正式跌倒只作事后诊断。研究分支的拟合、选优与独立开发留出使用新个体，不能重选主候选或追加正式样本。

## 交付与追溯

从[构建与复现](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPRODUCE.md)核对源码、参数、资产及检查方法。从[里程碑](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/MILESTONES.md)、[批次登记](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/EXPERIMENT_REGISTRY.csv)、[优化日志](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/OPTIMIZATION_LOG.md)和[控制器谱系](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/CONTROLLER_EVOLUTION.md)查分支、取舍与恢复入口。按[正式报告](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPORT.md)和[失败索引](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/FAILURES.md)逐项报告样本量、最弱族、尾部风险、动作实效及证据缺口。仅有摘要或哈希的记录须区别于可完整回放的轨迹。
