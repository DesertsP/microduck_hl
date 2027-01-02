# 首轮实验验收标准与判定（合并修订版）

[首轮任务书](../CHALLENGE.current.md) · [V1 正式报告](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPORT.md) · [逐项原始统计](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/evidence/official01_walk.md) · [V2 独立复算](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/V2_COMPARISON.md)

**正式 V1 采用两档 10 m 全程最大绝对横偏 ≤0.50 m，≤0.30 m 同时作为进阶目标。** [修订 01](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REVISION-01.md)仅替换[原验收条文](acceptance.md)第 4 节中的这一项。短测横漂、距离、时限、航向、收步、成功率与所有硬失败判定不变。其余条款沿用原文，接触与扰动按[开跑登记](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PROTOCOL.md)，样本量、分组和动作入口按[最终抽样](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/FINAL_PROTOCOL.md)。下表汇总实际执行和结果，未新增放行条件。

本页只判定首轮仿真成绩。独立研发的 0 NN、0 RL 目标及无原版新动作的验收见[项目原则](PRINCIPLES.md)。教师输出在首轮扮演的角色见[策略来源](POLICY_PROVENANCE.md)。真机试验须单独记录。

## 1. 对齐与计分

- 唯一主候选为 [night01_main](../policies/night01_main/manifest.json)。一次揭盲的 `official01` 共 95 组、37,376 个场景、含对照 89,600 条策略评测。每个核心任务每策略 1,024 条，常规、左右不对称、载荷与供电、地面与延迟各 256 条。
- walk 主对照为 velstand 导出，动作倍率、头滤波、腿滤波依次为 1 / 1 / 1。执行链模拟同一模型的 1 / 0.5 / 0.7。历史 0.7 倍率两种假设和固定姿态负对照仅在短测另列。每组同机器、初态、地面、指令生成和外部扰动。50 Hz 闭环，每帧 4 个 5 ms 物理步。每回合重置历史，实际接触、压降与姿态随各自闭环演化。
- 主速度和各项耐久**逐项 ≥99%、每族 ≥98%、零硬失败**。提前终止仍计入分母。跌倒、非预期支撑、限位请求超差、保护接管、控制或数值故障、滑行冒充行走等均计硬失败。目标按标定与 XML 交集保护，超出容差的请求即使被裁剪仍失败。保护后的动作效果另报。
- 有效换脚须确认单支撑和真实离地，首次支撑不算交替。连续承重段足底切向路径 >50 mm 或未真实起脚却前进 ≥30 mm 会触发防滑判定。姿态真值和接触只供评测。停距取停令后 2 秒相对停令时的最大水平偏移，须 ≤50 mm。末 0.5 秒双脚各 ≥0.2 N，基座相对此段起点最大水平偏移 ≤10 mm。

## 2. 核心任务

| 任务 | 单回合要求 | 冻结包 V1 严格通过数 |
|---|---|---|
| 0.16、0.20 m/s 短测，另列 0.12 | 静止 1 s、指令 4 s、归零 2 s。1.5 s 内前进 ≥30 mm，至少 4 次有效交替，前进量 ≥指令积分的 40%，末端绝对横漂 ≤12 cm、绝对航向变化 ≤20°，收步达标 | 三档各 1,024/1,024。40% 仅为行走底线，不能推断稳态速度 |
| 600 s 受扰站立 | 不重置。第 5 s 起每 10 s 施加一次 0.09 N·s 水平冲量，八方向共 60 次。撤力后 1.5 s 内回到 ≤4° 并维持 1 s，峰值 ≤12°，离起点最大水平位移 ≤50 mm | 819/1,024。未跌倒，203 条承重滑移超限，其他失败可重叠 |
| 跨地面 10 m | 0.16、0.20 m/s 分开。120 s 内沿初始前向到达 10 m，3 m、7 m 处地面变化，至少 40 次有效交替。全程最大绝对横偏 ≤50 cm，展开航向绝对偏差 P95 ≤10°。各自到达后停令并验收收步 | 按速度顺序各以 1,024 为分母，正式 848、891，进阶 597、646。各跌 2 次 |
| 50 次随机起停 | 一回合不重置，两档随机，行走 2–6 s、停留 2–4 s。每段起步达标、至少一次有效换脚，逐次收步达标。50 次停距的回合内 P95 ≤30 mm | 304/1,024，最弱族 17/256，跌倒 5 次 |

七项核心任务代码共 [9 次跌倒](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/FAILURES.md)，两种 velstand 均零跌倒。任务通过仍须满足完整效果与合规条件。两档主速度短测停距 P95 较导出下降 15.37% 和 15.15%，均低于预定 20%。四项耐久未过，不能宣称达到或超越原版。配对四格、单侧下界、分层重采样和超越判据完整沿用原文第 5 节。

### 达到原版和超越原版的门槛

以下是[原验收条文第 5 节](acceptance.md)的读法。主任务全部通过是前提。每个主速度分别比较代码与导出配置，同一虚拟机器组成一对。提前失败的回合不能从成功率中删除。

| 要证明什么 | 两档均须达到的门槛 | 首轮观察，按 0.16、0.20 m/s 排列 |
|---|---|---|
| 短测成功率不劣 | 候选减原版的配对成功率差，单侧 95% 下界 ≥ −1 个百分点 | +86.00、+94.81 个百分点 |
| 前进量不缩水 | 双方共同完成全程的配对中，前进距离中位数之比 ≥95% | 1.239、1.082。各 1,024 对都跑满 350 帧 |
| 控制尾部风险 | 横漂绝对值、航向绝对值、停距与峰值倾角的 P95 分别不高于原版加 20 mm、3°、10 mm、2° | 前三项下降，峰值倾角增加 1.12°、1.14° |
| 停步精度超越 | 已达到原版，且停距 P95 下降 ≥20%，配对重采样 95% 区间上界均 <0 | 区间上界 −4.94、−4.72 mm，降幅均不足 20% |

双方共同完成全程与双方严格成功的分母不同。原始配对四格、分族重采样、不可估计时的处理和详细分位数见[正式报告](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPORT.md)。短测的局部优势不能抵消耐久未过和跌倒，也不能推断全向指令已覆盖。

## 3. 扩展任务单列

| 任务与判据 | 样本和判定边界 |
|---|---|
| [全向 walk](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/P0.md) | 14 项各 768 台，逐段查机身坐标指令分量的同向积分比例 40%–180%、未指令轴漂移、支撑交替、末次收步与硬失败。8 项达标，不能从直行推断全部方向可用 |
| [四向恢复及保护](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/P0.md) | 已倒地和抬高释放各方向各 768 条，另测推倒、阻塞和异常反馈。10 s 内完成恢复，末 1 s 姿态、承重及漂移均须合格。已倒地确认 3,048/3,072。缺专用起身 ONNX，walk 不充当等效对照 |
| [八项技能与独立坐姿入口](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/NINE.md) | 每项常规 768 条、压力 256 条，分开列。按动作检查幅度、支撑、冲击、返回稳定状态与限位。主动接地按专用规则。触达不证明抓取，踢球还要检查出球与恢复，跳跃和前翻要验证实际离地和翻转 |
| [交接专项](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/HANDOFF.md) | 共同 hold 前导与收尾、模拟原版 velstand 进出技能分开。sitstand 共同条件为 2+2 s，原链路另查 2+1 s 与目标滤波。缺同契约模型时只报工程效果，不能把跨模式模型当作等效原版 |

### 逐动作效果门槛

以下数值用于解释首轮工程评测。完整约束以 [P0 约定](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/P0.md)、[技能登记](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/NINE.md)及[最终抽样](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/FINAL_PROTOCOL.md)为准。全向与各技能逐项争取 ≥99%、最弱族 ≥98%、零硬失败。动作有实际效果后，还需满足限位、支撑和恢复条件。

| 动作 | 必须观测到的结果 |
|---|---|
| 四向倒地恢复 | 10 s 内完成。末 1 s 倾角持续 <8°，双足各 ≥0.2 N，非足支撑 <0.2 N，水平漂移 <15 mm。缺净空、许可或有效反馈时禁止动作。成功起身不能撤销原任务跌倒 |
| `sitstand` | 先坐后起。坐段末半秒相对站立降低 ≥35 mm、倾角 <35°，另列承重帧数。另测从已承重坐姿起立 |
| `crouch`、`idle_chest` | 下蹲持续至少半秒降低 ≥25 mm 后回升，无非足承重。胸部俯仰幅度 ≥6°，按向上穿过均值计至少两次，两脚持续承重 |
| `ground_pick` | 喙前端在同一帧高度 ≤45 mm，且相对基座前伸 ≥55 mm。没有夹持、提起、携带的验收证据 |
| `kick_left`、`kick_right` | 指定脚在动作开始后、球达峰速前或同帧触球，球水平峰速 ≥0.30 m/s，方向在正前方 ±30° 内，前进 ≥0.12 m，踢后恢复。左右分列 |
| `hop_stable` | 连续 ≥2 个控制帧无地面接触（按 40 ms 计），腾空期间双脚同时离地 ≥5 mm，基座上升 ≥10 mm，并落稳 |
| `roulade` | 俯仰方向完整前翻 ≥330°，最大倾角 >150°，角速度积分 ≥290°，并重新站稳 |

依照[技能评分实现](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/skills.py)及[附加观测](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/extra_panels.py)，坐立与下蹲还要求最后 20 帧的平均高度与初始站高相差 ≤12 mm。坐段的实际承重帧数属于额外观测，不能当成新增评分门槛。八项技能共同收尾要求末 0.5 s 倾角 <8°、双足各 ≥0.2 N、非足支撑 <0.2 N、该段漂移 ≤15 mm。主动接地或翻转过程使用动作专用判据。逐项分母、效果、冲击与失败可查[动作统计](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/evidence/official01_actions.md)。没有同契约的原版时按绝对门槛判定，不声称与原版等效或更优。

## 4. 哪些结果不能计入 V1

- **V2 事后敏感性分析。** 对同一批记录分列稳定性、运动能力、运动质量与硬件合规，90% / 95% / 99% 表示达成层级。请求越界单列，物理限幅和安全事件保留。站立改查两足起终点净移的较大值 ≤50 mm，累计滑移另报。起停每次仍 ≤50 mm，回合内 P95 ≤40 mm 常规、≤30 mm 进阶。代码长站、起停分别为 1,015 和 1,003 条通过，各 1,024 条。10 m 和 9 次跌倒不变。V2 不用于上机准入。
- **压力与工程验证。** [固定配重](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/MASS.md)、[驱动与电热](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/DRIVE.md)、[相位](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PHASE.md)、[迁移](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/TRANSFER.md)和[揭盲后独立开发留出](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/RESCUE.md)均保留各自分母，不能改变正式选版或追加盲测样本。
- **现场与部署。** 控制器纯代码、完整 robotd 依赖、目标板 50 Hz 全循环时序及真实留出预测分别核验。原文第 2、6 节继续有效。早期实机观察限对应版本，冻结版只能给出[离线证据](sim2real.md)。

## 5. 揭盲后留出结论

[研究版 8](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/RESCUE.md) 在 729000–729191 共 192 台上完成 39 项，冻结包、8 号、velstand 导出、执行各 7,488 条。下列数值为通过数 / 跌倒数，手柄合并普通与复合两种 120 秒序列。各行在同一批虚拟个体上重复测量。

| 任务 | 每配置条数 | 冻结包 | 8 号 | 导出 | 执行 |
|---|---:|---:|---:|---:|---:|
| 常规 50 次起停 |192|52 / 0|51 / 2|0 / 0|0 / 0|
| 执行 30 ms 加 IMU 20 ms 的 50 次起停 |192|0 / 5|0 / 4|0 / 0|0 / 0|
| 连续手柄 |384|243 / 40|232 / 44|0 / 0|0 / 1|
| 全向 |2,688|2,659 / 2|2,657 / 3|286 / 0|1,005 / 0|

两版代码 10 m 成绩相同，0.16 和 0.20 m/s 各 192 条，正式 50 cm 各过 163、167，进阶 30 cm 各过 116、119。两种原版均零过，四配置在这些长测均无跌倒。8 号低档 0.16 m/s 短测另有一次停距达 66.2 mm。**淘汰研究版 8**。没有用留出结果再选版或做真机推断，未在该版重测整套技能及起身。见[分组数值](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/evidence/rescue.csv)。
