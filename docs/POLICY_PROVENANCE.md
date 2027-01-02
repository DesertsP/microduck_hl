# 首轮冻结策略的来源与成绩

[首页](../README.md) · [独立研发目标](PRINCIPLES.md) · [装配清单](../policies/night01_main/manifest.json) · [正式报告](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPORT.md) · [原模型身份与资产](references.md)

**首轮交付的 C 控制器可以独立运行，部分反馈系数来自神经网络的示范。** 运行时依赖、参数的来历和用来比较成绩的基准是三个不同的问题。比如踢球有专用的原版模型，但冻结版踢完后用于稳住身体的一部分反馈来自行走模型。反过来，没有同名模型也无法证明整条调用链都独立。

以下只追溯 `assembly17 → night01_main`。候选提交 `331cdb0`，冻结标签 `night01/frozen`（`04378a3`），正式归档 `fd575d4`。表中每项都来自同一套[源码](../policies/night01_main/controller.c)和[常量](../policies/night01_main/constants.bin)。没有把开发版、压力测试或事后研究的高分并入。

## 逐项追溯

“教师”指给出示范动作或拟合目标的神经网络。“自研主动作”只说明表内可追溯的主体算法，不保证公共模块、历史选版和全部开发工具都与原版隔离。技能列给出共同静止前后段的**常规严格通过数**，分母各 768。原版评分、压力组及完整交接另见[逐技能对照](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/evidence/official01_actions.md)与[交接协议](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/HANDOFF.md)。

| 动作与冻结参数 | 主动作与共享反馈的来源 | 同条件原版 | 首轮验收结果 |
|---|---|---|---|
| `walk` · `11-1:3+4`，制动 30 | **教师参与**。直行、全向和收步含 velstand 输出拟合的局部反馈，另加方向修正、姿态预测和启停逻辑 | velstand 导出和执行两档 | 短测 3,072/3,072，四项耐久未过，全向 8/14 项达标 |
| 零指令站立 · `quiet03_75` | [静态姿态、惯性反馈与死区](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/hold.h)经[仿真搜索](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/still_tail.py)调整。归零过渡仍与行走共用控制器 | 同一 velstand 零指令 | 600 秒受扰 819/1,024。属于 walk，不另计一个技能 |
| 跌倒保护与四向起身 · `land06_54` 等 | [联锁状态机](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/guardian.h)、[翻身搜索](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/roll_search.py)、[起身搜索](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/rise_search.py)与[落地反馈](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/balance_rise.py)。参考姿态取自自身成功仿真 | 无可核实的专用原版 | 已倒地 3,048/3,072。净空撤销时点 252/256，仍依赖外部许可 |
| `sitstand` · `step0_3_1` | **教师参与**。[坐姿调整](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/seating.py)沿用 `load0-2`，对应 sitstand 拟合表 `m0`，再调整起身过渡 | sitstand | 758/768。另从承重坐姿进入同一技能为 749/768，均未过 |
| `crouch` · `low02_37` | 自研主动作。[逆运动学](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/kinematics.py)求足姿、高度与质心，再[搜索姿态反馈](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/pose_refine.py) | 无，RollerCrouch 使用轮足 | 768/768，自定下蹲与回升门槛通过 |
| `idle_chest` · `idle02_37` | 自研主动作。复用姿态求解与反馈，检查摆幅、周期和承重 | 无 | 768/768，自定胸部运动门槛通过 |
| `ground_pick` · `beak02_64` | 自研主动作。[喙端几何与俯仰反馈](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/reach.py)。开发中也试过教师表，冻结版选择 beak 分支 | ground_pick | 760/768，未过。仅测触达，未测抓取、持物或带走 |
| `kick_left` · `warmkick01_68` | [落脚与摆腿](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/place.py)配合**教师参与的收尾**，使用 velstand 的平衡反馈 | kick_left | 751/768，未过。球速中位数 0.595 m/s，原版 1.306 m/s |
| `kick_right` · `warmkick01_68` | 共用[镜像踢球与平衡反馈](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/ball_follow.py)，同样有**间接教师依赖** | kick_right | 754/768，未过。球速中位数 0.597 m/s，原版 1.350 m/s |
| `hop_stable` · `jump06_109` | 自研主动作。[起跳与收腿](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/takeoff.py)配合[增益搜索](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/jump_gain.py) | 无 | 410/768，未过。551 次满足离地要求，落稳仍是难点 |
| `roulade` · `somer01_51` | **教师参与**。[翻滚修正](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/tumble.py)从 roulade 的 `m1` 表出发，增加倒置后姿态反馈 | roulade | 312/768，未过。523 次完成翻转，仍须恢复站稳 |

九项动作按 walk 加八项技能计算。独立坐姿入口、四向起身和 HOME 分开判定。原版名称及文件摘要见[本地核验清单](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/evidence/skills.json)。跨模式原版与缺失基线都不能按零分参与比较。

## 如何从文件复查

1. **查装配。** [生成器](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/frozen.py)的 `assemble` 按清单合并行走、恢复和八个技能槽。[统一入口](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/unified.py)连接直行、转向与起身。冻结包读取 61 维接口，以 50 Hz 输出 14 轴目标，另接收健康、许可等标志。`duck_step` 处理行走与恢复，`duck_action` 处理技能。
2. **查行走反馈。** [原版动作与扰动采样](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/omni_data.py)进入[全向辨识](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/omni_fit.py)，再用[局部正则化最小二乘](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/fit2.py)拟合工作点附近的映射。停止反馈还用到[延迟观测采样](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/rescue_data.py)和[增益辨识](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/rescue_fit.py)。运行时用传感器与历史选择和计算反馈，没有直接复制网络权重。开发阶段使用过 GPU，CPU 即可运行的结论限[独立仿真](../sim/README.md)。
3. **查坐立和翻滚。** [技能辨识](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/skill_identify.py)向相应模型查询原始和扰动观测的动作，再由[技能表](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/skill_table.py)加载。沿[参数选择](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/extra_panels.py)追查 `load0-2` 和 `tumble.base(1)`。在冻结常量中，两项技能槽内相对索引 `p[20]` 分别为 1 和 3，触达槽为 0。保留实验分支的源码不能单独证明该分支已启用。
4. **查两侧踢球。** [踢球入口](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/warm_strike.py)沿用 `ball01_84`，再沿 `place01_80:8:4` 进入[收尾拼接](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/catch.py)。`rescue_tune.extra` 读取[平衡反馈表](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/rescue_tune.py)。两侧槽内 `p[29] = 0`、`p[30] > 0`、`p[31] = 134`，对应冻结源码 `skill_tick` 的后段混合分支。[延长退出逻辑](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/kick_exit.py)也在装配中启用。这个证据指向共享的行走反馈，无法据此推断整段踢腿来自专用踢球网络。

## 复现到哪一步

- [独立包校验](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPRODUCE.md)可确认源码、常量和冻结输入的身份。[独立仿真](../sim/README.md)可从物理初态重新计算步态轨迹。两者都不能单独证明参数从零生成时未用过教师。
- [实验登记表](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/EXPERIMENT_REGISTRY.csv)保留 222 个批次，其中 113 个缺确切启动提交。历史中有本地留存、仅摘要和可解压归档三种证据。独立包未分发原版模型，也未收录全部中间拟合数据。不能承诺只凭 Git 就能重新生成每一项历史增益。
- 若按[最终目标](PRINCIPLES.md)重新研发，需从允许的输入重建教师相关模块，逐一核查共享入口、控制参数与交接逻辑。原版只在冻结后的独立回合参加比较。对照存在与否不影响动作自身的物理验收。
