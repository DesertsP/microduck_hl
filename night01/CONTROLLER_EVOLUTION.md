# 控制器谱系与回退

截至 2027-01-01 03:23，所有条目均为研发候选，尚无冻结者。这里按控制功能查父版本。按具体实验和时间追踪请看 [优化日志](OPTIMIZATION_LOG.md)、[批次表](EXPERIMENT_REGISTRY.csv)、[标签](PROGRESS.md)。提交指代码出处或保存节点，除启动回执外均不保证等于运行时 HEAD。动作文件和原版资产始终分开保存。

## 运行时边界

- 输入只来自机载历史与本帧命令。陀螺 0–2，机身重力方向 3–5，14 轴相对位置 6–19，速度 20–33，上次原始请求 34–47，机身指令 48–50。头身扩展信号按既有接口保留。输出为相对 home 的 14 轴目标。姿态反馈、状态机、分区仿射控制律、插值和限幅均在 C 中求值。
- 纯物理分支从零搜索姿态偏置与反馈。另一路用原版离线动作、相同可测观测的扰动查询与仿真开发记录做最小二乘辨识。局部增益表包含传感器缩放、代表工作点、52 到 14 的增益和常数项。没有提取模型内部权重。最近工作点切换可能造成跃变，因此记录单帧最大目标差与限位。禁止运行时调用原模型、传入模拟器状态或按种子切换。
- 仿真器、开发回归与原版对照仍依赖其各自库。完整 robotd 可加载其他神经技能。只有经独立验证的控制路径才可称纯代码。起身必须由调用者每帧提供新鲜完整反馈、时序、校验、写入状态、净空和许可。无净空信息时不能自行判断房间是否安全。

## 控制路径

| 父版本 → 子版本 | 代码和参数位置 | 增量、合并和回退 |
|---|---|---|
| 原版参考 → local → rob → sen | df795da，[fit.py](fit.py)、[fit2.py](fit2.py)、[fit3.py](fit3.py)、[linear.h](linear.h)。runs/teach-40000 下 npz | 先扰动工作点，再改变感知坐标的权重。rob512 长测退化，转用 sen6 和 sen11。这里是离线辨识关系。原版文件保持不变 |
| 独立物理 stand01 → quiet02 → hold01_35 | 6ecc4f7、633a796，[hold.h](hold.h)，各批 history.jsonl | 前 17 个参数为静态偏置、惯性反馈及渐入，17–20 为死区和补偿，21–26 负责安静时收窄动作。quiet01 算式缺陷，禁止回退到它。relief01 额外慢调未胜出。quiet03 仍属待选 |
| sen6/11 + hold01 + nav01 + brake01 → prime | 5059d3a、633a796、339c17c，[rounds.py](rounds.py)、[steady.c](steady.c)、[prime.c](prime.c) | 用膝差、滞后、因果航向补偿和归零后姿态反馈制动。统一入口默认 sen6、预热 28 帧、首段速度系数入口 0.245、制动倍率 0.45、单帧差限幅 0.39。旧直行仍作回归，停止单独优化航向和横偏 |
| 现场旧版 0-0.01-2 → 方向负对照 | [现场核对](P0.md)，nav-2d6225e8c7f5 在同级项目 | 镜像横移与转向回放无响应。仅说明旧版情况。保留侧线程原始部署，本项目没有改动 |
| omni01 1-1 → omni_screen02 → omni02 | 461d953、d000458，[omni.c](omni.c)、[reflect.c](reflect.c)、[direction.c](direction.c) | 三维速度跟踪，左右交换反射，角速度按轴矢量处理。模型编号 0–5 来自 omni01，6–11 取 omni02 的 omd编号减6。参数 2–14 包含限幅、速度倍率与转向补偿，15–25 是侧向、反向、变号与制动参数 |
| back01 → back02_84；前倒和侧倒 → 翻到仰卧 | a7f3f98、db36c7d，[roll.h](roll.h)、[guardian.h](guardian.h) | 放弃 front01/02 的直接起立。默认前倒 rollfront01_75，左倒 rollside01_75，右倒由同一姿态反射。翻身后核对观测姿态，最多一次。旧 11 姿态后倒作为对照 |
| back02_84 → land03/04 → land05 | 7706fe3、570badc、6c4fb8f，[balance_rise.py](balance_rise.py)、[landing.h](landing.h) | land01/02 的 TCC 钳位错误导致零增益也改变目标。保留无效记录，实际继承绕开它们。四或五组姿态插值，末段 40 帧两维姿态参考和受限反馈。land05 从 land03_85 继承并引入电热扰动，land05_44 是当前专项候选 |
| prime + direction + guardian → 初始统一版 | 570badc，[unified.c](unified.c)、[unified.py](unified.py)、[seven.py](seven.py) 的 baseline | 独立初次静止和前行，收到横移、倒车、转向后进入全向控制，状态保留。原始对照 direction.params(10, brake=0)，恢复 back02_84。t=250 等接管分支只在离线反事实中存在 |
| 初始统一版 → 外推 → 受限纠错 → 集成 | 1d6da34、e3d4ab9、0c5b032，[predict.c](predict.c)、[rescue_tune.py](rescue_tune.py)、[combined_tune.py](combined_tune.py) | 转向参数 26–29 为姿态与关节外推时域、风险阈值和常开比例，30–35 为后退重新移重和补步，36–41 为姿态补偿，42–45 定位末段纠错增益、权重、幅度与头颈开关。观测预测仅用本机信号。关节外推最大 0.055 rad，重力分量外推最大 0.05。风险预测 43 ms，传入的预测时间是算法常数 |
| omni02 + rescue01 → allaxis01 | 6c4fb8f，[transient_fit.py](transient_fit.py)、[motion_tune.py](motion_tune.py) | 合并扰动与制动历史，八套增益另存，原版不动。t编号-模式和普通编号-模式须一起看脚本。intA 的 8-1、pad01 的 8_1、correct01 的 8_1_0 名称相似，含义不同。必须按脚本和完整批次定位参数 |

## 附加技能

| 路线 | 参数和入口 | 取舍 |
|---|---|---|
| 基础动作 | fd3302b，[skill.h](skill.h)、[moves.py](moves.py)、[skills.py](skills.py) | 前导一秒，共用保持，按指令进入指定技能，交接两秒。姿态向量在技能自身坐标插值，镜像使用 flip_pose，输出经幅度和增量限制。干预前原版目标另计 |
| 传感器分区 | c951b3d，[episodic.h](episodic.h)、[skill_table.py](skill_table.py)，runs/gains01动作名/m编号.npz | 仅给有对应参考的五个动作做离线辨识。坐与起用不同命令，触达用相位，反馈依赖本帧测量与上一帧请求。坐姿承重版继续对比，踢球与俯身转向其他路线 |
| 下蹲和胸部 | 0c5b032，[kinematics.py](kinematics.py)、[pose_refine.py](pose_refine.py) | 离线求解足底方向、高度和质心，再优化有界反馈。low02、idle02 作为候选。seat02 虽满足规定高度，实质更像深蹲，保留作对照 |
| 俯身 | fa72021，[reach.py](reach.py)，beak02 | 相对目标俯仰做反馈，弯腰同时补偿头颈配重。只能证明触达，不能替代夹持 |
| 左右踢球 | 6c4fb8f，[place.py](place.py)、[place_panel.py](place_panel.py) | kickL01、kickR01、kickL02、kickR02 与统一镜像比较。place01 从 kickL01_60 继承并调整收脚、插值和反馈。动作效果需真碰球，保留球位偏差与冲击 |
| 小跳与翻滚 | 0ab31cf，[jump.py](jump.py)、[takeoff.py](takeoff.py)、[tumble.py](tumble.py) | jump01→jump02→jump03 无可靠腾空，jump04 增加收腿和同时卸载目标。roll01→分区 1-2→somer01，最后 17 帧补充角速率与俯仰修正。均为探索 |

### 证据、恢复和回退

1. 历史记录中有的 best 是搜索变量，有的是完整向量。按产生批次调用 moves.params、balance_rise.load、skill_select.get、extra_panels.resolve 等，不能把任意 history 行当作统一参数。构建规则与精确位值应一同封存。
2. 统一候选由开发验证决定，按硬失败、最弱场景、起停、功能和精度排序。单项最优可留作研究分支。正式冻结后不得对某个速度、机器或技能临时更换。所有表格使用同一版本身份。
3. 研究复现可以检出独立 Git worktree 或恢复已归档参数。禁止覆盖现有结果。异常时独立接口返回不写入或锁定，不得在当前动作中偷偷调用 ONNX。原版模型和部署配置可供未来经授权的人工回退选择。此处没有操作或验证过板端回切。

### 03:47　组合接口增量

e2a9adc 的 [vector.py](vector.py) 仅在全向运动中联合限制线速度和角速度，偏移 46–51。6291737 的 land06 研究热启动尾部。b4e155b 的 [seating.py](seating.py) 与 [catch.py](catch.py) 研究动作完成前提前进入静止反馈。7b6c321 的 jump05 在启动工作进程时只求一次名义几何。e02384c 的 [frozen.py](frozen.py) 和 [动作接口](action_api.h) 组成独立源码及常量文件，状态块由调用者持有。动作模式切换需明确复位，保护锁定后不允许隐式重试。fixture.h 仅用于测试。此时无冻结版本。

### 04:02　保留两种入口

6392d9e 增加独立坐姿的前导和验证。完整坐下后起立的优胜者 tab2-2 无法泛化到固定坐姿，组合暂选 step0_3_1。a335013 在 vector 之上另设 [短时横移分支](composition.py)，+0 为无补偿，未合入交付版。31775a6 为左右踢球、腾空增加逐候选复核。历史未约定的衔接另以 [route.py](route.py) 比较，禁止教师作为纯代码的一部分。

### 04:14　试装与物理余量

eebd396 评测 [suite.py](suite.py) 与公开 [开发清单生成器](plan.py)。assembly02 的 manifest、代码及常量按原字节压缩入 h13，未冻结。5e21911 将 [独立进程](isolated.py) 与 [传感输入采集](parity.py) 分开。d13dff5 的站姿几何实验暂不替换基线。d9253c1 的 [reserve.py](reserve.py) 只使用写死的物理安全余量，0 为原输出。

### 04:32　assembly03

277fd08 在 assembly02 基础上采用 11-1:5、双脚 ball01_61/84、jump05_87 与固定 20 mrad 保护余量。临时 C 包在 h14，严禁用其单项最优替换整体结果。ca1f94b 对该包替换起身参数作开发消融。d90938b 初始静止安装补偿与 610b1c3 直行后惯性收步独立验证，尚未合入。纯代码链路与离线混合归因链路见 [HANDOFF](HANDOFF.md)。

### 04:53　切换后失稳

29cdda8 的 [kick_exit.py](kick_exit.py) 在动作用完规定时长后延续平衡反馈，不延长单项测试时长。c07173c [warm_strike.py](warm_strike.py) 同时使用三种进入路径，不能读取路径标识。bfe0b15 为离线拟合，6c9c373 为独立制动权重试验。未批准自动校零方案进入组合。land06_54、jump06_109 仍是专项版本。

### assembly04（开发）

在 assembly03 基础上组合 11-1:3+3、惯性收步 1、quiet03_75、land06_54、双脚踢后延长反馈 7、跳跃 jump06_109。保留 20 mrad 请求余量。h16 同存源、常量和 manifest，回退点为 assembly03。局部增益 joint、stop、kick 各四组仅供试验，未写入 assembly04。

### assembly05、assembly06（开发）

从 assembly04 分叉。05 用 11-1:3+6、0.78 制动权重和 hold01_35；06 用 11-1:3+4、0.45 和 quiet03_75。其他技能与 04 相同。h17 分别归档两个整包，作为系统比较，不能用多处同时变化判断单一因果。门控 17 和局部反馈的专项成绩不挪用给它们。

### assembly07（开发）

继承 06 的转向、静态站姿和四向恢复，制动改成 3，左右踢球采用 warmkick01_68 和退出方案 7。按 warmcheck01 中途结果预选，仍需完整复核，尚未冻结。回退点 06。assembly07 的三件套保存在 h18。

### assembly08–10

07→08 保留参数，采用 portable.py 直接展开纯限幅式，避免 TCC 对部分浮点实参的错误。09 和 10 分别采用 33 与 25 两类短介入。开发包封存于 h19，07 及更早的专项数字均不沿用给这一代。后续完整包用 portable.save 组装。

### assembly11–13

同一 assembly08，额外启用 reversal.py 的 10、13、9 三种反转协同减速设置。转向块 58–63 分别存干预帧数、三轴暂减、风险占比与角速率单步变化限额。参数与源在 h20。11 至 13 未加入新脉冲，与制动路径单独对照。

### assembly14

在 11 的反转方案下，将惯性介入改为 42。重力方向加 75 ms 角速率外推，超过 0.024 后以 24 倍线性权重渐入并封顶。保留 65 帧上限及末 15 帧退出。对照 3、10 及 43–48 的时域、阈值和最低介入差异，独立于旧 pulse02 的名义参数。

06:17 · [h22](checkpoints/h22/manifest.json) · 11 的 reversal=10 派生 14/15/16/17/18，braking 分别 42/10/24/30/40。12 的 reversal=13 派生 19/20，分别配 24/30。其余模块与安全限幅不变，各自参数、源码与常量见 build/assembly编号。24 改善连续短停留组，未消除复合干扰下跌倒。开发包尚未冻结。
