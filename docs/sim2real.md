# 从仿真到 HD1910 真机

后续 [q09 离线研究](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/terrain/README.md)补充可压缩地面、跨界、坐起、轻拨后退和跳远。见[沉陷及回弹台架](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/terrain/CONTACT.md)及[现场反馈边界](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/terrain/FIELD.md)。原硬地评分与 12 小时挑战记录维持原样。

**冻结包的 Sim2Real 证据不足。** 本轮主线全程离线。[正式验收](https://github.com/DesertsP/microduck_hl/blob/archive/dual-policy-20270102/docs/acceptance.current.md)和[迁移诊断](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/TRANSFER.md)分别回答仿真任务是否完成、哪些误差值得优先排查。以下预测门槛仍待独立实测验证，不能用作硬件安全限值。

## 1. 区分正式主对照、执行链模拟和历史假设

证据来自本地 `microduck-agent/run/hd1910/` 模型包及 `microduck-update/board-backup-20261212/` 历史备份。模型包 `manifest.json` 中 `onnx_sha256` 为 `1cbf8730eadd75a5704332c9f3c10f60bfa9412135b907831c9dbd731ce1795f`，`deployment_verified=false`。即便文件名相同，也要重新核对完整哈希。

| 证据 | 动作倍率 | 头 / 腿低通系数 | 用途 |
|---|---:|---:|---|
| `manifest.json → required_policy_settings`、`deployment-profile.toml` | 1 | 1 / 1 | velstand 导出，正式主对照 |
| 同模型的 `deployment-execution.json` 与[现场配置记录](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/P0.md) | 1 | 0.5 / 0.7 | velstand 执行链模拟，单列。未启动完整 robotd |
| 备份 `feetech-ft5/robotd.toml → policy` | 0.7 | 未显式指定 | 历史短测另列直通与 0.5 / 0.7 两种假设。备份 `gain=5`、`stand="none"`，walk 路径只匹配哈希前 32 位 |

备份根目录通用 `robotd.toml` 注释中的 0.9 未用作飞特运行值。四组交叉对照结果见[正式报告](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPORT.md)。冻结包对应的板端版本、有效配置、模型与校准哈希、增益、供电补偿和命令整形仍需同版本证据。未知字段保持未验证。

### 现场片段的适用范围

[另行授权的现场记录](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/P0.md)对应早期 `0-0.01-2 / nav-2d6225e8c7f5`，独立 stand 关闭。纯 C walk 零速 205 帧、4.1005 s，用户确认未手扶，倾角从 7.32° 降至 0.71°，无跌倒并返回 HOME。该版忽略横移与转向，不能自主起身。约 0.298 m/s 是前向请求，缺独立速度真值。随后有 3 次 fallen 标记，现场反馈涉及障碍，无法逐次归因。该片段不能证明冻结版行走、10 m 或恢复达标。

ID 11 间歇读校验错误、一次写超时以及过期或不完整反馈导致的拒绝接管均须保留。异常反馈与净空未确认时检查保护和禁止动作，不能假设控制器能自行判断障碍已清。

**校准文件不能通用。** 比对包内 `deployment-contract.json → hardware_calibration.data` 和备份 `feetech-ft5/hd1910-calibration.toml`，按名称匹配后有 15 个零点、5 个方向及 IMU 安装四元数不同。包内 head_yaw / mouth 的 ID 分别为 32 / 34，备份为 34 / 32。不要用模型包覆盖板端标定。两份校准均有 `units_verified=false` 和 `current_ma_per_count=0`，电流未独立校准前不报告焦耳数。

## 2. 分层定位差距

| 层次 | 离线核验 | 需要排除的误差 |
|---|---|---|
| 原 ONNX 接口 | 每 20 ms 输入 61 个数，按顺序为机身角速度 3、机身系重力方向 3、相对 home 关节位置 14、速度 14、上帧原始动作 14、速度命令 3、头 4、身体 6。输出 14，不包含嘴 | ONNX 内置归一化只执行一次。状态重置清零，上一帧反馈禁止使用已滤波目标。头命令不能叠加两次 |
| 执行 | `target = home + scale × raw`，首帧直通，此后每控制帧一次 `filtered = α × target + (1−α) × previous_filtered` | 与伺服内部速限、死区、延迟分开。记录限幅前后目标和触发次数，按关节名核对模型、硬件限位交集 |
| 动力学 | `scene_walk_backlash.xml` 原始质量实测 0.73724318 kg，契约 `model.bodies` 合计 0.82 kg。覆盖质量、惯量和惯性坐标后重新计算常数 | XML 的双踝 ±90°、头滚转 ±25°，历史硬件标定分别为 ±70°、±20°。仿真能达到的动作未必能下发 |
| 伺服 | 父项目 `rua/duck.py` 采用 2 ms × 10、简化位置伺服、约 6 ms 延迟。训练契约与 `rua/pitch.py` 的 BAM 路线采用 5 ms × 4、implicitfast、pyramidal、非线性摩擦、负载压降 | 两者分开留档。策略观测关节位速为电机加被动齿隙，反电动势与摩擦用电机侧速度。不要重复计算 6 ms 与队列延迟 |
| 接触 | 逐脚检查实际 `contact.friction[0]`、法向力、触地时间和支撑脚滑移 | 默认地面和脚优先级同为 0。实测只改脚摩擦至 0.7，接触仍为 1.0。改两脚优先级为 1 后才得到 0.7，需逐场景断言 |

固定一段带左右非对称命令的输入，逐帧对照独立参考实现和新适配层。相同 CPU 推理环境下，建议原始动作最大绝对差 ≤ 1e−5，浮点关节目标差 ≤ 1e−5 rad。板端量化另按编码器分辨率验收。除推理输出外还要比对**送进模型前的 61 个值**，防止两边共用错误的观测构造。候选内部表示自由，主对照只用等价可测信号。增加真实传感器的比较另列增强组。世界位姿、足底接触、质心和扰动真值只供评分器使用。

### 技能切换需要独立核验

[执行链专项](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/HANDOFF.md)按 runtime69 本地源码核对。stand 关闭时空闲回 walk。普通切换保留上一帧 raw 和滤波历史，先处理旧动作权重，再做目标滤波与机械限幅。sitstand 旧动作权重为零仍测第二层 0.5 / 0.7，默认 2 s 等待加 1 s 起立。共同 hold 对照用 2+2 s。踢球、捡取和翻滚按各自契约直通。电压补偿近似用 `7.4 / clamp(V, 6, 9.5)`，仅用于对应专项。颈俯仰 +70° 标定与 +60° XML 的交集仍取 +60°。

## 3. 原模型系统辨识与缺口

[历史资料](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/NOTES.md)中 57 份日志有 56 份可做稀疏探索回放，中位采样间隔约 100 ms。缺同版本、同步 50 Hz 的全关节目标、反馈、外部位姿与独立留出。以下是辨识方法清单，尚未完成实测验收。新采集须另行授权，不为补齐样本反复安排真机运动。

1. **建立时间轴。** 先复用已获许可的原策略日志。需要新采集时单独安排有人看护的原策略试验。逐帧记录单调时钟、实际周期、传感器采样时间、有效命令、策略名、IMU、关节位速、原始动作及目标、供电、接管和保护标志。缺失字段明确标记，记录硬件、地面、负载和日期。用带尺度标记的外部视频测实际位移、航向和脚接触，保留同步事件与对时残差。里程计只作辅助。
2. **按可辨识顺序拟合。** 先从静止段确认重力方向、零点噪声、陀螺偏置和时间抖动。再用已有的受支撑单关节小幅往返记录，通过目标与实测的互相关估计时滞，用反向滞回和负载变化辨识齿隙、摩擦和增益。最后用原策略起停与低速直行对齐接触、重心和压降。每次只改一组物理参数，冻结策略。缺少写入时间时只估计总时延。
3. **两种回放。** 开环重放真实目标，比较关节响应。闭环只重放同一命令并运行原 ONNX，比较起步时间、稳态速度、每步周期、倾角分布、横漂和刹停距离。闭环按事件和分布比较，不要求长时间逐帧同相。
4. **预先留出完整采集场次。** 标定和复验分日期或场地，禁止随机拆分相邻帧。逐工况报告已有样本数，带漏帧、摔倒、急停的记录保留并标记。仿真参数、数据清单和误差报告一起打版本。换舵机、脚垫、配重、固件或校准后重新验证。

**迁移预测误差门槛**（留出场次，每个工况单独判断）

时戳单调，离线重放段缺帧率 < 1%，跨设备对时残差 ≤ 1 个控制周期。开环关节位置每轴 RMSE ≤ 0.05 rad，响应时滞误差 ≤ 1 个控制周期。闭环站立倾角中位差 ≤ 2°，直行速度中位差 ≤ max(0.02 m/s, 实测速率的 15%)，步周期中位差 ≤ 10%，刹停距离中位差 ≤ 3 cm。任何缺少真值的指标保持“未验证”。若外部测量误差本身超过门槛，先改进测量。未通过时优先修正模型或缩小适用范围，再评估候选策略。

## 4. 泛化测试与上机隔离

训练契约提供的是压力测试起点，实机分布需由采集数据更新。按 `deployment-contract.json` 的以下字段建立可追溯的场景表。

| 字段 | 可复用范围 |
|---|---|
| `training_physics.actuators[0]` | 延迟 3–6 个 5 ms 物理步，电压 7.4–8.0 V，负载压降系数 0–0.2，模型下限 7 V。仅供仿真 |
| `training_physics.gear_backlash`、`randomization_events` | 被动齿隙 ±1°，编码器偏差 ±0.015 rad，双脚摩擦 0.7–1.3，关节摩擦及电枢惯量各 ×0.9–1.1 |
| `observations.terms` | IMU 装偏上限 6°。角速度和重力方向噪声分别 ±0.03 rad/s、±0.01，延迟 0–1 控制帧。关节位速噪声分别 ±0.001 rad、±0.25 rad/s，速度延迟 1 控制帧 |

可同时做单因素扫描和组合测试，覆盖低电压、长延迟和地面变化，加入未参与优化的起步时机、指令时长、头部负载及扰动方向。每回合固定安装偏差等慢变量，逐帧采样噪声。预生成扰动序列，使两策略即便提前失败也共享同一组条件。开发集可反复调试，验证集用于选版本，盲测保留整类组合及独立种子，一旦用于调参，本轮对应盲测作废，后续独立研究另建留出集。每组分别列出成功数、失败原因、配对差、置信区间和最差工况。仿真盲测通过只允许进入下一阶段评估。

### 已完成的分层验证

- [正式分布](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PROTOCOL.md)的 IMU 安装残差每轴 ±1°，±6° 属压力范围。区分 IMU 0–20 ms 和执行 15–30 ms 延迟。[支撑相位专项](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PHASE.md)单列延迟、起步与收步，不以取消模拟延迟作为通过依据。
- [配重专项](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/MASS.md)固定 820 g，分开测质量重排、局部质心平移和叠加。覆盖头躯、双腿各段、独立惯量、附件偏载与等效电池质量 ±20%、前后 ±10 mm。核对总质量、实际质心与惯量。不能由横漂符号直接断定偏载部位。
- [驱动专项](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/DRIVE.md)区分 14 轴扭矩、速度、增益、时延、摩擦和齿隙。机械零位改变目标与反馈映射，编码器偏置另测。初始低电压、持续降压、瞬时压降和分轴热衰减分列。合成电热曲线不能推断实机温度或电池限值。
- [独立迁移检查](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/TRANSFER.md)比较步长变化、多因素镜像、单轴丢帧等条件。205 帧静止仅对齐旧片段时长，后续 0.12 m/s 与收步为仿真命令。各专项和盲测单列，重复压力暴露不能算作新机器。

## 5. 真机准入仍缺哪些证据

除真实留出预测外，目标板 50 Hz 全循环须有 P99 <16 ms、连续 10 分钟没有周期 >20 ms 的证据。[桌面独立复核](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPRODUCE.md)不能证明板端时序。无动作影子核验、独立停机、物理支撑防坠、恢复原版的路径均需单独核实。

将来另行授权的冻结版首试限一次受保护的短序列，按站立、迈步、收步依次判断能否继续。每一步确认试验范围、人工急停和退出路径。飞特备份里 `limp_fall=false`、`battery_empty_shutdown=false`，不能假定保护已启用。未知配置、控制超时、传感器失效、非有限输出、越限、失稳或人工接管时中止，禁止自动重试。先验证物理支撑和独立停机能力，禁止在失衡途中直接切换策略。停稳且受支撑后恢复原版二进制、配置和模型并核验哈希，再检查原策略状态。项目默认不写设备、不修改原 ONNX。

## 最后的迁移反证

[独立配对](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/RESCUE.md)中，8 号在高延迟连续起停下避免 4 次跌倒，又引入 3 次。原延迟分布又新增 2 次。两组共用同一批 192 台，不能据合并均值判断可部署。优先验证不同支撑状态、时延抖动与机械零位叠加下的稳定退出和再启动。保留原版，冻结包和研究版都没有同版本实机验证。
