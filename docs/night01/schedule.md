# 实验安排与资源使用

**正式验收已完成。** 本轮实验共 12 小时，从 2026-12-31 22:22:26 至 2027-01-01 10:22:26（UTC+8）。[实验进度](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PROGRESS.md)记录实际调度，[任务书](../../CHALLENGE.current.md)汇总修订。下文分别保留开发方法、执行证据与未验证假设。

## 1. 搜索与终验分离

[开跑登记](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PROTOCOL.md)锁定 Git 基点、基线与评测定义。[修订 01](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REVISION-01.md)将两档 10 m 全程最大绝对横偏定为 50 cm 正式、30 cm 进阶。[最终抽样](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/FINAL_PROTOCOL.md)在揭盲前确定各组数量和入口。30 秒站立与 1 米直行仅为快速诊断。

07:03 锁定唯一主候选 `night01_main` 并揭盲，至 08:34 完成 95 组正式评测。原始结果见[正式报告](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPORT.md)。[V2](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/V2_COMPARISON.md)只复算既有记录。09:44 另开[独立研究分支](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/RESCUE.md)，用新机器开发并在独立留出配对。三者共用原截止时间，后两项均不改变冻结版或官方成绩。

## 2. 冻结前的调度原则

**12 小时是总预算，仿真回合数不设目标或上限。** 盲测最低样本量用于判断证据是否充足。M1–M5 是能力检查项，可以并行推进。可从第一批就尝试完整起停，与基线回放、域随机化核验和分项控制同时推进。

1. **快速试错。** 多个控制律和参数族并行竞争，按反馈决定每轮时长和批量。硬失败须留存，是否提前终止按任务协议执行。请求越界即使保护后继续运行也保留失败，并另评动作效果。
2. **逐级加码。** 新候选可用固定反例、负对照和短随机场景筛选，有竞争力就立即在更多虚拟个体上复核。长测在后台持续跑，给探索分支保留容量。按最弱场景表现动态重新分配算力，验证过的最佳版本独立保存。
3. **主动找错。** 持续搜索最易跌倒、滑移和停不住的装配与地面组合。新反例进入开发回归集，保留新鲜随机样本。趋势停滞时改变控制结构、分析传感器限制或切换搜索方向。达到目标后继续提高最差表现与扰动耐受上限。
4. **动态冻结。** 按端到端实测用时为终验和交付留足时间。主候选、参数和适配器锁定后禁止按盲测选版、重调或追加挑选样本。单列的揭盲后研究不能进入正式选版。到点停止。

[优先级调整](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PRIORITIES.md)以稳定起停、Sim2Real、长时抗扰及电热、航向直行、独立验证与部署一致性约 30/30/15/10/15 的比例作参考，按风险与收益调整。[全向与恢复升为 P0](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/P0.md)后不再新开只优化直行、横偏或航向的搜索。[其他动作](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/NINE.md)可并行推进，不能挤占 P0 与终验。

## 3. 本机资源与实测

本机为 Ryzen 7 7800X3D（8 核 16 线程）、约 47 GiB 可见内存、RTX 5070 Ti（约 16 GiB 显存），另有 AMD 集显。CPU 多进程运行 MuJoCo 与原版推理。[早期热启动基准](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PROTOCOL.md)在 4/8/12/16 进程时约为 148/260/296/343 倍实时，含固定姿态对照，仅适用该批负载。[实际运行记录](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/NOTES.md)显示独显用于离线聚类和批量岭回归。约 23:13 起每 30 秒记录整机资源，含其他应用，前段没有连续监测。

以下是资源调度选项。涉及 GPU 物理仿真、集显或额外监测的条目仅表示可选方向，实际覆盖以批次记录为准。

- **CPU** 可用常驻工作进程并行跑独立物理世界。按需比较并发度及混合负载，限制进程内重复开线程。测量伺服计算、物理步进、推理和进程通信各自耗时，优先处理热点。并行度按吞吐自动调整。
- **GPU** 可评估批量物理仿真、轨迹评分、参数搜索和原版批推理。优先验证最耗时且可批量化的环节。计入编译、数据传输、同步和排队。GPU 近似模型先对齐齿隙、接触、延迟、M6 摩擦与控制时序，再用相同场景核验结果及候选排序。未通过时只用于提出候选，正式评测回到参考实现。独显、集显分别以系统净收益决定是否承担任务。
- **内存和存储** 缓存模型和可复用的原版结果，缓存键包含资产、代码、执行配置、场景、指令和扰动序列。常规回合只存摘要，保留代表性失败、最佳版本和复核轨迹。监控可用内存、显存、磁盘、温度与降频，避免换页或资源耗尽。不开超频，不结束用户进程。
- **持续度量** 记录每秒有效物理步、每小时独立场景覆盖、候选到反馈时延、最差组得分变化、CPU/GPU 利用率及空转原因。发现闲置就分派有价值的复核和反例搜索。以相同任务端到端吞吐和决策速度选择配置，不为显示满载而重复无效计算。

每批记录假设、版本、参数、场景清单、失败类型和相对上一版的差值。若开发评分器发现实质错误，保留原记录并标明影响范围，修复后同条件复核双方。正式异常按原协议审计，禁止覆盖旧结果或混合不同版本。

## 4. 域随机化要能代表不同机器

先生成一台固定的虚拟机器，赋予装配、质量、传动和传感器偏差。再指定地板、起始姿态、指令和供电，最后叠加随时间变化的扰动。配对时共享同一虚拟机器、环境和外部随机序列，各自根据负载计算电压和接触。

**实际覆盖分三层。** 正式四族见[开跑登记](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PROTOCOL.md)，标称 820 g、质量变化 ±8%。[固定总重专项](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/MASS.md)另设 62 个条件，[驱动专项](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/DRIVE.md)另设 111 个条件。两项都与原版导出配对，分母与盲测隔离。[迁移检查](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/TRANSFER.md)和[相位检查](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PHASE.md)另查复合误差、起停与延迟风险。

下表保留早期扫描设想。未经测量的数值不能用作装配公差或硬件限值，列出的设计也不代表每一项均已执行。

| 因素 | 首轮设计 | 必查的失效模式 |
|---|---|---|
| 装配与脚底 | 假设关节轴安装偏转 ±1°、腿段有效长度 ±1 mm、左右脚垫厚度差 0–1 mm。编码器偏差按契约 ±0.015 rad，避免与机械零偏重复计算 | 左右不对称、膝踝偏置同向累积、单脚无法平放。检查初始穿透、自碰和可达性 |
| 重量与质心 | 以契约 0.82 kg 为基准，假设总质量 ±8%、分件配重重排、头部或电池安装位置 ±5 mm。由分件重算总质量、质心和惯量 | 总重相同但前后或左右偏载，惯量与尺寸相容。原 XML 质量只作独立模型对照 |
| 舵机与传动 | 使用契约中的时延、摩擦、电枢惯量和电压范围。齿隙以 ±1° 为中心，假设各轴宽度为标称的 0.7–1.3 倍 | 单侧响应偏慢、换向迟滞、低电压叠加负载降压。实测实际生效时延 |
| 地板 | 摩擦 0.7–1.3 作起点。分硬地、较软接触、左右摩擦不同，留出跨材质过渡。假设微坡 ±1°、局部高差 0–2 mm | 防止只改摩擦标签。核验接触系数、压入量、支撑足滑移与离地净空。未经实测不命名为具体地材 |
| 观测与时序 | 按契约设置 IMU 装偏、测量噪声和观测延迟。另做偏置漂移、周期抖动、丢帧压力测试 | 传感器老化与动作延迟分开。不得把世界真值交给控制器 |
| 动作与扰动 | 改变起步时间、初姿态、速度保持时长、收步时相和扰动方向 | 突然停止、最不利支撑相位、连续起停。仿真可施加外力，首试不安排人为推扰 |

可交叉进行单因素扫描、联合采样和反例搜索。检查每项改动是否实际进入物理求解和传感器读数。不能实现的项明确标记缺测。开发和盲测按整台机器及场景组合隔离。另留一个未经调参的执行模型，例如用不同的延迟分布、摩擦形式和时间步长交叉检查。两个仿真器都成功仍不能替代真实证据。

## 5. 首试预算和最终交付

主线离线挑战的真机动作预算为零。[早期现场片段](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/P0.md)由另行授权的侧线程取得，仅作旧版证据。已知执行链与历史假设分开评估，不能靠得分最高的一组推断真机配置。留出日志、板端时序与保护缺口见[迁移证据](../sim2real.md)。

保留专项版本及其模块来源。终验仅为预先指定的主候选给出主结论。按[现行验收标准](../acceptance.current.md)核对成绩、失败和硬件证据缺口。见[复现步骤](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPRODUCE.md)与[批次登记](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/EXPERIMENT_REGISTRY.csv)。仿真达标也不自动转入实机。

## 收尾记录

09:56:04–10:10:42，[独立留出](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/RESCUE.md)完成 192 台 × 39 项 × 4 配置。8 号未采用。研究结果归档于 [h37](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/checkpoints/h37/manifest.json)。[总表](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/EXPERIMENT_REGISTRY.csv)收录 222 批，含开跑前 4 批。本轮仿真回合记录合计 4,406,867 条，包含重复与作废数据，正式验收分母仍以 95 组的 89,600 条为准。整机资源采样与缺测区间见[主报告](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPORT.md)。
