# Microduck 怎样用纯 C 控制行走和起身

Microduck 每 20 毫秒做一次决定。它读取机身姿态、关节状态和运动指令，算出 14 个关节下一步该去的位置。下一帧再看实际动作，继续修正。

本文对应开发版本 `c951b3d` 的 [`duck_step`](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/unified.c)。部分参数来自离线观察 ONNX，运行时只用 C 代码和参数表。完整的 `robotd` 仍可能加载其他模型。当前验证情况见[实验进度](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PROGRESS.md)。

## 跟着一条指令看

假设机器人已经站稳，操作者先向前走，再向左转，最后松开摇杆。三个数字依次表示前进速度、向左速度和向左转速，方向都以机身为准。

| 操作 | 指令 `(vx, vy, yaw_rate)` | 控制器做什么 |
|---|---|---|
| 直走 | `(0.16, 0, 0)` | 首次起步先稳住身体，再迈步。用陀螺仪和双腿运动估计方向偏差，边走边修正 |
| 向左转弯 | `(0.16, 0, 0.8)` | 切到全向控制。根据实际转速与指令的差值调整转弯幅度 |
| 松开摇杆 | `(0, 0, 0)` | 收步，继续调整关节以保持平衡 |

速度单位为 m/s，转速单位为 rad/s。表中数值是请求值，实际走了多远、转了多少要另测。比如要向左横移，应增加第二个数，第三个数保持零。

**零速度仍然需要控制。** 如果松开摇杆时一只脚还在空中，身体仍在向前移动。直接固定关节，机器人可能在双脚落地后继续向前倒。

## 每帧读什么，输出什么

入口是 `duck_step(p, s, o, u, flags)`。`p` 是固定参数，`o` 是本帧输入，`u` 是输出。`flags` 由调用方提供，表示反馈是否可靠、是否允许起身等。

`s` 记录上次指令、膝部动作、滤波结果和保护状态。每台机器各用一个含 4096 个 `double` 的数组。独立试验开始时清零，之后每帧沿用。若每帧都清零，控制器就无法识别刚刚发生的停令，还会丢失故障锁定状态。

下面的数组下标从 0 开始，包含两端。

| 输入位置 | 内容 | 单位 |
|---|---|---|
| `o[0–2]` | 机身绕三个轴转动的速度 | rad/s |
| `o[3–5]` | 机身坐标下的重力方向，直立时约为 `(0, 0, -1)` | 无量纲 |
| `o[6–19]` | 14 个关节相对基准姿势 HOME 的角度 | rad |
| `o[20–33]` | 14 个关节的角速度 | rad/s |
| `o[34–47]` | 上一帧控制器输出的 14 个原始动作，尚未经过外部缩放和滤波 | 角度偏移量 |
| `o[48–50]` | 前进、横移、转向指令 | m/s、m/s、rad/s |
| `o[51–60]` | 4 个头部和 6 个身体指令，本轮行走主测均为零 | 依指令而定 |

输出顺序为左腿 5 轴、头颈 4 轴、右腿 5 轴。每个输出表示相对 HOME 的偏移。以一个关节为例，HOME 为 0.30 rad，输出为 0.10，倍率为 1，滤波前目标就是 0.40 rad。实际关节此刻可能还没到位，因此需要同时保留实测角度和上帧输出。

[仿真接口](../../sim/engine/engine.c)先计算 `HOME + 倍率 × 输出`，再做目标滤波，最后检查限位。评测同时保留保护前后的目标。即使保护层把目标截回范围内，越界请求仍记为硬失败。

## 怎样算出 14 个动作

同样是向前走，左脚支撑和右脚支撑时需要的动作不同。控制器要先判断当前身体和双腿更接近哪种状态。

1. **离线准备。** 在仿真中记录多种指令和扰动下的观测，查询原 ONNX 在相同观测下的输出。把相似状态分组，为每组拟合一套公式。用独立仿真检验这些公式能否让机器人持续走稳。
2. **运行时选公式。** 把前 48 个输入、经过调整的 3 个速度指令和常数 1 合成 52 个数。重力的竖直分量先加 1，让直立时的值接近零。按各项的尺度换算后，找距离最近的一组。
3. **计算动作。** 每个关节都有 52 个系数。将每项输入乘以对应系数，再把结果相加，就得到该关节的初步输出。常数 1 对应的系数给出固定偏移。

这就是[分区线性反馈](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/linear.h)。尺度换算只用于选择分组，计算关节输出时用原来的 52 个数。保存的是各组的中心和系数。每帧都根据当前观测重算动作，不需要保存或回放整段 ONNX 轨迹。离线拟合见 [`fit2.py`](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/fit2.py) 和 [`omni_fit.py`](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/omni_fit.py)。

## 站立、直走和转弯有哪些区别

- **站立。** [站立控制](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/hold.h)缓慢跟踪平静时的姿态，忽略很小的波动。受到扰动时，根据倾斜程度和转动速度调整髋、膝、踝和头颈。刚开始站立和走完收步使用的控制逻辑不同。
- **直走。** [首次起步](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/prime.c)可设置准备时间。[直行控制](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/program.c)用[方向与侧移估计](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/nav.c)修正步态。停令到来时，它比较最近和稍早的左右膝目标，估计迈步到了哪一步，再[分两段收步](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/brake.c)。这里没有读取仿真器的脚底接触力。
- **全向。** [全向控制](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/omni.c)接收前后、左右和转向指令。[变向控制](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/direction.c)可以限制指令每帧的变化，也可以在停令后逐步减速。开启[左右镜像](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/reflect.c)时，控制器会交换双腿并修正相关角度和角速度的符号，计算完再换回原方向。

**转弯后再直走，会用哪套控制？** [默认配置](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/unified.py)会继续用全向控制。初始直行分支在 `vx > 0.05` 时请求迈步。后退超过 0.02 m/s、横移速度的绝对值超过 0.02 m/s，或转速的绝对值超过 0.06 rad/s，都会切入全向分支。只有启用 `return_to_forward`，才会在连续 100 帧收到静止指令后切回直行分支。

## 跌倒后会做什么

[保护逻辑](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/guardian.h)每帧先检查反馈，再根据重力方向判断机身是否倾倒。一旦判定跌倒，行走指令不再生效。

1. **等待。** 调用方必须持续确认允许起身、周围有空间。机器人还要保持倒地姿态且转动足够慢，连续满足 12 帧才开始动作。控制器本身看不到障碍物。
2. **判断朝向。** 关节逐步回到中性位置，再检查重力方向。仰卧可以直接撑起。俯卧或侧卧先[翻到仰卧](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/roll.h)，再次确认朝向后才继续。
3. **撑起并站稳。** [起身动作](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/rise.c)在几组关节姿势之间平滑过渡。部分版本还用[俯仰角速度和重力方向](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/landing.h)调整最后一段。达到直立且转动足够慢，持续 50 帧后进入保持状态，不自动恢复跌倒前的行走指令。

每次跌倒只尝试起身一次。开始动作后失去许可、无法确认朝向或超时，都会触发锁定。坐姿站起由单独的 `sitstand` 动作处理。

| `duck_step` 返回值 | 调用方如何处理 |
|---|---|
| `0 APPLIED` | 本帧目标有效，交给后续滤波和限位检查 |
| `1 WAIT_NO_WRITE` | 本帧不写入新目标，下一帧继续检查条件 |
| `2 FAULT_NO_WRITE` | 已锁定，停止写入。即使反馈恢复正常也不会自动重试 |

反馈过期、关节数据缺失、校验失败、总线写入失败或时序异常都会触发锁定。普通仿真入口 `control()` 只传入 `HEALTH`，没有起身许可和净空确认，因此不会自主起身。恢复专项通过单独的接口提供这些信号。仿真用“保持上一目标”模拟不写入，真实舵机此时的行为仍需核实。

## 哪些功能还在单独验证

**延迟补偿。** 从读取姿态到舵机动作有时间差。[预测版本](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/predict.c)用角速度把重力方向向前推一小段时间，也可以用关节速度估计关节接下来的位置。预测量有上限。预测时长来自[候选参数](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/predict.py)，控制器看不到仿真中实际注入的延迟。

**其他动作。** 下蹲、踢球等动作有单独的试验入口。一条路线在[关键姿势之间插值](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/skill.h)，另一条路线根据[当前观测选择反馈公式](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/episodic.h)。单项动作能完成，还要检查它与站立、行走之间的切换。各动作的效果判据见[九项动作说明](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/NINE.md)。

**怎样判断是否可靠。** 行走看实际位移、支撑交替、滑移和停距。起身还要检查双脚是否承重、身体其他部位是否离地。控制器自行判断“站稳”和仿真器测得“站稳”分别记录。详见[行走验收标准](../acceptance.md)、[横偏修订](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REVISION-01.md)和[全向及恢复判据](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/P0.md)。
