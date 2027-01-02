# Microduck-HL · Code Is the Policy

**中文** · [English](README.en.md)　|　[时间线](#时间线) · [仿真可视化](#仿真可视化) · [策略对比](#code-policy-vs-nn-policy) · [真机进展](#真机实验进展) · [快速开始](#跑一次仿真) · [控制原理](#代码如何控制双足机器人) · [文档索引](docs/INDEX.md)

Microduck-HL 用 **Code Policy（HL Policy）** 控制一只 820 克的双足机器人。每隔 20 毫秒，它根据机身姿态、关节位置和运动指令，算出 14 个关节的目标位置。受 Jiayi Weng 的[《Beating Neural Nets with Code》](https://trinkle23897.github.io/beating-neural-nets/#zh)启发，我们让 AI 在 MuJoCo 里反复试走、修改代码，再和机器人的 **NN Policy（RL Policy）** 跑同样的测试。

**在同一组 4,032 个仿真任务中，改进 Code Policy 后，机器人多完成了 436 个。** 上一轮，我们让机器人[受推时调整落脚点](advance/frozen/controller.c)，尽量避免摔倒。这一轮，它还能[在起身时迈步调整重心](fusion/flow.c)，继续执行原来的指令。两版被推倒的次数差不多，新版起身更快，站起来后也更少再摔。

[看三组同步回放](fusion/replay.html) · [查看测试结果](fusion/dashboard.html) · [完整报告](fusion/REPORT.md) · [运行代码](fusion/README.md)

## 时间线

- **[第 1 小时](experiment01/MILESTONES.md) · 跑通直线行走。** 同样的仿真直行测试，Code Policy 比 NN Policy 走得更直，横向偏移更小。
- **[首次真机部署](experiment01/P0.md) · 一次成功。** 机器人不用手扶就站稳了。用手柄让它往前走，步子很稳，但左右拨摇杆却转不了弯。这次试走让我们把后退、横移和转向提到了前面。
- **[12 小时后](docs/night-01.md) · 长距离和反复起停暴露了问题。** Code Policy 在 7,168 回合仿真中[摔了 9 次](experiment01/FAILURES.md)。4 次在走 10 米时，另外 5 次都在反复起步、停步时。
- **[真机试走](terrain/FIELD.md) · 木地板上走得稳，换到软垫就容易摔。** 操作者还发现，后退往往在头一两步就出问题。我们把不同地面分开测，专门改了后退起步。[改过的版本](v2/g37/README.md)在 10,552 组仿真里比试走时的版本少摔了 37.6%。
- **[行走中受推](advance/REPORT.md) · 加大推力，看它能不能稳住。** 我们按推的力度和持续时间分了九档。改进 Code Policy 的落脚动作后，跌倒率从 51.95% 降到 24.26%。输给 NN Policy 的恰好是最轻的两档。
- **[一次回放](advance/journey.html) · 为什么一只机器人自己起来了，另一只还躺着？** 用户看到用 NN Policy 的机器人自己站了起来。我们检查了这段 7 秒的回放，发现 Code Policy 只运行了行走程序。我们接上起身程序，[把测试延长到 24 秒](advance/LONG.md)。在三台机器人都摔倒的 365 次测试里，Code Policy 站起来要 3.90 秒，NN Policy 要 1.52 秒（中位数）。
- **[联合优化](fusion/RECORD.md) · 站起来，接着走。** 有时机器人刚站直又倒了，有时只走两步就停了。这次我们让它在起身时就能迈步调整重心，把受推、护身、起身和继续走放在一起调，最后看它有没有走完原来的任务。

## Code Policy vs NN Policy

672 台虚拟机器人各跑 6 个任务，每次 24 秒。有的要一直走，有的会再挨一次推，还有的会收到停止或取消指令。该走时要走够距离或转够角度，该停时要站稳。

| 测了什么 | [Code Policy](advance/frozen/controller.c)（上一轮） | [Code Policy](fusion/flow.c)（本轮） | NN Policy |
|---|---:|---:|---:|
| 完成任务（共 4,032 次） | 72.77% | **83.58%** | 67.93% |
| 仍需运动时，摔倒后能继续走或转向 | 66.30% | **87.88%** | 56.05% |
| 站起来又摔倒（没有再被推） | 2.84% | **0.61%** | 0% |
| 从摔倒到站直（中位数） | 3.80 秒 | **2.50 秒** | 1.54 秒 |

**站起来以后，最后 4 秒还走得动吗？** 如果起身后走上一秒、没再摔倒、最后站稳就算成功，本轮 Code Policy 的成功率是 99.06%。我们又检查了站起来以后和最后 4 秒这两段，要求实际进度都至少达到指令的 40%，同时检查换脚和打滑。这样算，1,172 次需要继续走的跌倒里有 1,030 次通过。没通过的 142 次里，**74 次是后退**。

**从同一个倒地姿势起身，谁更快？** 表里的时间包括 Code Policy 等待起身许可的时间，NN Policy 可以直接起身。另做了 252 组对照，让三组机器人从相同的倒地姿势、同一时刻开始动。本轮 Code Policy 用了 **1.41 秒**，NN Policy 用了 **1.38 秒**，上一轮 Code Policy 用了 **2.78 秒**。三者分别站起来 252、251、250 次，时间取成功起身的中位数。

另有 27,216 次行走中受推的测试，Code Policy 的跌倒次数从上一轮的 6,525 次降到本轮的 6,522 次，NN Policy 摔了 8,091 次。九档里，本轮 Code Policy 有七档比 NN Policy 少摔，一档打平，在 0.24 N·s 这一档多摔了 4 次。

<details>
<summary>首轮基准 · 每种策略 7,168 回合</summary>

**短程直行时，Code Policy 走得更直、停得更短。七项核心任务中，NN Policy 跌倒更少。** 每种策略各跑 7,168 回合，NN Policy 跌倒 **0 次**，Code Policy 跌倒 **9 次**，其中 4 次发生在 10 米直行，5 次发生在连续起停。

下表聚焦 **0.20 m/s 短程直行**。每种策略在相同的 1,024 个仿真工况下先站 1 秒、前进 4 秒、收步 2 秒。两组在这项测试中均未跌倒。NN Policy 使用 velstand 的执行配置，倍率 1，头部和腿部滤波系数分别为 0.5 和 0.7。[Code Policy 源码](policies/night01_main/controller.c)。

| 维度 | 指标 | Code Policy | NN Policy |
|---|---|---:|---:|
| 运动能力 | 基础行走完成 | 1,024 / 1,024 | 1,017 / 1,024 |
| 运动能力 | 4 秒前进距离中位数 | 503.7 mm | 460.2 mm |
| 运动能力 | 含起步的平均前进速度中位数 | 0.126 m/s | 0.115 m/s |
| 运动质量 | 末端绝对横漂 P95 | 48.5 mm | 224.2 mm |
| 运动质量 | 绝对航向变化 P95 | 5.89° | 52.03° |
| 运动质量 | 停距 P95 | 32.0 mm | 44.1 mm |
| 控制请求 | 限幅前请求越界的回合 | 0 / 1,024 | 51 / 1,024 |
| 控制请求 | 限幅后单帧最大关节目标变化 P95 | 22.35° | 21.91° |

基础行走要求及时起步、至少四次有效换脚、前进至少 0.32 m 并停稳，横漂和航向单列。P95 表示第 95 百分位。目标变化取每回合所有关节相邻帧的最大绝对差，再跨回合统计。[控制目标](experiment01/engine.c#L125-L144)不能代替实测关节运动或硬件负载。

[首轮 V1 正式评分](experiment01/evidence/official01_walk.md)把方向、停稳和关节指令是否超限一起考核。本表按 [V2 事后复算](experiment01/V2_COMPARISON.md)分开呈现，并从同批[原始记录](experiment01/checkpoints/formal01/data/official01/stats.jsonl.gz)补算速度和目标变化。没有新增盲测或修改原成绩。

</details>

## 仿真可视化

![四个固定机位展示后退、左移、原地逆时针转向和向左走弧线](docs/sim/steering.gif)

*上排是后退和左移，下排是原地左转和沿弧线左转。每段都用固定机位记录 4 秒运动指令及随后的收步。上排读数是指令期间沿机身坐标轴累计的位移，下排是航向变化。*

首轮 Code Policy 的 16 段演示都使用标称机（种子 0）。每格独立仿真，左下角是任务名，右下角是该回合的测量结果。短动作结束后保留末帧。

<details>
<summary><strong>四向起身</strong>　俯卧、仰卧、左侧卧、右侧卧</summary>

![四台仿真机器人从四种倒地姿态调整支撑并恢复站立](docs/sim/recovery.gif)

每例都从已倒地状态开始。机器人有 10 秒时间恢复，最后 1 秒必须保持双脚承重、无额外支撑、倾角小于 8°、水平漂移小于 15 mm。画面显示最后 1 秒的最大倾角。

</details>

<details>
<summary><strong>踢球、低头触达和小跳</strong>　看触球、离地和落地</summary>

![上排为左右脚踢球，下排为喙尖触达和双脚小跳](docs/sim/skills.gif)

左右脚踢球的水平峰值球速分别为 **0.63 和 0.65 m/s**。左下角的喙尖最低距地 29.9 mm，测试目标是触达。右下角双脚连续离地 **60 ms**，可用慢放观察落地。

</details>

<details>
<summary><strong>姿态控制</strong>　坐下再站起、承重坐姿起立、下蹲、胸部律动</summary>

![上排对照完整坐立与承重起立，下排展示下蹲与胸部俯仰](docs/sim/posture.gif)

左上展示完整的坐下再站起。右上用独立准备动作建立坐姿，最后 25 帧均有座部承重，控制器从第 151 帧接管起立。下排显示下蹲深度和俯仰角变化范围。

</details>

<details>
<summary><strong>Flamingo 金鸡独立</strong>　短抬脚与持续单脚站立 · 独立仿真研究</summary>

![左侧 V2 短抬右脚，右侧 V3 在左脚支撑下保持约 3 cm 净空](docs/sim/flamingo.gif)

在同一标称机上，右脚净空连续保持在 25–35 mm 内的时间从 V2 的 **0.135 秒**延长至 V3 的 **2.535 秒**。48 个新个体中，V3 有 43 个保持两秒并站稳，5 个跌倒，V2 跌倒 1 次。V3 的完成样本中有 4 个左髋侧摆实际角度轻微超出仿真限位。此动作仅供离线研究。

[复现与源码](flamingo/README.md) · [配对结果与限位分析](flamingo/REPORT.md)

</details>

## 真机实验进展

[手柄试走](real/Q08.md)中，一台 HD1910 对手柄的前进、后退、横移和转向指令均有响应。三次试走共发出 5,961 帧控制指令。没有外部定位记录或同条件的 NN Policy 实测，无法据此估算速度、里程或跌倒率。

[换地面试走](terrain/FIELD.md)显示，木地板前进较稳，软垫行走、坐起和后退起步仍有跌倒风险。相关问题在[地面适应专项](terrain/README.md)中单独研究。

[坐起时两次后仰](brake/CALIBRATION.md)被用来检验仿真能否预测真机动作。调好参数后能重现第一次后仰，但模拟第二次时，机器人仍比实测更早加速。

## 跑一次仿真

默认演示使用[首轮 Code Policy](policies/night01_main/controller.c)。

安装 [Git](https://git-scm.com/downloads) 和 [uv](https://docs.astral.sh/uv/getting-started/installation/)，在终端运行以下命令。首次运行会安装锁定的依赖并编译 Code Policy。默认只用 CPU，无需机器人、GPU 或模型文件。

```sh
git clone --depth 1 https://github.com/DesertsP/microduck_hl.git
cd microduck_hl
uv run --project sim --locked python -m sim --require-pass
```

默认输出 JSON。机器人先站 1 秒，按 0.20 m/s 的指令走 4 秒，再用 2 秒收步。Windows x64 参考环境下应看到 `passed: true`，共 350 帧。前进距离 `results.code.dx` 约 0.499 m，停距 `results.code.stop` 约 0.0128 m。

**看动作。** 在图形桌面上用 `--view` 回放刚算出的轨迹。关闭窗口后运行下一条。去掉 `--view` 和 `--rate` 可只看数值。

```sh
uv run --project sim --locked python -m sim --task pivot --view
uv run --project sim --locked python -m sim --task kick_left --view --rate 0.5
uv run --project sim --locked python -m sim --task rise_front --view
uv run --project sim --locked python -m sim --task hop_stable --view --rate 0.25
```

[任务与参数](sim/README.md) · [视频导出](sim/ACTIONS.md) · [复算命令与跨平台差异](docs/REPRODUCE.md)

## 代码如何控制双足机器人

[Code Policy](policies/night01_main/controller.c)以 50 Hz 工作。每帧接收 61 维输入，包括重力方向、角速度、关节角和速度、上一帧动作与本帧指令。它估计机身倾倒趋势，处理起步、转向和收步，输出相对 HOME 姿态的 14 个原始动作量。[执行层](experiment01/engine.c#L105-L145)再应用倍率、滤波和关节限位。控制器只能使用机载观测和指令，仿真器保留真实接触状态和注入的延迟用于评测。

### AI 怎样改进一次收步

收到停令时，一只脚可能还在空中。[开发回放](experiment01/SEVEN.md)里，有些机器人双脚已经着地，身体却还在前后摇晃，幅度越来越大。编程智能体尝试用陀螺仪读数[预测短时间后的姿态](policies/night01_main/controller.c#L653-L681)，并与延长步态的方案做了对照。

在相同的 512 台虚拟机器人上，每个版本都运行了 [4,608 次测试](experiment01/PROGRESS.md#1-月-1-日-0239)。向前预测 15 ms 后，**跌倒从 48 次降到 27 次，通过数从 4,412 增至 4,466**。延长步态能把跌倒降至 24 次，却有 355 次刹停不达标。这个对照解释了为什么选版时要同时看平衡和停距。

[优化记录](experiment01/OPTIMIZATION_LOG.md)和[版本谱系](experiment01/CONTROLLER_EVOLUTION.md)保留了这些取舍。上面的数字来自开发对照，正式盲测只评一个预先冻结的版本。

## 按动作查看研究结果

| 研究方向 | 配对仿真结果 | 代码与证据 |
|---|---|---|
| 行走与后退 | 改进步态后，10,552 组测试比真机试走时的版本少跌 37.6%。其中，专门调整后退起步让机器人多通过了 24 组，跌倒次数没有增加。 | [控制器](v2/g37/original/merged.c) · [联合验收](v2/g37/README.md) · [后退研究](rr/README.md) |
| 坐姿站起与前向制动 | 从坐姿站起时挨了一推，身体会不会越晃越厉害？我们记录了身体前后摆动的速度、双脚受力和迈出第一步后的表现。 | [完整坐起](q13/README.md) · [制动机制](brake/MECHANISM.md) · [校准与预测](brake/CALIBRATION.md) |
| 站起后走路 | 3,456 次测试中，本轮 Code Policy 摔了 170 次。搭配旧版起身动作的上一轮 Code Policy 摔了 156 次。 | [对照结果](fusion/REPORT.md) · [奖励设计](fusion/REWARDS.md) |
| 行走中受推 | 上一轮的 27,216 组测试里，Code Policy 的跌倒率为 24.26%，NN Policy 为 29.78%。 | [三方看板](advance/dashboard.html) · [独立验收](advance/REPORT.md) · [前期专项](impulse/README.md) |
| 跌倒后继续走 | 上一轮三台机器人都摔倒的 365 次测试里，Code Policy 有 352 次继续走，NN Policy 有 295 次。这里沿用当时的判定方法。 | [全程回放](advance/journey.html) · [长窗对照](advance/LONG.md) · [专项入口](advance/README.md) |
| 坐姿站起 | 2,688 组测试中，Code Policy 改进前后分别跌倒 149 次和 133 次，NN Policy 跌倒 39 次。改进后 Code Policy 的完成率为 93.86%，NN Policy 为 91.26%。 | [控制器](sit/confirm6/assist.c) · [配对验证](sit/V6.md) · [研究记录](sit/PROGRESS.md) |

与真机试走时相比，改过步态的版本在软垫 10 米测试中仍有[两次新增跌倒](v2/g37/original/replays.csv)。行走测试沿用原来的坐起动作，改进后的坐起动作单独测试。

## 目前的局限

[首轮正式报告](experiment01/REPORT.md)中，两种常用速度下的短距离测试均通过，四项耐久测试均未达到[正式门槛](docs/acceptance.current.md)。

- **动作与恢复。** 八项技能中，下蹲和胸部律动达到自定门槛，两者均缺同条件的 NN Policy 对照。`ground_pick` 未验证抓取。从四个方向倒地后，都要等外部确认周围有足够空间才能起身，24 例未能按时确认站稳。[逐项来源与成绩](docs/POLICY_PROVENANCE.md)

### 直行对照

![同一版 Code Policy 以 0.16 m/s 指令起步，两台虚拟机器分别继续前进和反向失衡](docs/walk.gif)

*同一条 0.16 m/s 的 10 米直行指令，两台不同的虚拟机器人。画面同步展示前 4.82 秒，x 是相对起点的前向位移。左侧 `r004096` 最终完成 10 米，右侧 `r004852` 先前进、再后退，触发跌倒判定。*

[9 次核心跌倒](experiment01/FAILURES.md)中，8 次在收步时已出现失稳迹象，剩下的一次是上图右侧的起步反例。九例均有场景和判定，七例保留了逐帧姿态。

<details>
<summary><strong>前滚翻对照</strong>　同一机位看两种工况的落地差异</summary>

![固定机位下，左侧机器人翻转 271.6 度后仰卧，右侧翻转 360.1 度后恢复站立](docs/sim/roll.gif)

左侧标称机翻转 271.6° 后仰卧。右侧归档工况 `r023296` 翻转 360.1° 后站稳。常规组 768 次中，523 次完成翻转，312 次通过包含恢复站稳的完整评分。

</details>

## 复核与许可

[文档与版本索引](docs/INDEX.md) · [评测与复现](docs/REPRODUCE.md) · [策略来源](docs/POLICY_PROVENANCE.md) · [真机适配](real/README.md)

原创内容采用 [MIT + NO CLAUDE（MITNC-1.0）](LICENSE)，许可限制特定使用主体，按源码可见项目说明。第三方代码与机器人几何另有许可，见 [NOTICE](NOTICE) 和[参考来源](docs/references.md)。
