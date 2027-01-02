# Microduck-HL · Code Is the Policy

**中文** · [English](README.en.md)　|　[时间线](#时间线) · [仿真可视化](#仿真可视化) · [策略对比](#code-policy-vs-nn-policy) · [真机进展](#真机实验进展) · [快速开始](#跑一次仿真) · [控制原理](#代码如何控制双足机器人) · [文档索引](docs/INDEX.md)

**能不能让 AI 直接写出控制双足机器人走路的代码？** 这是 Microduck-HL 想回答的问题。受 Jiayi Weng 的[《Beating Neural Nets with Code》](https://trinkle23897.github.io/beating-neural-nets/#zh)启发，我们让 AI 分析一只 820 克的 Microduck 在 MuJoCo 里的行走和跌倒过程，修改代码，再换一批虚拟机器人测试。

两种方法的区别在于动作是怎么算出来的。**Code Policy（HL Policy）** 把迈步、落脚和保持平衡的规则写在[代码里](policies/night01_main/controller.c)。**NN Policy（RL Policy）** 用强化学习训练出的神经网络计算动作。两者每秒都要为 14 个关节更新 50 次目标位置。

## Code Policy vs NN Policy

**两边都能在 10 分钟内经受 60 次轻推而不摔倒。** Code Policy 更能保持原位，直走时偏移更小，停步后移动得也更少。NN Policy 在连续起停和坐立测试中摔得更少，跌倒后也更快恢复直立。

| 同条件仿真对比 | Code Policy | NN Policy |
|---|---:|---:|
| [站立 10 分钟](experiment01/V2_COMPARISON.md)，全程未跌倒 | 1,024/1,024 | 1,024/1,024 |
| 60 次轻推后，每次都及时恢复平衡 | 1,016/1,024 | **1,024/1,024** |
| 站立结束时，两脚各自离起点都不超过 5 厘米 | **1,022/1,024** | 716/1,024 |
| [直走 4 秒](experiment01/V2_COMPARISON.md)，横向偏移（P95） | **48.5 mm** | 224.2 mm |
| 同一短测，停步指令发出后 2 秒内最大水平位移（P95） | **32.0 mm** | 44.1 mm |
| [连续起停 50 次](experiment01/V2_COMPARISON.md)，完整跑完 | 1,019/1,024 | **1,024/1,024** |
| 同一测试，完整回合的停距 P95 中位数 | **32.32 mm** | 40.03 mm |
| [坐下、等待、站起](sit/V6.md)，2,688 回合中跌倒 | 133 次 | **39 次** |
| [运动中受推](fusion/REPORT.md)，27,216 回合中跌倒 | **6,522 次** | 8,091 次 |
| [从跌倒到恢复直立](fusion/REPORT.md)，成功起身的中位时间 | 2.50 秒 | **1.54 秒** |
| 恢复直立后再次跌倒，排除第二次外推 | 9/1,471 | **0/1,754** |
| 跌倒后仍需运动，能持续走或转向 | **1,030/1,172** | 778/1,388 |
| [24 秒任务](fusion/REPORT.md)，包括持续运动、再次受推、停止或撤销 | **3,370/4,032** | 2,739/4,032 |

**走到终点和保持直立也有区别。** 在 [10 米直行](experiment01/V2_COMPARISON.md)中，目标速度为 0.20 m/s。Code Policy 摔了 2 次，NN Policy 没摔。要求 120 秒内沿起始方向前进 10 米，并记录之后 2 秒的收步动作，两边分别有 1,022 和 31 次做到。NN Policy 有 1,023 次横向偏移超过 50 厘米。

<details>
<summary>为什么站立和起停的综合通过率会低得多？其他项目怎么算？</summary>

- **站立**。每次轻推结束后，机身要在 1.5 秒内回到倾角 4° 以内，并保持 1 秒。再考核最大倾角、机身移动和双脚位置，Code Policy 通过 1,015 次（99.12%），NN Policy 通过 716 次（69.92%）。Code Policy 的 9 次未通过中，8 次恢复超时，2 次脚和机身移位超限，其中 1 次两者都有。NN Policy 的 308 次未通过中，217 次仅脚的位置超限，91 次机身也移动了超过 5 厘米。
- **连续起停**。每回合先算 50 次停距的第 95 百分位（P95）。要求它不超过 40 mm，每次都不超过 50 mm，并检查起步、落脚和停稳。Code Policy 通过 1,003 次（97.95%），NN Policy 通过 508 次（49.61%）。NN Policy 有 467 次只差 P95 这一项。
- **坐立**。两边从相同的准备动作开始，各自坐下。Code Policy 有 28 次、NN Policy 有 23 次在起身指令前就已跌倒，均计入全程。
- **起身**。Code Policy 在 1,780 次跌倒中恢复直立 1,774 次，NN Policy 在 2,134 次中恢复直立 2,128 次。计时包含 Code Policy 等待许可的时间，NN Policy 可以直接起身。另取 252 组相同倒姿同时开始，分别成功 252 和 251 次，中位耗时为 1.41 和 1.38 秒。
- **继续走或转向**。只看各自跌倒且任务仍有效的回合，包括再次受推。站起来后和最后 4 秒的实际进展都要达到指令的 40%，还要检查换脚、滑移或转向时的前进量，最终站稳且没有再摔。

</details>

站立和行走数据来自[首轮复算](experiment01/V2_COMPARISON.md)，坐立和受推采用各自专项的版本。短测指令为 0.20 m/s，P95 表示约 95% 的结果不超过该值。[同步回放](fusion/replay.html) · [从原始记录复算本表](docs/check_readme.py)

## 时间线

- **[第 1 小时](experiment01/MILESTONES.md) · 跑通直线行走。** 同样的仿真直行测试，Code Policy 比 NN Policy 走得更直，横向偏移更小。
- **[首次真机部署](experiment01/P0.md) · 一次成功。** 机器人不用手扶就站稳了。用手柄让它往前走，步子很稳，但左右拨摇杆却转不了弯。这次试走让我们把后退、横移和转向提到了前面。
- **[12 小时后](docs/night-01.md) · 长距离和反复起停暴露了问题。** Code Policy 在 7,168 回合仿真中[摔了 9 次](experiment01/FAILURES.md)。4 次在走 10 米时，另外 5 次都在反复起步、停步时。
- **[真机试走](terrain/FIELD.md) · 木地板上走得稳，换到软垫就容易摔。** 操作者还发现，后退往往在头一两步就出问题。我们把不同地面分开测，专门改了后退起步。[改过的版本](v2/g37/README.md)在 10,552 组仿真里比试走时的版本少摔了 37.6%。
- **[行走中受推](advance/REPORT.md) · 加大推力，看它能不能稳住。** 我们按推的力度和持续时间分了九档。改进 Code Policy 的落脚动作后，跌倒率从 51.95% 降到 24.26%。输给 NN Policy 的恰好是最轻的两档。
- **[一次回放](advance/journey.html) · 为什么一只机器人自己起来了，另一只还躺着？** 用户看到用 NN Policy 的机器人自己站了起来。我们检查了这段 7 秒的回放，发现 Code Policy 只运行了行走程序。我们接上起身程序，[把测试延长到 24 秒](advance/LONG.md)。在三台机器人都摔倒的 365 次测试里，Code Policy 站起来要 3.90 秒，NN Policy 要 1.52 秒（中位数）。
- **[联合优化](fusion/RECORD.md) · 站起来，接着走。** 有时机器人刚站直又倒了，有时只走两步就停了。这次我们让它在起身时就能迈步调整重心，把受推、护身、起身和继续走放在一起调，最后看它有没有走完原来的任务。在 [4,032 次测试](fusion/dashboard.html)中，Code Policy 比上一轮多完成了 436 个任务。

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
| 坐下、等待、站起 | 2,688 组测试中，Code Policy 改进前后分别跌倒 149 次和 133 次，NN Policy 跌倒 39 次。改进后 Code Policy 的完成率为 93.86%，NN Policy 为 91.26%。 | [控制器](sit/confirm6/assist.c) · [配对验证](sit/V6.md) · [研究记录](sit/PROGRESS.md) |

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
