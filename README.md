# Microduck-HL · Code Is the Policy

**中文** · [English](README.en.md)　 | 　[仿真可视化](#仿真可视化) · [快速开始](#跑一次仿真) · [控制原理](#代码如何控制双足机器人) · [盲测成绩](#首轮盲测结果) · [真机进展](#真机实验进展)

Microduck-HL 的灵感来自 Jiayi Weng 的文章 [《Beating Neural Nets with Code》](https://trinkle23897.github.io/beating-neural-nets/#zh)。我们把文中的启发式学习（Heuristic Learning）用在双足机器人上，让 AI 根据仿真反馈直接改写运动策略。**在同一只 Microduck 上，纯 C 控制器能否达到甚至超越原版强化学习策略的行走稳定性？**

我们给 AI 编程智能体 [12 小时](docs/night-01.md)。它在 MuJoCo 中观察一只 820 g 的 Microduck HD1910 怎样迈步、转身和收步，自主修改控制器，再换一批虚拟机器人验证。最终策略每 20 毫秒用 [C 代码](policies/night01_main/controller.c)和[常量表](policies/README.md)算出下一帧动作，**运行时无需神经网络、ONNX Runtime 或云端服务**。

## G37 + RR01 · 当前研发主线

[纯 C 控制器](v2/g37/original/merged.c) · [冻结参数](v2/g37/original/lock.json) · [联合验收报告](v2/g37/README.md) · [逐项配对数据](v2/g37/original/comparison.csv)

G37 负责行走与失衡纠偏。持续轻拨后退、机器人却没有后移时，RR01 会逐渐加大后退指令。合并版以 50 Hz 运行，坐起沿用 q09。在 320 台虚拟机器的 **10,552 组配对仿真**中，相比 q09，跌倒减少 **37.6%**，木地板代理上原通过的 **2,462 条轨迹全部保持一致**。

| 控制器 | 跌倒次数 | 完整通过 | 相对 q09 新增跌倒 |
|---|---:|---:|---:|
| q09 | 420 | 6,513 | — |
| G37 | 262 | 6,599 | 2 |
| **G37 + RR01** | **262** | **6,623** | **2** |

RR01 相对 G37 多通过 **24 条**，其中基础后退 14 条、压力后退 4 条、后退切回前进 6 条，没有新增跌倒或硬失败。补偿约在持续后退 2.6 秒后开始，仍无法解决第一两步摔倒的问题。

**真机状态**　合并版相对 q09 仍有两次标准垫 10 米长测新增跌倒和两次新增滑移超线。[四条回放](v2/g37/original/replays.csv)都与 G37 轨迹一致，RR01 均未介入。整套控制器尚未通过上机验收，真机和手柄映射保持不变。

在另一次 [6,992 组独立盲测](v2/g37/BLIND.md)中，G37 跌倒 203 次，改版 209 次，备选 P37 为 280 次，因此保留原 G37。另见[三小时挑战](v2/REPORT.md)、[交互对照](v2/dashboard/index.html)、[防跌复评](v2/rescue/OVERVIEW.md)和[后退研究](rr/README.md)。

### 首轮成果与真机观察

下表列出 `night01_main` 在[首轮仿真盲测](experiment01/REPORT.md)中的三项成果。所有动作都来自同一个冻结版本。

| 任务 | 结果 | 测试内容 |
|---|---:|---|
| 短程直行 | **3,072 / 3,072** | 三档速度，每档 1,024 次，检查起步、换脚、方向与收步 |
| 四向起身 | **3,048 / 3,072** | 外部确认净空并许可后，从前、后、左、右四种倒地姿态恢复，成功率 99.22% |
| 下蹲与胸部律动 | **各 768 / 768** | 分别检查下蹲深度和保持时间、胸部摆幅和周期，两项均须恢复平衡 |

**真机进展**　[q08](real/Q08.md) 已在一台 HD1910 上用手柄完成试走。[q09](real/Q09.md) 接入八项动作后也有了[现场反馈](terrain/FIELD.md)。用户观察到木地板前进稳定，爬爬垫易摔，木地板上坐起和后退起步也曾失稳。后续[离线配对实验](terrain/README.md)单独检查这些问题及前跳距离。实走版、首轮盲测和原按键映射保持不变。

## 仿真可视化

![四个固定机位展示后退、左移、原地逆时针转向和向左走弧线](docs/sim/steering.gif)

*上排是后退和左移，下排是原地左转和沿弧线左转。每段都用固定机位记录 4 秒运动指令及随后的收步。上排读数是指令期间沿机身坐标轴累计的位移，下排是航向变化。*

本节的 16 段演示都使用标称机（种子 0）。每格独立仿真，左下角是任务名，右下角是该回合的测量结果。短动作结束后保留末帧。

<details>
<summary><strong>四向起身</strong>　俯卧、仰卧、左侧卧、右侧卧</summary>

![四台仿真机器人从四种倒地姿态调整支撑并恢复站立](docs/sim/recovery.gif)

每例都从已倒地状态开始。机器人有 10 秒时间恢复，最后 1 秒必须保持双脚承重、无额外支撑、倾角小于 8°、水平漂移小于 15 mm。画面显示最后 1 秒的最大倾角。

</details>

<details>
<summary><strong>踢球、低头触达和小跳</strong>　看触球、离地和落地</summary>

![上排为左右脚踢球，下排为喙尖触达和双脚小跳](docs/sim/skills.gif)

左右脚踢球的水平峰值球速分别为 **0.63 和 0.65 m/s**。左下角的喙尖最低距地 29.9 mm，测试目标是触达。右下角双脚连续离地 **60 ms**，可用下方的慢放命令观察落地。

</details>

<details>
<summary><strong>姿态控制</strong>　坐下再站起、承重坐姿起立、下蹲、胸部律动</summary>

![上排对照完整坐立与承重起立，下排展示下蹲与胸部俯仰](docs/sim/posture.gif)

左上展示完整的坐下再站起。右上用独立准备动作建立坐姿，最后 25 帧均有座部承重，控制器从第 151 帧接管起立。下排显示下蹲深度和俯仰角变化范围。

</details>

## 跑一次仿真

快速演示沿用首轮冻结的 `night01_main`。要核对 G37 + RR01 的结果，请在带标签的完整 Git 仓库根目录运行 `python -B -m v2.g37.ledger`。

安装 [Git](https://git-scm.com/downloads) 和 [uv](https://docs.astral.sh/uv/getting-started/installation/)，在终端运行以下命令。首次运行会安装锁定的依赖并编译 C 控制器。默认只用 CPU，无需机器人、GPU 或模型文件。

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

<details>
<summary>列出 31 个任务、生成离线回放页和导出视频</summary>

在仓库根目录执行。视频需要 OpenGL 渲染环境和新的输出路径。回放页包含 13 个标称演示和一个指定翻滚案例，生成后打开输出的 `index.html`。`sim.montage` 生成五组动作动图，`sim.preview` 生成下方的直行对照。详见[渲染说明](sim/ACTIONS.md#重建首页动图)和[仿真参数](sim/README.md)。

```sh
uv run --project sim --locked python -m sim --list
uv run --project sim --locked python -m sim --task long --speed 0.16 --seed 73 --family 3
uv run --project sim --locked --extra video python -m sim.gallery
uv run --project sim --locked --extra video python -m sim --task rise_left --video runs/rise_left.mp4
uv run --project sim --locked --extra video python -m sim.montage runs/panels
uv run --project sim --locked --extra video python -m sim.preview walk.gif
```

</details>

## 代码如何控制双足机器人

[行走控制器](policies/night01_main/controller.c)以 50 Hz 工作。每帧接收 61 维输入，包括重力方向、角速度、关节角和速度、上一帧动作与本帧指令。它估计机身倾倒趋势，处理起步、转向和收步，输出相对 HOME 姿态的 14 个原始动作量。[执行层](experiment01/engine.c#L105-L145)再应用倍率、滤波和关节限位。控制器只能使用机载观测和指令，仿真器保留真实接触状态和注入的延迟用于评测。

### AI 怎样改进一次收步

收到停令时，一只脚可能还在空中。[开发回放](experiment01/SEVEN.md)里，有些机器人双脚已经着地，身体却还在前后摇晃，幅度越来越大。编程智能体尝试用陀螺仪读数[预测短时间后的姿态](policies/night01_main/controller.c#L653-L681)，并与延长步态的方案做了对照。

在相同的 512 台虚拟机器人上，每个版本都运行了 [4,608 次测试](experiment01/PROGRESS.md#1-月-1-日-0239)。向前预测 15 ms 后，**跌倒从 48 次降到 27 次，通过数从 4,412 增至 4,466**。延长步态能把跌倒降至 24 次，却有 355 次刹停不达标。这个对照解释了为什么选版时要同时看平衡和停距。

[优化记录](experiment01/OPTIMIZATION_LOG.md)和[版本谱系](experiment01/CONTROLLER_EVOLUTION.md)保留了这些取舍。上面的数字来自开发对照，正式盲测只评一个预先冻结的版本。

## 首轮盲测结果

正式 V1 评测共 **95 组、37,376 个场景、89,600 次策略运行**，最后一项包含对照。下表是其中七项核心任务。每行中每种策略各运行 1,024 次，配对使用相同的虚拟个体、地面、扰动和指令，提前终止也计入分母。

| 任务 | 代码通过 | 代码跌倒 | 原版导出通过 | 原版执行通过 |
|---|---:|---:|---:|---:|
| 短程 0.12 m/s（补充） | 1,024 | 0 | 217 | 327 |
| 短程 0.16 m/s | 1,024 | 0 | 118 | 454 |
| 短程 0.20 m/s | 1,024 | 0 | 36 | 274 |
| 受扰站立 600 秒 | 819 | 0 | 24 | 35 |
| 10 m · 0.16 m/s | 848 | 2 | 0 | 0 |
| 10 m · 0.20 m/s | 891 | 2 | 0 | 0 |
| 连续起停 50 次 | 304 | 5 | 0 | 2 |

两列原版均在仿真中运行同一份 velstand ONNX，动作倍率为 1。导出配置的头部和腿部滤波系数为 1 / 1，执行配置为 0.5 / 0.7。严格评分同时检查动作效果和硬失败。请求越界、距离不足、航向偏差或收步不合格都可能导致失败。[逐项原因与置信区间](experiment01/evidence/official01_walk.md)

在 0.16 和 0.20 m/s 两档主速度短测中，代码版的停距 P95 分别为 **30.61 和 31.99 mm**，比原版导出配置缩短 15.37% 和 15.15%。另有 14 项全向测试，其中前进、后退、右移、原地左右转、左右弧线和原地换向共 8 项达标。[完整报告](experiment01/REPORT.md)

## 真机实验进展

2027-01-01 · 两个版本共用冻结策略 `night01_main`。以下记录来自首轮挑战后的运行时适配，单独统计。

| 版本 | 验证环境 | 结果 |
|---|---|---|
| [q08 手柄行走](real/Q08.md) | 一台 HD1910 真机 | 前进、后退、横移和双向转向均有响应。三段接管共写出 **5,961 帧**行走控制，试走结束时确认已卸力 |
| [q09 手柄动作](real/Q09.md) | Linux 主机模拟总线 | 20 个测试场景，包括同一进程内依次执行八项动作并逐项返回行走。另有[后续实机观察](terrain/PROTOCOL.md)，缺少逐段地面标签和外部轨迹 |

q08 带力约 188 秒，包含 HOME 与等待。摇杆回中后的静止片段测得机身倾角约 0.64°。前向和转向指令峰值约为 0.298 m/s 和 1.50 rad/s，实速与路程没有外部测量。现场反馈积极，尚无同条件 ONNX 实机对照。

[事件时间表](real/evidence/q08-events.csv)显示，行走接管期间有 3 次 `fallen=true`，退出后另有 2 次。ID 11 新增 34 次读取超时。标记原因未确认，不能据此计算平地跌倒率。q09 沿用原有按键映射，模拟测试只验证指令、动作写入和联锁，未验证带载平衡或自动起身。

## 目前的局限

**两档主速度短测通过，四项耐久测试均未达标。首轮建议保留原版，后续单机试走未改变这项正式判定。** [验收标准](docs/acceptance.current.md)要求每项主任务通过率 ≥99%、每个工况族 ≥98%，且硬失败为零。

- **直行精度。** 短测的前进量下限是指令积分的 40%。在 0.20 m/s 档，含起步的四秒平均速度中位数为 0.126 m/s。10 米正式最大绝对横偏为 50 cm，收紧至进阶的 30 cm 后，按表中速度顺序分别通过 597、646 次。
- **站立与收步。** 受扰站立每次持续 10 分钟。1,024 次测试中没有跌倒，203 次累计滑移超限。连续起停有 719 个回合的停距 P95 超过 30 mm。七项核心任务共 7,168 次，代码版跌倒 9 次，原版两种配置各 0 次。全向测试另有 4 次跌倒。
- **动作与恢复。** 八项技能中，下蹲和胸部律动达到自定门槛，两者均缺同条件原版对照。`ground_pick` 未验证抓取。四向起身依赖外部净空信号，24 例未能按时确认站稳。[逐项来源与成绩](docs/POLICY_PROVENANCE.md)
- **研发来源。** 长期目标是 [0 NN、0 RL](docs/PRINCIPLES.md)。首轮运行时已独立于神经网络，开发时仍用 ONNX 示范拟合部分行走、坐立和翻滚反馈，踢球也复用了其中的平衡反馈。完整研发链尚未单独审计 0 RL。

### 直行对照

![同一纯 C 策略以 0.16 m/s 指令起步，两台虚拟机器分别继续前进和反向失衡](docs/walk.gif)

*同一条 0.16 m/s 的 10 米直行指令，两台不同的虚拟机器人。画面同步展示前 4.82 秒，x 是相对起点的前向位移。左侧 `r004096` 最终完成 10 米，右侧 `r004852` 先前进、再后退，触发跌倒判定。*

[9 次核心跌倒](experiment01/FAILURES.md)中，8 次在收步时已出现失稳迹象，剩下的一次是上图右侧的起步反例。九例均有场景和判定，七例保留了逐帧姿态。

<details>
<summary><strong>前滚翻对照</strong>　同一机位看两种工况的落地差异</summary>

![固定机位下，左侧机器人翻转 271.6 度后仰卧，右侧翻转 360.1 度后恢复站立](docs/sim/roll.gif)

左侧标称机翻转 271.6° 后仰卧。右侧归档工况 `r023296` 翻转 360.1° 后站稳。常规组 768 次中，523 次完成翻转，312 次通过包含恢复站稳的完整评分。

</details>

[V2](experiment01/V2_COMPARISON.md)用同一批数据检查评分口径的影响，保留 V1 正式成绩。[揭盲后研究版 8](experiment01/RESCUE.md)在 192 台新机器上跌倒 57 次，冻结版 52 次，因此未采纳。

### 从仿真到真机

[迁移专项](experiment01/TRANSFER.md)覆盖配重和质心偏移、装配零位、左右舵机差异、低压与热衰减、地面和时延。部分范围来自探索假设，仍需[实测校准](docs/sim2real.md)。[早期现场观察](experiment01/P0.md)使用另一版控制器。后续 q08 单机记录不足以估算跨机器成功率，也没有验证 10 米直行或完整动作集。[真机适配源码与验证范围](real/README.md)

## 复现实验

下面两条命令重算[直行动图](#直行对照)对应的两次仿真。[渲染脚本](sim/preview.py)使用相同的案例编号。在参考环境中，两条命令都应正常退出。左例 `passed` 为真，右例为假且 `results.code.hard` 包含 `fall`。`--require-exact` 要求轨迹摘要和判定与归档一致，`--require-pass` 才要求动作成功。

```sh
uv run --project sim --locked python -m sim --case r004096 --require-exact
uv run --project sim --locked python -m sim --case r004852 --require-exact
```

<details>
<summary>批量复核、跨平台差异和可选 ONNX 对照</summary>

下列命令依次检查 11 个步态案例、148 个动作与起身案例、全部 19,456 个动作与起身案例。动作检查不指定范围时默认抽查 24 例，另有 13 项标称预检。

```sh
uv run --project sim --locked python -m sim.check --extended --exact
uv run --project sim --locked python -m sim.action_check --extended --exact
uv run --project sim --locked python -m sim.action_check --all --exact
```

参考环境为 Windows x64、CPython 3.12.9、MuJoCo 4.2.0。该环境的 11 条步态轨迹与判定全部吻合，含两次跌倒。[历史全量复核](sim/ACTIONS.md)的 9,216 条技能和 10,240 条起身记录也都吻合，包含原始失败。WSL Ubuntu 24.04 的步态抽查中，判定吻合 9/11，轨迹摘要吻合 0/11，两次跌倒均未复现。跨平台时请查看 `results.code.reference` 中的 `same_trajectory` 和 `same_verdict`。

仓库只提供 [velstand 模型摘要](assets.lock.json)。已有授权模型时可用 `--model` 分别重跑两种原版配置。程序先校验摘要，此选项仅适用于不带画面和视频的步态任务。

```sh
uv run --project sim --locked --extra baseline python -m sim --case r000000 --model /path/to/policy.onnx
```

</details>

| 目录 | 用途 |
|---|---|
| [sim/](sim/README.md) | 独立仿真、回放和复算。旧命令的项目路径与 Python 模块名均由 `repro` 改为 `sim` |
| [policies/](policies/README.md) | 仿真与真机共用的 C 控制器、常量和清单。用 `python -I -S policies/verify.py` 核对冻结副本 |
| [real/](real/README.md) | control.69 适配源码、q01–q09 历史、试走记录与模拟总线测试。默认构建拒绝真实硬件 |
| [experiment01/](experiment01/REPORT.md) | 首轮研究源码、唯一正式候选的冻结记录、原始评分和失败记录。沿用历史标识 `night01_main` |

## 复核与许可

- [首轮任务书](CHALLENGE.current.md) · [研究路线](docs/plan.md) · [评分细则](docs/acceptance.current.md) · [LLM 使用记录](docs/LLM_USAGE.md)
- [早期探索](docs/references.md#m0-开发记录) · [开发版控制原理](docs/controller.md) · [进度](experiment01/PROGRESS.md) · [里程碑](experiment01/MILESTONES.md) · [实验登记](experiment01/EXPERIMENT_REGISTRY.csv) · [优化日志](experiment01/OPTIMIZATION_LOG.md) · [版本谱系](experiment01/CONTROLLER_EVOLUTION.md) · [离线交互页](experiment01/REVIEW.html)
- [开跑前任务书](CHALLENGE.md)与[原验收条文](docs/acceptance.md)保留冻结时的措辞。分支 `experiment/night01`，候选 `331cdb0`，[冻结](experiment01/FROZEN.json)标签 `night01/frozen`（`04378a3`），正式结果 `fd575d4`。上面的浅克隆可用 `git fetch --unshallow --tags` 补齐历史，再按[归档说明](experiment01/REPRODUCE.md)核验。Git 保存选定回放和汇总数据，部分大文件仅在本地保留。
- 原创内容采用 [MIT + NO CLAUDE（MITNC-1.0）](LICENSE)，许可限制特定使用主体，按源码可见项目说明。第三方代码与机器人几何另有许可，见 [NOTICE](NOTICE) 和[参考来源](docs/references.md)。
