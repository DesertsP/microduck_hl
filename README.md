# Microduck-HL · Code Is the Policy

**中文** · [English](README.en.md)　 | 　[仿真可视化](#仿真可视化) · [快速开始](#跑一次仿真) · [控制器](policies/README.md) · [真机适配](real/README.md) · [验收报告](experiment01/REPORT.md)

我们想让一只双足机器人用纯 C 代码学会走路、转身和跌倒后起身。编程智能体在仿真中找反例、改代码、换一批虚拟机器验证。Microduck HD1910 每 20 毫秒执行一次控制器，运行时无需神经网络。

**第一轮尚未达到整套替换条件。** 短程直行 **3,072 / 3,072** 次通过，但在包含长距离和连续起停的七项核心测试中，代码策略跌倒 **9 次**，原版两种配置各 **0 次**。我们保留原版，并公开了 [9 个反例的场景与判定](experiment01/FAILURES.md)，其中 7 例留有逐帧姿态。

![同一纯 C 策略以 0.16 m/s 指令起步，两台虚拟机器分别继续前进和反向失衡](docs/walk.gif)

*同一条 10 米直行指令，两台不同的虚拟机器。画面同步展示前 4.82 秒，x 是相对起点的前向位移。左侧 `r004096` 最终完成 10 米，右侧 `r004852` 先前进、再后退，触发跌倒判定。两段均由 [MuJoCo 重算渲染](sim/preview.py)。*

## 仿真可视化

以下 18 段 MuJoCo 仿真都使用同一套纯 C 策略 `night01_main`。除翻滚对照右侧的 `r023296` 外，均使用标称机（种子 0）。每格左下角是任务名，右下角是本次运行的测量结果。短动作结束后保留末帧，等待同组其他动作结束。

### 踢球、低头触达和小跳

![上排为左右脚踢球，下排为喙尖触达和双脚小跳](docs/sim/skills.gif)

左右脚踢球的水平峰值球速分别为 **0.63 和 0.65 m/s**。左下角的喙尖最低距地 29.9 mm，只测触达。右下角双脚连续离地 **60 ms**，可用下方的慢放命令观察落地。

<details>
<summary><strong>全向移动</strong>　后退、左移、逆时针转向、左转弧线</summary>

![四个固定机位展示后退、左移、原地逆时针转向和向左走弧线](docs/sim/steering.gif)

四段都从静止开始，接收 4 秒运动指令，随后收步。上排数值是指令期间沿机身前向、左向累计的位移，下排是同一时段的航向变化。

</details>

<details>
<summary><strong>姿态控制</strong>　坐下再站起、承重坐姿起立、下蹲、胸部律动</summary>

![上排对照完整坐立与承重起立，下排展示下蹲与胸部俯仰](docs/sim/posture.gif)

左上从站立开始评完整坐立。右上先用独立准备动作坐下，确认最后 25 帧均有座部承重，再从第 151 帧接管起立。下排显示下蹲深度和俯仰角变化范围。

</details>

<details>
<summary><strong>四向起身</strong>　俯卧、仰卧、左侧卧、右侧卧</summary>

![四台仿真机器人从四种倒地姿态调整支撑并恢复站立](docs/sim/recovery.gif)

每例从已倒地状态开始，外部已确认净空并允许起身。画面标出末秒最大倾角。四例均通过恢复确认，完整判定还检查双脚支撑、漂移与保护状态。

</details>

<details>
<summary><strong>前滚翻对照</strong>　同一策略在两种工况下的落地差异</summary>

![固定机位下，左侧机器人翻转 271.6 度后仰卧，右侧翻转 360.1 度后恢复站立](docs/sim/roll.gif)

左侧标称机翻转 271.6° 后仰卧，翻转幅度和末段平衡均未通过。右侧归档工况 `r023296` 翻转 360.1° 后站稳。单个成功案例不能代表整项通过率。

</details>

## 跑一次仿真

安装 [Git](https://git-scm.com/downloads) 和 [uv](https://docs.astral.sh/uv/getting-started/installation/)，在终端运行以下命令。首次运行会安装锁定的依赖并编译 C 控制器。默认只用 CPU，无需机器人、GPU、模型文件或其他仓库。

```sh
git clone --depth 1 https://github.com/DesertsP/microduck_hl.git
cd microduck_hl
uv run --project sim --locked python -m sim --require-pass
```

默认输出 JSON。机器人先站 1 秒，按 0.20 m/s 的指令走 4 秒，再用 2 秒收步。Windows x64 参考环境下应看到 `passed: true`，共 350 帧。`results.code.dx` 约 0.499 m，`stop` 约 0.0128 m。

**看动作。** 有图形桌面时可用 `--view` 回放刚算出的轨迹。关闭窗口后再运行下一条。去掉 `--view` 和 `--rate` 可只看数值。

```sh
uv run --project sim --locked python -m sim --task pivot --view
uv run --project sim --locked python -m sim --task kick_left --view --rate 0.5
uv run --project sim --locked python -m sim --task rise_front --view
uv run --project sim --locked python -m sim --task hop_stable --view --rate 0.25
```

**复现页首的两段直行。** 在参考环境中，两条命令都应正常退出。左例 `passed` 为真，右例为假，右例的 `results.code.hard` 包含 `fall`。`--require-exact` 检查轨迹摘要和判定是否与归档一致，`--require-pass` 才要求动作成功。

```sh
uv run --project sim --locked python -m sim --case r004096 --require-exact
uv run --project sim --locked python -m sim --case r004852 --require-exact
```

<details>
<summary>更多命令 · 31 个任务、离线回放页、视频导出和批量复核</summary>

在仓库根目录执行。视频需要 OpenGL 渲染环境，输出文件须使用新路径。回放页包含 13 个标称演示和一个翻滚对照，生成后打开输出的 `index.html`。`sim.montage` 生成上述五组动图，`sim.preview` 生成页首直行对照。两者都会校验所用归档案例的轨迹摘要及判定。详见[渲染说明](sim/ACTIONS.md#重建首页动图)与[仿真参数](sim/README.md)。若平台有差异，可用 `--case r004852 --view` 查看本机结果。

```sh
uv run --project sim --locked python -m sim --list
uv run --project sim --locked python -m sim --task long --speed 0.16 --seed 73 --family 3
uv run --project sim --locked --extra video python -m sim.gallery
uv run --project sim --locked --extra video python -m sim --task rise_left --video runs/rise_left.mp4
uv run --project sim --locked --extra video python -m sim.montage runs/panels
uv run --project sim --locked --extra video python -m sim.preview walk.gif
```

下列命令依次检查 11 个步态案例、148 个动作与起身案例、全部 19,456 个动作与起身案例。动作检查不指定范围时默认抽查 24 例，另有 13 项标称预检。完整复算耗时较长。

```sh
uv run --project sim --locked python -m sim.check --extended --exact
uv run --project sim --locked python -m sim.action_check --extended --exact
uv run --project sim --locked python -m sim.action_check --all --exact
```

参考环境为 Windows x64、CPython 3.12.9、MuJoCo 4.2.0。该环境的 11 条步态轨迹与判定全部吻合，含两次跌倒。[历史全量动作复核](sim/ACTIONS.md)的 9,216 条技能和 10,240 条起身记录也都吻合，包含原始失败。WSL Ubuntu 24.04 的步态抽查中，判定吻合 9/11，轨迹摘要吻合 0/11，两次跌倒均未复现。跨平台时请查看 `results.code.reference` 中的 `same_trajectory` 和 `same_verdict`。

**可选 ONNX 对照。** 仓库只提供 [velstand 模型摘要](assets.lock.json)。已有授权模型时可用 `--model` 分别重跑两种原版配置。程序先校验摘要，此选项仅适用于不带画面和视频的步态任务。

```sh
uv run --project sim --locked --extra baseline python -m sim --case r000000 --model /path/to/policy.onnx
```

</details>

## 代码如何控制双足机器人

[行走控制器](policies/night01_main/controller.c)以 50 Hz 工作。每帧接收 61 维输入，包括重力方向、角速度、关节角和速度、上一帧动作与本帧指令。它估计机身倾倒趋势，处理起步、转向和收步，输出相对 HOME 姿态的 14 个原始动作量。[执行层](experiment01/engine.c#L105-L145)再应用倍率、滤波和关节限位。仿真器知道真实延迟和接触状态，控制器只能用机载观测和指令。

以收步为例，停令到达时一只脚可能还在空中。我们在[开发反例](experiment01/SEVEN.md)里看到，有些机器双脚已经着地，机身却仍在前后摇晃，幅度越来越大。于是我们用角速度[短时预测姿态](policies/night01_main/controller.c#L653-L681)，再与继续迈步的方案比较。

在相同的 512 台虚拟机器上，每个版本跑了 [4,608 次起停](experiment01/PROGRESS.md#1-月-1-日-0239)。预测 15 ms 后，跌倒从 48 次降到 27 次，通过数从 4,412 增至 4,466。让步态多延续一小段，跌倒还能降至 24 次，却有 355 次刹停不达标。选版时既要看能否站住，也要看能否停在要求的距离内。以上是开发对照，最终成绩只计算冻结版。

这套启发式学习（Heuristic Learning）方法借鉴了 Jiayi Weng 的 [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/#zh)。我们的长期目标是 **0 NN、0 RL**，从控制律设计、参数生成到选版都独立于神经网络策略和强化学习。首轮实现了纯代码运行，研发阶段仍用过 ONNX 示范来拟合行走、坐立和翻滚反馈，踢球也复用了教师提供的平衡反馈。完整研发链尚未单独审计 0 RL。[策略来源](docs/POLICY_PROVENANCE.md) · [研究原则](docs/PRINCIPLES.md)

## 首轮盲测结果

[12 小时挑战](docs/night-01.md)冻结了唯一候选 `night01_main`。V1 正式评测覆盖 95 组、37,376 个场景，含对照共 89,600 条记录。下表是其中七项核心任务。每项每策略 1,024 次，在相同虚拟个体和工况下比较，提前终止也计入分母。

| 任务 | 代码通过 | 代码跌倒 | 原版导出通过 | 原版执行通过 |
|---|---:|---:|---:|---:|
| 短程 0.12 m/s（补充） | 1,024 | 0 | 217 | 327 |
| 短程 0.16 m/s | 1,024 | 0 | 118 | 454 |
| 短程 0.20 m/s | 1,024 | 0 | 36 | 274 |
| 受扰站立 600 秒 | 819 | 0 | 24 | 35 |
| 10 m · 0.16 m/s | 848 | 2 | 0 | 0 |
| 10 m · 0.20 m/s | 891 | 2 | 0 | 0 |
| 连续起停 50 次 | 304 | 5 | 0 | 2 |

**怎样读这张表？** 两个原版列使用同一份 velstand ONNX，动作倍率均为 1，头部 / 腿部滤波系数分别为 1 / 1 和 0.5 / 0.7。两列都是仿真。请求越界、距离不足、航向或收步不合格都会判失败，即使机器人全程站稳。原版的 10 米通过数为零，其中导出配置两档各有 984 和 1,007 次距离不足。[逐项原因与置信区间](experiment01/evidence/official01_walk.md)

主速度与耐久任务要求每项通过率 ≥99%、每个工况族 ≥98%、零硬失败。**两档主速度短测过关，四项耐久均未过关。**

- **直行。** 短测要求有效换脚、保持方向、可靠收步，前进量至少达到指令积分的 40%。0.20 m/s 档含起步的四秒平均速度中位数是 0.126 m/s。10 米正式最大绝对横偏为 50 cm，收紧至进阶的 30 cm 后，按表中速度顺序分别通过 597、646 次。
- **站立与起停。** 站立零跌倒，但 203 次累计滑移超限。连续起停有 719 次回合内停距 P95 超过 30 mm。七项合计 7,168 次中，[9 次跌倒](experiment01/FAILURES.md)有 8 次在收步阶段出现失稳迹象，另一次就是上图右侧的起步反例。
- **全向与技能。** 全向 14 项有 8 项达标。四向倒地后起身成功 3,048 / 3,072 次，需要外部许可和净空确认。其余八项技能中，`crouch`、`idle_chest` 达到自身门槛，均缺同条件原版对照。`ground_pick` 只测触达，实际抓取尚未验证。[动作清单](sim/ACTIONS.md)

[V2](experiment01/V2_COMPARISON.md)用相同数据检查评分口径的影响，保留 V1 成绩。[揭盲后研究版 8](experiment01/RESCUE.md)在 192 台新机器上跌倒 57 次，冻结版 52 次，因此未采纳。

## 从仿真到真机

仿真能复现一部分失稳，无法给出这台机器的成功率。[迁移专项](experiment01/TRANSFER.md)覆盖配重和质心偏移、装配零位、左右舵机差异、低压与热衰减、地面和时延。部分幅度来自探索假设，仍需[实测校准](docs/sim2real.md)。

| 目录 | 用途 |
|---|---|
| [sim/](sim/README.md) | 独立仿真、回放和复算。旧命令的项目路径与 Python 模块名均由 `repro` 改为 `sim` |
| [policies/](policies/README.md) | 仿真与真机共用的 C 控制器、常量和清单。用 `python -I -S policies/verify.py` 核对冻结副本 |
| [real/](real/README.md) | control.69 适配源码与 q01–q08 历史。q08 在 Linux 主机通过 8 项模拟总线测试，默认构建拒绝真实硬件 |
| [experiment01/](experiment01/REPORT.md) | 首轮研究源码、唯一正式候选的冻结记录、原始评分和失败记录。沿用历史标识 `night01_main` |

[早期现场观察](experiment01/P0.md)来自另一版控制器。`real/` 的版本号记录源码演进，不能证明设备正在运行哪个版本。模拟总线检查不覆盖真实负载和蓝牙链路。首轮仍无冻结版真机成功率。

## 复核与许可

- [首轮任务书](CHALLENGE.current.md) · [研究路线](docs/plan.md) · [评分细则](docs/acceptance.current.md) · [LLM 使用记录](docs/LLM_USAGE.md)
- [早期探索](docs/references.md#m0-开发记录) · [开发版控制原理](docs/controller.md) · [进度](experiment01/PROGRESS.md) · [里程碑](experiment01/MILESTONES.md) · [实验登记](experiment01/EXPERIMENT_REGISTRY.csv) · [优化日志](experiment01/OPTIMIZATION_LOG.md) · [版本谱系](experiment01/CONTROLLER_EVOLUTION.md) · [离线交互页](experiment01/REVIEW.html)
- [开跑前任务书](CHALLENGE.md)与[原验收条文](docs/acceptance.md)保留冻结时的措辞。分支 `experiment/night01`，候选 `331cdb0`，[冻结](experiment01/FROZEN.json)标签 `night01/frozen`（`04378a3`），正式结果 `fd575d4`。上面的浅克隆可用 `git fetch --unshallow --tags` 补齐历史，再按[归档说明](experiment01/REPRODUCE.md)核验。Git 保存选定回放和汇总数据，部分大文件仅在本地保留。
- 原创内容采用 [MIT + NO CLAUDE（MITNC-1.0）](LICENSE)，许可限制特定使用主体，按源码可见项目说明。第三方代码与机器人几何另有许可，见 [NOTICE](NOTICE) 和[参考来源](docs/references.md)。
