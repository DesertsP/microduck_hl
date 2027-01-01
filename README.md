# Microduck-HL — Code Is the Policy

[English](README.en.md) · [跑一次仿真](repro/README.md) · [动作与起身](repro/ACTIONS.md) · [策略来源](docs/POLICY_PROVENANCE.md) · [验收标准](docs/acceptance.current.md) · [完整报告](experiment01/REPORT.md)

**只靠写代码，能让 Microduck 比原来的神经网络走得更稳吗？**

Microduck 收到停令时，一只脚可能还在空中。该立刻收脚，还是再迈半步？控制器以 50 Hz 运行。每隔 20 ms，本地 C 程序读取 61 维输入，包括机身姿态、关节状态和运动指令，再算出 14 个关节的目标角度。**这段程序就是策略。**

- **最终目标 · 0 NN，0 RL。** 让编程智能体根据物理仿真的反馈直接修改策略，争取达到甚至超越原版的稳定性，也能独立设计没有示范的新动作。
- **首轮结果 · 纯代码运行，研发用过神经网络。** 冻结版 `night01_main` 靠 [C 代码](experiment01/release/night01_main/controller.c)和[常量表](experiment01/release/night01_main/constants.bin)独立运行。研发时，我们用原版 ONNX 输出的动作拟合了部分反馈系数。短程直行 3,072 次全部通过，七项核心任务共发生 9 次跌倒。**整套替换未通过，保留原版。**

## 停下来，为什么反而会倒？

在[一组开发反例](experiment01/SEVEN.md)里，双脚已经落地，机身却还在前后摇晃，幅度越来越大。传感和执行都有延迟。等关节动起来，机身可能已经倾得更厉害了。能不能用陀螺仪的读数，提前算一下它接下来会往哪边倒？

我们给控制器加了[有界姿态预测](experiment01/predict.c)，在同一批 512 台虚拟机器上比较不同改法。[每个版本都跑了 4,608 次](experiment01/PROGRESS.md#1-月-1-日-0239)，向前预测 15 ms 让跌倒从 48 次降到 27 次，通过数从 4,412 增至 4,466。另一版让步态多延续一小段，跌倒更少，只有 24 次，却有 355 次刹停不达标。最终冻结版的全向控制采用 12 ms 姿态预测参数。

这就是我们从 Jiayi Weng 的 [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/#zh) 借鉴的 **Heuristic Learning**。看它怎么失败，提出解释，直接改策略代码，在相同条件下再试，最后换一批机器检验。这是一次开发对照，各版都复用了从原版模型拟合的反馈。

## 试跑 Microduck HD1910

安装 [Git](https://git-scm.com/downloads) 和 [uv](https://docs.astral.sh/uv/getting-started/installation/)。参考环境为 Windows x64、Python 3.12.9、MuJoCo 4.2.0。首次运行会下载锁定的依赖并编译 C 源码。默认仿真只用 CPU，无需机器人、GPU、ONNX 或其他项目。

```sh
git clone --depth 1 https://github.com/DesertsP/microduck_hl.git
cd microduck_hl
uv run --project repro --locked python -m repro --require-pass
```

标称机先站 1 秒，按 0.20 m/s 指令走 4 秒，再用 2 秒收步。Windows x64 参考结果为 `results.code.success = true`，350 帧，前移约 49.9 cm，停距约 12.8 mm。指令速度与实际速度要分开看。

| 在仓库根目录试一试 | 命令 |
|---|---|
| 在浏览器逐个看 13 项标称演示及翻滚对照 | `uv run --project repro --locked --extra video python -m repro.gallery`，打开输出的 `index.html` |
| 半速观看左脚踢球 | `uv run --project repro --locked python -m repro --task kick_left --view --rate 0.5` |
| 观看前倒自主起身 | `uv run --project repro --locked python -m repro --task rise_front --view` |
| 在桌面窗口看原地换向 | `uv run --project repro --locked python -m repro --task pivot --view` |
| 在地面与延迟扰动下走 10 米 | `uv run --project repro --locked python -m repro --task long --speed 0.16 --seed 73 --family 3` |
| 重算一次已记录的仿真跌倒 | `uv run --project repro --locked python -m repro --case r004852` |
| 精确复核 11 个成败案例 | `uv run --project repro --locked python -m repro.check --extended --exact` |

[独立入口](repro/README.md)覆盖站立、直行、起停、14 项全向任务、八个技能、承重坐姿起立和四向起身。连续手柄压力测试和完整的 `robotd` 另行评估。Windows x64 参考环境的 11/11 条轨迹摘要与判定一致，包括两次跌倒。WSL Ubuntu 24.04 判定一致 9/11，摘要一致 0/11，两次跌倒都未复现。

**动作演示与复验。** Windows 标称机上 13 项演示中有 12 项通过。前滚翻约 272° 后没能站稳，回放页另列同一版本在指定工况 `r023296` 完成约 360° 的片段。对 9,216 个技能试验和 10,240 个起身试验逐例复算，轨迹摘要、判定和可比指标均与原记录一致，其中包含原始失败。

可选对照需要自行取得授权的 [velstand 模型](assets.lock.json)。基准单独运行，先核验模型摘要。

```sh
uv run --project repro --locked --extra baseline python -m repro --case r000000 --model /path/to/policy.onnx
```

## 首轮仿真通过了什么？

[12 小时实验](docs/night-01.md)只冻结了一套控制器。正式 V1 盲测共 95 组、37,376 个场景，含对照共 89,600 条策略评测。主速度与耐久任务逐项要求 **通过率 ≥99%、每族 ≥98%、硬失败为零**。下表只列严格通过数，提前终止也计入分母。

| 每项每策略 1,024 次 | 纯代码 | velstand 导出 | velstand 执行 |
|---|---:|---:|---:|
| 短测 0.12 m/s（补充） | 1,024 | 217 | 327 |
| 短测 0.16 m/s | 1,024 | 118 | 454 |
| 短测 0.20 m/s | 1,024 | 36 | 274 |
| 600 秒受扰站立 | 819 | 24 | 35 |
| 10 m · 0.16 m/s | 848 | 0 | 0 |
| 10 m · 0.20 m/s | 891 | 0 | 0 |
| 50 次连续起停 | 304 | 0 | 2 |

- **短测过关，四项耐久都没过。** 短测前进量下限是指令积分的 40%。两档主速度的停距 P95 比导出基线减少 15.37% 和 15.15%，低于 20% 的超越目标。10 m 全程最大绝对横偏按 50 cm 正式计分，改用 30 cm 进阶目标分别通过 597、646 次。
- **跌倒和任务失败分开看。** 七项共 7,168 次，代码跌倒 9 次，两种原版各 0 次。原版仍有目标越界、距离不足等失败。两套基准使用同一模型和倍率 1，头腿滤波分别为 1/1 和 0.5/0.7。详见[配对统计](experiment01/evidence/official01_walk.md)和[失败记录](experiment01/FAILURES.md)。
- **全向 8/14 项达标，四向已倒地恢复 3,048/3,072 次成功。** 起身依赖外部净空确认和许可。其余八项技能只有 `crouch` 和 `idle_chest` 达到自身仿真门槛，两者都缺同条件原版。`ground_pick` 只测触达，未证实抓取。[逐动作来源与结果](docs/POLICY_PROVENANCE.md)
- **没有冻结版真机成功率。** [早期现场片段](experiment01/P0.md)来自另一版本。[V2](experiment01/V2_COMPARISON.md)仅重算原数据。[揭盲后研究版 8](experiment01/RESCUE.md)在另 192 台机器上跌倒 57 次，冻结版 52 次，未采纳。三者均不改变 V1 结论。[迁移证据](docs/sim2real.md)不足以支持真机试走。

## 怎样才算实现最终目标？

| 原则 | 我们如何检验 |
|---|---|
| **Code-only policy · 纯代码策略** | 从传感器到关节目标，包含 SDK、状态估计、切换和保护，逐层核对源码与常量。移除推理库和模型，控制器仍须独立运行。 |
| **0 NN · 零神经网络** | 策略设计、参数生成、选版和运行均独立于神经网络策略。禁用教师示范、蒸馏、继承的拟合表和网络兜底。LLM 只参与研发，不生成逐帧动作。 |
| **0 RL · 零强化学习** | 不用在线或离线强化学习训练策略或价值函数。可以优化显式控制律的增益、时序与轨迹，公开目标和更新方法。 |
| **Heuristic Learning · 启发式学习** | 留下失败回放、假设、代码差异、配对结果和新机器复核，记录每次保留或放弃改动的原因。 |

按[项目原则](docs/PRINCIPLES.md)，先独立开发并冻结，再让原版参加隔离对照。没有同类 ONNX 的新动作，事先定义可测效果、失败条件和恢复要求，单独报告。例如，若要声称踢球力度可调，就要让同一台机器在相同球位下踢出两档可区分的球速，并且两次都能站稳。首轮行走、坐立、翻滚用过原版模型提供的示范动作，左右踢球也复用了来自教师的平衡反馈。首轮还没有实现完整目标。

## 复核与许可

- [首轮任务书](CHALLENGE.current.md) · [研究路线](docs/plan.md) · [评分细则](docs/acceptance.current.md) · [LLM 使用记录](docs/LLM_USAGE.md)
- [早期探索](docs/references.md#m0-开发记录) · [开发版控制原理](docs/controller.md) · [进度](experiment01/PROGRESS.md) · [里程碑](experiment01/MILESTONES.md) · [实验登记](experiment01/EXPERIMENT_REGISTRY.csv) · [优化日志](experiment01/OPTIMIZATION_LOG.md) · [版本谱系](experiment01/CONTROLLER_EVOLUTION.md) · [离线交互页](experiment01/REVIEW.html)
- [开跑前任务书](CHALLENGE.md)与[原验收条文](docs/acceptance.md)保留冻结时的措辞。分支 `experiment/night01`，候选 `331cdb0`，[冻结](experiment01/FROZEN.json)标签 `night01/frozen`（`04378a3`），正式结果 `fd575d4`。上面的浅克隆可用 `git fetch --unshallow --tags` 补齐历史，再按[归档说明](experiment01/REPRODUCE.md)核验。Git 保存部分回放，完整原始轨迹留在本地。
- 原创内容采用 [MIT + NO CLAUDE（MITNC-1.0）](LICENSE)，许可限制特定使用主体，按源码可见项目说明。第三方代码与机器人几何另有许可，见 [NOTICE](NOTICE) 和[参考来源](docs/references.md)。
