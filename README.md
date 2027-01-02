# Microduck-HL · Code Is the Policy

**中文** · [English](README.en.md)　|　[仿真可视化](#仿真可视化) · [策略对比](#纯代码与强化学习策略对比) · [真机进展](#真机实验进展) · [快速开始](#跑一次仿真) · [控制原理](#代码如何控制双足机器人) · [文档索引](docs/INDEX.md)

Microduck-HL 的灵感来自 Jiayi Weng 的文章 [《Beating Neural Nets with Code》](https://trinkle23897.github.io/beating-neural-nets/#zh)。我们把文中的启发式学习（Heuristic Learning）用在双足机器人上，让 AI 根据仿真反馈直接改写运动策略。**在同一只 Microduck 上，纯 C 控制器能否达到甚至超越原版强化学习策略的行走稳定性？**

我们给 AI 编程智能体 [12 小时](docs/night-01.md)。它在 MuJoCo 中观察一只 820 g 的 Microduck HD1910 怎样迈步、转身和收步，自主修改控制器，再换一批虚拟机器人验证。最终策略每 20 毫秒用 [C 代码](policies/night01_main/controller.c)和[常量表](policies/README.md)算出下一帧动作，**运行时无需神经网络、ONNX Runtime 或云端服务**。

## 仿真可视化

![四个固定机位展示后退、左移、原地逆时针转向和向左走弧线](docs/sim/steering.gif)

*上排是后退和左移，下排是原地左转和沿弧线左转。每段都用固定机位记录 4 秒运动指令及随后的收步。上排读数是指令期间沿机身坐标轴累计的位移，下排是航向变化。*

首轮策略的 16 段演示都使用标称机（种子 0）。每格独立仿真，左下角是任务名，右下角是该回合的测量结果。短动作结束后保留末帧。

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

## 纯代码与强化学习策略对比

**短程直行时，纯 C 控制器走得更直、停得更短。七项核心任务中，原版 ONNX 跌倒更少。** 每种策略各跑 7,168 回合，原版跌倒 **0 次**，纯代码跌倒 **9 次**，其中 4 次发生在 10 米直行，5 次发生在连续起停。

下表聚焦 **0.20 m/s 短程直行**。每种策略在相同的 1,024 个仿真工况下先站 1 秒、前进 4 秒、收步 2 秒。两组在这项测试中均未跌倒。原版为 velstand ONNX 执行配置，倍率 1，头部和腿部滤波系数分别为 0.5 和 0.7。纯代码为首轮冻结版 `night01_main`。

| 维度 | 指标 | 纯 C | 原版 ONNX |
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

[首轮 V1 正式评分](experiment01/evidence/official01_walk.md)把方向、停稳和请求合规一起考核。本表按 [V2 事后复算](experiment01/V2_COMPARISON.md)分开呈现，并从同批[原始记录](experiment01/checkpoints/formal01/data/official01/stats.jsonl.gz)补算速度和目标变化。没有新增盲测或修改原成绩。

## 真机实验进展

[q08 真机试走](real/Q08.md)中，一台 HD1910 对手柄的前进、后退、横移和转向指令均有响应。三段接管共写入 5,961 帧行走控制。没有外部轨迹或同条件原版实测，无法据此估算速度、里程或跌倒率。

[q09 现场反馈](terrain/FIELD.md)显示，木地板前进较稳，软垫行走、坐起和后退起步仍有跌倒风险。相关问题在[地面适应专项](terrain/README.md)中单独研究。

## 跑一次仿真

默认演示使用首轮冻结的 `night01_main`。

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

[任务与参数](sim/README.md) · [视频导出](sim/ACTIONS.md) · [复算命令与跨平台差异](docs/REPRODUCE.md)

## 代码如何控制双足机器人

[行走控制器](policies/night01_main/controller.c)以 50 Hz 工作。每帧接收 61 维输入，包括重力方向、角速度、关节角和速度、上一帧动作与本帧指令。它估计机身倾倒趋势，处理起步、转向和收步，输出相对 HOME 姿态的 14 个原始动作量。[执行层](experiment01/engine.c#L105-L145)再应用倍率、滤波和关节限位。控制器只能使用机载观测和指令，仿真器保留真实接触状态和注入的延迟用于评测。

### AI 怎样改进一次收步

收到停令时，一只脚可能还在空中。[开发回放](experiment01/SEVEN.md)里，有些机器人双脚已经着地，身体却还在前后摇晃，幅度越来越大。编程智能体尝试用陀螺仪读数[预测短时间后的姿态](policies/night01_main/controller.c#L653-L681)，并与延长步态的方案做了对照。

在相同的 512 台虚拟机器人上，每个版本都运行了 [4,608 次测试](experiment01/PROGRESS.md#1-月-1-日-0239)。向前预测 15 ms 后，**跌倒从 48 次降到 27 次，通过数从 4,412 增至 4,466**。延长步态能把跌倒降至 24 次，却有 355 次刹停不达标。这个对照解释了为什么选版时要同时看平衡和停距。

[优化记录](experiment01/OPTIMIZATION_LOG.md)和[版本谱系](experiment01/CONTROLLER_EVOLUTION.md)保留了这些取舍。上面的数字来自开发对照，正式盲测只评一个预先冻结的版本。

## 按动作查看研究结果

| 研究方向 | 配对仿真结果 | 代码与证据 |
|---|---|---|
| 行走与后退 | G37 + RR01 在 10,552 组测试中比 q09 少跌 37.6%。RR01 比单用 G37 多通过 24 组，未增加跌倒。 | [控制器](v2/g37/original/merged.c) · [联合验收](v2/g37/README.md) · [后退研究](rr/README.md) |
| 坐姿站起与前向制动 | 对照原版 sitstand 与同交接 ONNX，追踪受推后的俯仰速度、双脚承重和交回步行后的稳定性。两轮纯 C 候选保留为离线研究版本。 | [完整坐起](q13/README.md) · [制动机制](brake/MECHANISM.md) · [校准与预测](brake/CALIBRATION.md) |
| **Fusion 全程联合优化** | 4,032 个离线长窗任务中，成功率从 soft 的 72.77% 提升至 **83.58%**。无二次外推时复跌率从 2.84% 降至 0.61%。运动首跌 8/9 档追平或优于 RL，严格续行 87.88%，坐立多跌 14 次。保留原默认控制器。 | [看板](fusion/dashboard.html) · [三方回放](fusion/replay.html) · [盲测报告](fusion/REPORT.md) · [纯 C 导出](fusion/README.md) |
| 运动中抗扰动（上一轮 soft） | 27,216 组配对中，G37 + RR01、纯 C 候选、RL 的跌倒率为 51.95%、24.26%、29.78%。候选 7/9 档达标，最轻两档未过，保留原默认策略。 | [三方看板](advance/dashboard.html) · [独立验收](advance/REPORT.md) · [前期专项](impulse/README.md) |
| 跌后起身与续行（上一轮 soft） | 365 组共同跌倒中，候选和 RL 站起中位耗时为 3.90 和 1.52 秒，实际续行 352 和 295 次。候选在起身中收到停止信号会中断恢复。 | [全程回放](advance/journey.html) · [长窗对照](advance/LONG.md) · [专项入口](advance/README.md) |
| 坐姿站起 | 2,688 组测试中，V5、V6 和原版 ONNX 分别跌倒 149、133 和 39 次。V6 完成率为 93.86%，ONNX 为 91.26%。 | [控制器](sit/confirm6/assist.c) · [配对验证](sit/V6.md) · [研究记录](sit/PROGRESS.md) |

相对 q09，合并版在软垫 10 米测试中仍有[两次新增跌倒](v2/g37/original/replays.csv)。行走评测沿用 q09 坐起。V6 单独验证，两项成绩不能合并为整机验收结论。

## 目前的局限

[首轮正式报告](experiment01/REPORT.md)中，两个主速度的短测均通过，四项耐久测试均未达到[正式门槛](docs/acceptance.current.md)。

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

## 复核与许可

[文档与版本索引](docs/INDEX.md) · [评测与复现](docs/REPRODUCE.md) · [策略来源](docs/POLICY_PROVENANCE.md) · [真机适配](real/README.md)

原创内容采用 [MIT + NO CLAUDE（MITNC-1.0）](LICENSE)，许可限制特定使用主体，按源码可见项目说明。第三方代码与机器人几何另有许可，见 [NOTICE](NOTICE) 和[参考来源](docs/references.md)。
