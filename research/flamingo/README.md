# Flamingo · 金鸡独立

这项离线研究让 Microduck 把重量移到左脚，右脚保持约 3 cm 净空，持续两秒后回到双脚站立。三个版本都在 50 Hz 下用 C 计算关节目标。V1 使用离线教师轨迹，V2 和 V3 在运行时根据机载观测调整动作。仿真器独立测量足底接触和净空。

[实验报告](REPORT.md) · [版本和取舍](PROGRESS.md) · [项目索引](../docs/INDEX.md)

![同一台标称虚拟机器人在左侧短抬脚，右侧保持单脚站立](../docs/sim/flamingo.gif)

图中上方显示右脚净空，下方显示本次动作中净空保持在 25–35 mm 内的最长连续时间。左右均为标称机，使用相同机位和实际仿真时间。每个版本在各自的仿真中从同一初态开始。

## 从仓库根目录复现

使用 [sim](../sim/README.md) 的锁定环境。默认命令重新编译三个独立控制器并输出每个版本的标称测量值和轨迹摘要。所有命令只在本机运行，无需连接机器人或下载模型。

```sh
uv run --project sim --locked python -m flamingo.evaluate
uv run --project sim --locked python -m unittest flamingo.test_evaluate
uv run --project sim --locked --extra video python -m flamingo.render local/flamingo.gif
```

渲染需要可用的 MuJoCo 图形上下文，输出路径须为新文件。回放使用仓库的 [C 编译器入口](../sim/native.py) 和 [仿真模型](../sim/frozen_env.py)。生成的本机库放在忽略跟踪的编译缓存中。

在原记录的 Windows x64、TinyCC 和锁定仿真环境中可逐条核对。以下命令将 50 Hz 全轨迹的 SHA-256 及共同评分字段与档案比较。有差异就退出，不更新档案。跨平台浮点结果可能不同，去掉 `--check` 可查看当地测量值。

```sh
uv run --project sim --locked python -m flamingo.evaluate --check
uv run --project sim --locked python -m flamingo.evaluate --suite v2-previous --check
uv run --project sim --locked python -m flamingo.evaluate --suite v2-heldout --check
uv run --project sim --locked python -m flamingo.evaluate --suite v3-previous --check
uv run --project sim --locked python -m flamingo.evaluate --suite v3-heldout --check
```

## 代码入口

| 版本 | 控制器与参数 | 证据 |
|---|---|---|
| V1 高抬腿 | [轨迹插值](v1/cycle.c) · [42 个关键帧与反馈系数](v1/parameters.json) | [早期对照](v1/metrics.json) |
| V2 短抬脚 | [分段移重和动态落脚](v2/flamingo_02.c) | [V1 与 V2 配对](v2/metrics.json) |
| V3 单脚站立 | [持续支撑和落地反馈](v3/flamingo_03.c) | [V2 与 V3 配对](v3/metrics.json) |

[评测程序](evaluate.py) 将每个版本分别与原封不动的 [night01_main](../policies/night01_main/controller.c) 编译到同一编译单元，复用其保护逻辑。每个回合从空状态开始，V2 和 V3 的动作在第 50 帧启动，之后交还基础控制器。这个一次性研究接口没有注册到默认动作、按键、服务或真机部署。

**English.** Run the commands above from the repository root. The GIF compares a brief lift with a two-second single-support target. The evaluator uses the shared simulation environment and emits one JSON record per replay. No neural runtime is required. The controllers are offline experiments. See the [report](REPORT.md) for paired falls, joint margins and limitations.
