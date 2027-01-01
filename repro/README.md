# 独立 MuJoCo 仿真

在仓库根目录运行。经过验证的环境为 Windows x64、CPython 3.12.9、uv 0.8.3、MuJoCo 4.2.0、NumPy 2.5.5。第一次运行需要联网安装锁定的依赖。仿真只用 CPU，不需要 GPU、真实机器人、设备密码、本地模型包或其他仓库。

```sh
uv run --project repro --locked python -m repro --require-pass
uv run --project repro --locked python -m repro --task left --seed 73 --family 1
uv run --project repro --locked python -m repro --task long --speed 0.16 --seed 73 --family 3
uv run --project repro --locked python -m repro --task pivot --view
```

第一条是 7 秒短测。机器人先静止 1 秒，以 0.20 m/s 的机身速度指令行走 4 秒，再用 2 秒收步。输出 JSON 中 `dx`、`dy`、`stop`、`slip` 单位为米，`tilt`、`yaw` 为度，`ticks` 每帧 20 ms。`errors` 为任务失败，`hard` 为硬失败。状态为失败时默认仍输出证据、正常退出。要将纯代码未过任务视为非零退出码，请加 `--require-pass`。

`--view` 需要本地图形桌面。仿真结束后以 50 Hz 循环播放本次计算出的实际关节和机身状态，关闭窗口返回。默认无窗口。无需图形界面的服务器和自动验证请省略它。新轨迹只在内存中使用。

## 选择任务和工况

| 参数 | 含义 |
|---|---|
| `--task short` / `long` | 短程或 10 m 跨地面。可选速度 0.12、0.16、0.20 m/s，首夜正式长测只有后两档 |
| `--task stand` / `cycle` | 10 分钟受扰站立或 50 次起停 |
| 单段全向 | `forward back left right ccw cw arcL arcR mixL mixR`，每次选一个 |
| 多段全向 | `reverse lateral pivot blend`，每次选一个 |
| `--seed 0` | 标称机器。核心任务仍使用原脚本的确定性传感噪声 |
| `--seed N --family F` | 正整数种子。F 为 0 常规、1 不对称、2 载荷供电、3 地面时延。所有输入由本地确定性生成器产生 |

运行 `uv run --project repro --locked python -m repro --help` 可列出开关。该入口覆盖 walk、静止与起停。独立技能、四向起身、手柄连续压力测试和完整 robotd 未接入此入口。

## 重算指定场景

```sh
uv run --project repro --locked python -m repro --case r000000 --require-exact
uv run --project repro --locked python -m repro --case r004852 --require-exact
uv run --project repro --locked python -m repro.check --extended --exact
```

使用随仓库提供的正式 design.json.gz 重建场景。控制器每帧只能读取机载观测和指令。仿真结束后才从 stats.jsonl.gz 读取参考结果。第一个案例应成功，第二个应在第 241 帧结束并记录 fall。二者均可精确复现。`--require-exact` 比较整条 96 列状态矩阵的 SHA-256，以及成功标志、任务和硬失败原因。它与 `--require-pass` 独立。10 m 正式 0.50 m 和进阶 0.30 m 横偏判据用 [原修订程序](../night01/revision.py) 分别计分。

短验证选择 6 个案例，扩展验证增加长站、两档直行、连续起停和一次到达后跌倒，共 11 个案例。覆盖到的场景可以复核本地构建。全部正式 walk 输入共有 17,920 个，编号从 r000000 到 r017919。扩展验证没有重跑全部 17,920 个场景，不改变正式成绩。

## 可选的同条件基准

默认不安装 ONNX Runtime。若你已有合法取得的原始 velstand，指定模型路径即可同时评估导出设置和执行设置。必须与 [资产锁](../assets.lock.json) 中 model/policy.onnx 的 SHA-256 一致，程序先验摘要再加载。不得将模型放进版本控制。

```sh
uv run --project repro --locked --extra baseline python -m repro --case r000000 --model /path/to/policy.onnx
uv run --project repro --locked --extra baseline python -m repro.check --model /path/to/policy.onnx --exact
```

倍率都为 1。导出设置头腿滤波为 1/1，执行设置 0.5/0.7。三组分别重置到同一随机化个体。基准只单独跑对照，没有接管纯代码控制。未持有模型时可以直接查 [逐项对照表](../night01/evidence/official01_walk.md)。

## 从哪里来的

- [环境同步脚本](sync.py) 从原 lab/world.py、night01/simulator.py 和 night01/omni.py 取出环境构造、随机化与全向评分函数，改用仓库内的物理参数、可移植编译器和独立回合。原研究调度器及其截止保护保持原样。运行 `uv run --project repro --locked python repro/sync.py` 检查生成文件。只有维护者需要 `--write`。
- [驱动与接触](../night01/engine.c)、[冻结策略](../night01/release/night01_main/controller.c)、[常量](../night01/release/night01_main/manifest.json) 和 [计分](../night01/score.py) 直接使用已登记版本。控制器常量以 little-endian float64 保存，运行前校验文件、表结构、关节顺序、质量和 MuJoCo 内存布局。
- [资产导出工具](export_assets.py) 只用于维护。它核对锁定的上游目录和原合约摘要，复制 38 个网格及 2 个 XML，提取关节顺序、home、限位、刚体惯量和驱动数值。完整合约与原模型不随仓库分发。上游来源与限制见 [NOTICE](../NOTICE)。
- Windows 通过锁定的 triton-windows 软件包取得 TinyCC，只执行其中的 CPU 编译工具。tcc.exe 必须与首夜冻结清单摘要一致。其他平台尝试 Zig 0.14.1，尚未在本次环境验证。编译器与平台的浮点差异可能改变哈希，长回合甚至可能改变结局。跨平台先检查 `same_verdict`，不得将不同轨迹称为逐字节一致。
- 首次安装后可以加 `--offline`，例如 `uv run --project repro --locked --offline python -m repro`。本地缓存位于 repro/.venv 和 repro/.build。若缺少已归档的设计和统计文件，请用完整检出。只看默认仿真不需要下载历史轨迹。

本入口不写入正式成果目录，也不连接设备。硬件接口与真机验证不在范围内。
