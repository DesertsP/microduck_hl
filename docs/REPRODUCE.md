# 复现与核对 · Reproduction

[中文首页](../README.md) · [English overview](../README.en.md) · [文档索引](INDEX.md)

以下命令从仓库根目录运行。首次运行需要 Git、uv 和网络安装锁定依赖。默认仿真使用 CPU，无需真机或 ONNX。研究档案中的命令另有依赖。

Run from the repository root. The first run installs locked dependencies and compiles the C policy. The default CPU demo needs no robot or neural network. Research scripts may require additional local dependencies.

## 仿真与视频 · Simulation and video

```sh
uv run --locked python -m sim --require-pass
uv run --locked python -m sim --list
uv run --locked python -m sim --task long --speed 0.16 --seed 73 --family 3
uv run --locked --extra video python -m sim.gallery
uv run --locked --extra video python -m sim --task rise_left --video runs/rise_left.mp4
uv run --locked --extra video python -m sim.montage runs/panels
uv run --locked --extra video python -m sim.preview walk.gif
```

视频需要 OpenGL 和新的输出路径。生成离线回放页后打开输出的 `index.html`。详见[仿真选项](../sim/README.md)与[重建动图](../sim/ACTIONS.md#重建首页动图)。旧文档里的 `repro` 项目路径及模块名现为 `sim`。

Video rendering requires OpenGL and a fresh output path. Open the generated gallery’s `index.html` locally.

## 直行反例 · Replaying a failure

```sh
uv run --locked python -m sim --case r004096 --require-exact
uv run --locked python -m sim --case r004852 --require-exact
```

[直行对照](../README.md#直行对照)中，第一例通过，第二例跌倒。参考环境下两条命令都应正常退出。不同平台查看 `results.code.reference` 中的 `same_trajectory` 与 `same_verdict`。

The first case passes and the second falls. Both commands should succeed on the reference platform. `--require-exact` checks the archived trajectory and verdict. Use `--require-pass` to require task success.

## 批量复核 · Batch verification

```sh
uv run --locked python -m sim.check --extended --exact
uv run --locked python -m sim.action_check --extended --exact
uv run --locked python -m sim.action_check --all --exact
```

三条命令分别核对 11 个步态案例、148 个动作与起身案例和全部 19,456 个动作与起身案例。历史抽查中，Windows x64、Python 3.12.9、MuJoCo 4.2.0 的步态摘要与判定均为 11/11。WSL Ubuntu 24.04 的判定一致 9/11，摘要一致 0/11。详见[环境记录](../sim/README.md#复现验证记录)和[动作复核](../sim/ACTIONS.md)。

The commands cover 11 walking cases, 148 skill and recovery cases, then all 19,456 skill and recovery cases. Historical results matched exactly on the Windows reference build. WSL reproduced 9 of 11 walking verdicts and none of the trajectory hashes.

## 可选模型对照 · Optional baseline

仅适用于无画面的步态测试。使用本地已有授权的 velstand 模型，程序按[模型清单](../assets.lock.json)校验。Use a locally authorized velstand model for headless walking comparisons.

```sh
uv run --locked --extra baseline python -m sim --case r000000 --model /path/to/policy.onnx
```

## 研究档案 · Research archives

首轮历史分支 `experiment/night01`，候选 `331cdb0`，冻结标签 `night01/frozen`（`04378a3`），正式结果 `fd575d4`。浅克隆可执行 `git fetch --unshallow --tags` 补齐历史。Git 收录精选回放与汇总，部分大文件仅在本地保留。见[归档说明](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPRODUCE.md)。

Use the project research environment for the last two checks. G37 verification needs a full clone with tags. The archives include selected replays and summaries. Some large files remain local.

| 目标 / Scope | 检查命令 / Check |
|---|---|
| [共享策略 / Frozen policy](../policies/README.md) | `python -I -S policies/verify.py` |
| [行走与后退 / Walking](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/v2/g37/README.md) | `python -B -m v2.g37.ledger` |
| [坐姿站起 / Sit-to-stand](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/sit/V6.md) | `python -B -m sit.audit6` |

## Fusion 离线归档 · Offline verification

在仓库根目录用 Python 3.12 执行。前两条只需标准库，第二条向新目录导出两份独立编译的 C 源码。第三条需要 NumPy，复核候选排名、事件口径和正式成绩。

```powershell
python -I -B fusion/portable.py
python -I -B fusion/portable.py --extract local/fusion-export
python -B -m fusion.check
```

[核验说明](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/README.md) · [研究记录](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/RECORD.md) · [验收报告](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REPORT.md)

The first two commands verify the archive and extract the frozen C sources with Python 3.12 alone. The third checks the rankings and recomputes the results with NumPy. Open the [dashboard](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/dashboard.html) and [replay](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/replay.html) locally in a recent browser. Running the original simulations requires the local assets described in the study.
