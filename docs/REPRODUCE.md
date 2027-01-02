# 复现与核对 · Reproduction

[中文首页](../README.md) · [English overview](../README.en.md) · [文档索引](INDEX.md) · [架构指南](ARCHITECTURE.md)

以下命令从仓库根目录运行。首次运行需要 Git、uv 和网络安装锁定依赖。默认仿真使用 CPU，无需真机或 ONNX。

Run from the repository root. The first run installs locked dependencies and compiles the C policy. The default CPU demo needs no robot or neural network.

## 策略校验与仓库体检 · Frozen policy & hygiene checks (stdlib only)

```sh
python -I -B -S policies/verify.py --list
python -I -B -S docs/check_readme.py
python -I -B -S tests/repo_hygiene.py
```

## 仿真与视频 · Simulation and video

```sh
uv run --locked python -m sim --require-pass
uv run --locked python -m sim --list
uv run --locked python -m sim --task long --speed 0.16 --seed 73 --family 3
uv run --locked --extra video python -m sim.render.gallery
uv run --locked --extra video python -m sim --task rise_left --video runs/rise_left.mp4
uv run --locked --extra video python -m sim.render.montage runs/panels
uv run --locked --extra video python -m sim.render.walk_gif runs/walk.gif
```

视频需要 OpenGL 和新的输出路径。生成离线回放页后打开输出的 `index.html`。详见[仿真选项](../sim/README.md)与[重建动图](../sim/ACTIONS.md#重建首页动图)。

## 直行反例 · Replaying a failure

```sh
uv run --locked python -m sim --case r004096 --require-exact
uv run --locked python -m sim --case r004852 --require-exact
```

[直行对照](../README.md#直行对照)中，第一例通过，第二例跌倒。参考环境下两条命令都应正常退出。不同平台查看 `results.code.reference` 中的 `same_trajectory` 与 `same_verdict`。

## 批量复核 · Batch verification

```sh
uv run --locked python -m sim.check_walk --extended --exact
uv run --locked python -m sim.check_skills --extended --exact --jobs 4
uv run pytest -v
```

两条仿真检查分别核对 11 个步态/耐力案例和全部 148 个技能与四向起身案例（覆盖全部 137 个组合及 11 个已知失败例）。历史抽查中，Windows x64、Python 3.12.9、MuJoCo 4.2.0 的步态与动作摘要均为 100% 一致；WSL Ubuntu 24.04 的步态判定一致 9/11，摘要一致 0/11。详见[环境记录](../sim/README.md#复现验证记录)和[动作复核](../sim/ACTIONS.md)。

## 可选模型对照 · Optional baseline

仅适用于无画面的步态测试。使用本地已有授权的 velstand 模型，程序按[模型清单](../assets.lock.json)校验：

```sh
uv run --locked --extra baseline python -m sim --case r000000 --model /path/to/policy.onnx
uv run --locked --extra baseline python -m sim.check_walk --extended --exact --model /path/to/policy.onnx
```

## 历史研究完整归档 · Full historical research archive

全量 15 个历史研究目录（包含 `experiment01` 19,456 全量动作样本、`v2/g37` 账本、`sit/V6` 审计与 `fusion` 离线看板）已无损固化在只读 Git 标签 [`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/research-20270102) 中。如需复核原始阶段性研究脚本，请先在独立工作目录检出该标签：

```sh
git checkout archive/research-20270102
```

在线查阅归档报告：[首轮归档说明](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPRODUCE.md) · [G37](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/v2/g37/README.md) · [坐姿站起 V6](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/sit/V6.md) · [Fusion 核验与报告](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REPORT.md)。
