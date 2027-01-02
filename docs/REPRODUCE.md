# 复现与核对 · Reproduction (Pure Fusion)

[中文首页](../README.md) · [English overview](../README.en.md) · [文档索引](INDEX.md) · [架构指南](ARCHITECTURE.md)

以下命令均从仓库根目录运行。首次运行需要 Git、uv 与网络以安装锁定依赖。全部默认校验与仿真仅需 CPU，无需真机、GPU 或私有 ONNX 模型。

Run from the repository root. The first run installs locked dependencies and compiles the C policy. All default checks and simulations are CPU-only with no robot or ONNX model required.

## 1. 策略哈希与仓库规范校验 · Frozen policy & hygiene checks (stdlib only)

```sh
python -I -B -S policies/verify.py --list
python -I -B -S tests/repo_hygiene.py
```

## 2. 纯 C Fusion 仿真与回放 · Pure-C simulation & replay

```sh
uv run python -m sim --list
uv run python -m sim --require-pass
uv run python -m sim --variant m03 --task rise --surface mat --seed 124750000 --impulse 0.80
uv run python -m sim --variant m03 --task push_stand --surface mat --seed 2741000 --impulse 0.92
uv run python -m sim --task seat --view
uv run --extra video python -m sim --task rise --surface mat --video runs/fusion_rise.mp4
```

详见[仿真使用指南](../sim/README.md)。视频导出需要 OpenGL 与新的 `.mp4` 输出路径。

## 3. 纯 C 闭环回归与单元测试 · Closed-loop regression & pytest

```sh
# 覆盖全部 13 类任务 × (frozen, manual/m02) = 26 条闭环 + m03 冒烟
uv run python -m sim.check --extended

# Windows x64 + 锁定 TinyCC 参考环境下可加 --exact 要求轨迹与控制日志 SHA-256 逐字节一致
uv run python -m sim.check --extended --exact

# 完整单元测试、风格与静态类型检查
uv run ruff check policies sim tests real/build_overlay.py real/field_compare.py
uv run mypy
uv run pytest -v
```

跨平台（如 Ubuntu Linux + Zig CC）因编译器浮点实现差异，`--extended` 核对判定与状态一致性，不要求与 Windows TinyCC 逐字节相同；板端同版 Zig CC 复测记录见 [BOARD.md](../real/reports/BOARD.md) 与 [BRAKE.md](../real/reports/BRAKE.md)。

## 4. 可选私有资产对照与真机遥测复算 · Optional private baselines & field check

若本机已合法配置私有 ONNX、Q12 只读参考源码与实机录波，可通过环境变量注入后执行完整四方对照与真机窗口复算（详见 [ARCHITECTURE.md](ARCHITECTURE.md#可选外部私有资产环境变量)）：

```sh
# 全部 13 类任务 × 4 角色（ONNX execution, Q12, frozen, manual/m02）= 52 条闭环逐字节对照
uv run --extra baseline python -m sim.check --extended --exact --with-baselines

# 复算真机 m02 / m03 起身窗口并与 benchmarks/fusion_field_m02_m03.json 核对
python -I -B -S real/field_compare.py --check
```

## 5. 历史版本与完整研究归档 · Read-only historical archives

- **双策略完整版（`night01_main`、`real/q09`、148 技能/起身回放与首页 GIF）**：[`archive/dual-policy-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/dual-policy-20270102)
- **全部 15 个阶段性研究原始数据与看板（6,736 文件 / 2.46 GB）**：[`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/research-20270102)

```sh
git checkout archive/dual-policy-20270102
# 或
git checkout archive/research-20270102
```
