# Fusion 离线校验基准（`benchmarks/`）

本目录保存 Fusion 策略与监管层的轻量化离线参考真值（历史首轮 V1 研究基准完整封存于只读标签 [`archive/dual-policy-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/dual-policy-20270102) 与 [`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/research-20270102)）。

| 文件 | 内容 | 校验入口 |
|---|---|---|
| [fusion_supervisor_m02.json.gz](fusion_supervisor_m02.json.gz) | `fusion_v1` + m02 实时指令监管 13 类任务 × 4 策略闭环真值（TinyCC） | `uv run python -m sim.check --extended --exact` |
| [fusion_rise_damping_m03.json.gz](fusion_rise_damping_m03.json.gz) | `fusion_v1` + m02/m03 起身阻尼 960 组四方配对真值（WSL Zig CC） | `tests/test_supervisor_bench.py` / [real/reports/BRAKE.md](../real/reports/BRAKE.md) |
| [fusion_field_m02_m03.json](fusion_field_m02_m03.json) | 真机 m02 vs m03 实测起身窗口与末段遥测真值 | `python -I -B -S real/field_compare.py --check` |
