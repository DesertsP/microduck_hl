# 离线校验基准数据（`benchmarks/`）

本目录保存轻量化、可离线核对的权威参考真值（由历史归档标签 [`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/research-20270102) 中的全量实验结果无损提取或压缩）。

| 文件 | 对应策略 / 场景 | 校验入口 |
|---|---|---|
| [readme_summary.json](readme_summary.json) | 首页对比表全部 6 项核心统计汇总 | `python -I -B -S docs/check_readme.py` |
| [night01_sim_cases.json.gz](night01_sim_cases.json.gz) | `night01_main` 11 例步行/耐力 + 148 例技能/起身 + `r023296` 参考真值 | `uv run python -m sim.check_walk --extended --exact` / `sim.check_skills --extended --exact` |
| [fusion_supervisor_m02.json.gz](fusion_supervisor_m02.json.gz) | `fusion_v1` + m02 指令监管 13 类任务 × 4 策略（TinyCC 闭环对照） | `tests/test_supervisor_bench.py` |
| [fusion_rise_damping_m03.json.gz](fusion_rise_damping_m03.json.gz) | `fusion_v1` + m02/m03 起身阻尼 960 组四方对照（WSL Zig CC） | `tests/test_supervisor_bench.py` / [real/fusion/BRAKE.md](../real/fusion/BRAKE.md) |
| [fusion_field_m02_m03.json](fusion_field_m02_m03.json) | 真机 m02 vs m03 实测后仰窗口与末段遥测真值 | `python -I -B -S real/fusion/field_compare.py --check` |
