# 独立 MuJoCo 仿真（Pure Fusion）

[项目首页](../README.md) · [架构指南](../docs/ARCHITECTURE.md) · [复现与核对](../docs/REPRODUCE.md) · [策略与监管层](../policies/README.md)

在仓库根目录运行。经过验证的参考环境为 Windows x64、CPython 3.12.9、uv、MuJoCo 4.2.0、NumPy 2.5.5。仿真仅使用 CPU，**默认 100% 纯 C 运行 Fusion v1**，不需要 GPU、真实机器人、设备密码或私有 ONNX 模型。

## 快速运行与 3D / 视频回放

```sh
# 列出支持的变体、14 类任务与地面模型
uv run python -m sim --list

# 默认：Fusion m03 在木地板（wood）以 50 Hz 指令执行标称步行
uv run python -m sim --require-pass

# 指定变体（m03 / m02 / frozen）、任务、地面（wood / mat 等）、随机种子与推力冲量
uv run python -m sim --variant m03 --task rise --surface mat --seed 124750000 --impulse 0.80
uv run python -m sim --variant m03 --task push_stand --surface mat --seed 2741000 --impulse 0.92
uv run python -m sim --variant m02 --task seat --surface wood --seed 0 --require-pass

# 图形桌面 3D 交互回放或导出 H.264 MP4 视频
uv run python -m sim --task rise --surface mat --view
uv run --extra video python -m sim --task seat --video runs/fusion_seat.mp4 --rate 1.0
```

`--view` 需要图形桌面，仿真结束后按 50 Hz（可配合 `--rate 0.25|0.5|1.0|2.0`）循环播放实际关节与机身状态；默认无窗口。`--video` 需传入尚未存在的 `.mp4` 路径并安装 `video` 附加依赖。

## 可选变体、任务与地面

| 开关 | 可选值 | 说明 |
|---|---|---|
| `--variant` | `m03`（默认）、`m02`、`frozen` | `m03` = 指令监管 + 起身末段 95 ms 俯仰阻尼；`m02` = 源无关实时指令监管；`frozen` = 冻结 Fusion 基线 |
| `--task` | `steady`, `reverse`, `turn`, `stop`, `loss`, `owner`, `jitter`, `cycles`, `push`, `rise`, `seat`, `denied`, `revoke`, `push_stand` | 覆盖常规直行、前后换向、转弯、停止/断连/换人重启、网络抖动、100 轮快速推松、轻推抗扰、强推起身续行、坐立交接、拒绝/撤销许可保护与原地受推起身 |
| `--surface` | `wood`（默认）、`mat` 及 `sim/rollouts/terrain.py` 中定义的地面接触模型 | 模拟刚性木地板与可压缩软垫接触 |
| `--hz` | `10`, `20`, `25`, `50`（默认）, `100` | 外部实时速度指令流的更新频率 |
| `--seed` | `0`（标称机体）或正整数随机种子 | 确定性生成机体参数扰动、传感噪声与延迟 |
| `--impulse` / `--direction` | 冲量（N·s）与 `0..7` 八个推力方向 | `push` 默认 `0.24 N·s`，`rise`/`denied`/`revoke` 默认 `0.80 N·s`，`push_stand` 默认 `0.92 N·s` |

## 闭环回归验证（`sim.check`）

```sh
# 快速纯 C 回归（4 类代表性任务 × frozen/m02 + m03 冒烟）
uv run python -m sim.check

# 完整纯 C 回归（全部 13 类任务 × frozen/m02 = 26 条闭环 + m03 冒烟）
uv run python -m sim.check --extended

# 在参考 Windows/TinyCC 环境下要求轨迹与控制日志 SHA-256 逐字节一致
uv run python -m sim.check --extended --exact
```

回归基准存放在 [benchmarks/fusion_supervisor_m02.json.gz](../benchmarks/fusion_supervisor_m02.json.gz) 与 [benchmarks/fusion_rise_damping_m03.json.gz](../benchmarks/fusion_rise_damping_m03.json.gz)。每次运行先通过 [policies/verify.py](../policies/verify.py) 校验 `policies/fusion_v1/` 与 `sim/engine/engine.c`、`sim/physics.json`、`assets.lock.json` 的 SHA-256 摘要，随后独立编译并闭环评测。

### 可选四方对照（含本地私有 ONNX 与 Q12 基线）

默认不加载 `onnxruntime`（且测试断言纯 C 模式下进程内零导入）。若本机已合法配置私有模型包与只读 Q12 源码，可通过环境变量（`MICRODUCK_LOCAL_DIR`、`MICRODUCK_SITSTAND_ONNX`、`MICRODUCK_Q12_WALK_C`）启用完整 4 角色对照：

```sh
uv run --extra baseline python -m sim.check --extended --exact --with-baselines
```

## 模块组成与编译器说明

- [engine/engine.c](engine/engine.c)：冻结的 MuJoCo C 步进、M6 驱动与接触引擎（由 `policies/fusion_v1/manifest.json` 锁定哈希）。
- [physics/](physics/)：MuJoCo 模型装载、61 维观测构造、M6 物理动力学参考实现与惰性 ONNX 回调封装。
- [rollouts/](rollouts/)：步行与随机化（`walk.py`）、地面接触（`terrain.py`）、全身碰撞仿真（`full_contact.py`）与 Fusion 监管/起身阻尼闭环评测器（`supervisor_bench.py`、`supervisor_bench.c`）。
- [render/](render/)：交互式 3D 查看器（`viewer.py`）与带实时 HUD 叠字的 H.264 视频录制（`video.py`）。
- [maint/export_assets.py](maint/export_assets.py)：维护者专用机器人 XML/STL 与物理常量导出核对脚本。
- **平台与编译器差异**：Windows 使用锁定 `triton-windows` 中的 TinyCC（SHA-256 锁定），Linux 使用 Zig 0.14.1（`ziglang`）。跨平台与跨编译器的浮点实现差异会改变轨迹哈希，长回合极少数边界工况可能改变结局；跨平台检查请使用 `--extended`（校验判定与状态一致性），参考 Windows/TinyCC 环境或板端同版 Zig CC 对照可加 `--exact`。详见 [BOARD.md](../real/reports/BOARD.md)。

> 首轮 `night01_main` 的 17,920 步行与 148 技能/起身回放入口（`sim.check_walk` / `sim.check_skills` / 对比 GIF）已冻结保存在只读标签 [`archive/dual-policy-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/dual-policy-20270102)。
