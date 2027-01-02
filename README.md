# Microduck-HL · Pure Fusion Edition

**中文** · [English](README.en.md)　|　[真机进展](#真机实验进展) · [核心成绩](#fusion-仿真与真机验证) · [快速开始](#快速开始) · [架构分层](#仓库架构) · [文档索引](docs/INDEX.md)

**用可读、可验证的纯 C 代码直接控制双足机器人行走、抗推、坐立与跌倒恢复。** 受 Jiayi Weng 的[《Beating Neural Nets with Code》](https://trinkle23897.github.io/beating-neural-nets/#zh)启发，Microduck-HL 面向 820 g 的 Microduck（HD1910）双足机器人，以 50 Hz 计算 14 个关节目标位置，运行时**零神经网络、零 ONNX、零外部推理库**。

当前主线已全面切换为 **纯 Fusion 架构（`policies/fusion_v1` + `policies/supervisor`）**：将步行、抗推、护身、四向起身、坐立交接、源无关实时指令监管（m02）与起身末段俯仰阻尼（m03）整合在统一的控制与仿真体系中。首轮 `night01_main` 策略、`real/q09` 服务及 15 个阶段性研究目录已完整归档至只读标签 [`archive/dual-policy-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/dual-policy-20270102) 与 [`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/research-20270102)。

## 真机实验进展

[![Microduck 在软垫上起身和行走](docs/hardware/microduck.webp)](docs/hardware/microduck.mp4)

[▶ 带原声视频（39 秒）](docs/hardware/microduck.mp4)

## Fusion 仿真与真机验证

### 1. Fusion 联合控制离线盲测（Code Policy vs NN Policy）

在 [Fusion 离线盲测](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REPORT.md) 中，Code Policy 与原版神经网络策略同条件配对测试（[同步回放](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/replay.html)）：

| 仿真指标 | 每组回合数 | Fusion Code Policy | NN Policy |
|---|---:|---:|---:|
| 运动中受推，跌倒率 | 27,216 | **23.96%** | 29.73% |
| 相同倒姿起身，成功率及耗时中位数 | 252 | **100%** · 1.41 秒 | 99.60% · 1.38 秒 |
| 跌倒后继续走或转向，成功率 | 717 | **87.87%** | 55.93% |
| 24 秒全程任务，完成率 | 4,032 | **83.58%** | 67.93% |

### 2. 实时指令监管（m02）与起身俯仰阻尼（m03）

面向低频/抖动指令流（10–100 Hz）、停止/断连/换人重启、坐立交接与强推恢复，[policies/supervisor/](policies/supervisor/) 为冻结的 `fusion_v1` 提供源无关 100 ms 租约监管与 m03 95 ms 前瞻起身阻尼。下表为与板端同版 Zig CC 复测（[BOARD.md](real/reports/BOARD.md)）及 960 组起身阻尼四方配对（[BRAKE.md](real/reports/BRAKE.md)）的核心结果：

| 测试套件 | 指标 | ONNX | 冻结 Fusion | Fusion m02 | Fusion m03 |
|---|---|---:|---:|---:|---:|
| 日常指令监管（960 组 · Zig CC） | 任务通过 / 跌倒 / 限位回合 | 821 / 3 / 178 | 361 / 0 / 0 | **857 / 0 / 0** | — |
| 强推恢复（128 组 · 0.80 N·s · Zig CC） | 全程无跌通过 / 跌倒 / 硬失败 | 22 / 106 / 0 | 25 / 75 / 1 | **46 / 82 / 0** | — |
| 起身阻尼独立留出（512 组 · 0.92 N·s） | 最终达标 / 接近直立后再倒 | 509 / 52 | 510 / 47 | 510 / 47 | **512 / 44** |
| 起身阻尼留出动态（500 次跌后起身） | 1.4 s 后仰峰值 / 2 s 最大偏移均值 | — / 67.2 mm | — | 16.6° / 88.4 mm | **13.2° / 79.2 mm** |
| 松杆停车回归（64 组） | 达标（与 m02 逐例一致） | 64 / 64 | 0 / 64 | 64 / 64 | **64 / 64** |

- **ARM64 主板离线回放（`duck-6376`）**：`10,450` 帧跨平台对照，控制状态差异为 `0`，成功输出最大绝对误差 **`4.45×10⁻¹⁶ rad`**（阈值 `10⁻⁶ rad`），撤权 `285` 帧故障拒写完全一致；Python+C 单帧计算耗时中位 **`0.132 ms`**、P99 **`0.361 ms`**、峰值 `3.790 ms`（全部 `< 20 ms`，[BOARD.md](real/reports/BOARD.md)）。
- **实机带载试走与起身观察**：m01 两轮约 300 s 行走（`15,001` / `15,000` 帧）运动倾角中位数 `2.88° / 2.94°`、总线快照 `100%` 完整；m02（`15,000` 帧）对比 m03（`5,158` 帧，因电池脱落中断）的完整 2 s 零速起身窗口中，前 0.4 s 后仰峰值均值由 **`16.40°`**（5 窗，再倒 3/5）降至 **`10.04°`**（2 窗，再倒 1/2）。小样本未配对且仍存在二次失稳，不作为总体真机改善率声明，详见 [FIELD.md](real/reports/FIELD.md) 与 [field_compare.py](real/field_compare.py)。

## 快速开始

安装 [Git](https://git-scm.com/downloads) 和 [uv](https://docs.astral.sh/uv/getting-started/installation/)，在仓库根目录运行。全部默认命令**仅需 CPU、零 ONNX、零真机与私钥**：

```sh
# 1. 安装锁定依赖（含 MuJoCo、C 编译器、测试与可选视频工具）
uv sync --group dev --extra video

# 2. 纯标准库校验冻结 Fusion 策略哈希与仓库规范
python -I -B -S policies/verify.py --list
python -I -B -S tests/repo_hygiene.py

# 3. 跑一次默认 Fusion m03 步行仿真（输出 JSON，退出码反映通过与否）
uv run python -m sim --require-pass

# 4. 图形桌面 3D 回放（软垫受推起身、坐立交接、木地板换向）
uv run python -m sim --task rise --surface mat --view
uv run python -m sim --task seat --view
uv run python -m sim --task reverse --surface wood --view

# 5. 纯 C 闭环回归验证（全部 13 类任务 × frozen/m02 + m03 冒烟，--exact 校验逐字节轨迹哈希）
uv run python -m sim.check --extended --exact
```

完整仿真参数、视频导出与可选私密 ONNX/Q12 四方对照见 [sim/README.md](sim/README.md) 与 [docs/REPRODUCE.md](docs/REPRODUCE.md)。

## 仓库架构

仓库按职责严格划分为 6 个工程目录 + 1 个第三方许可证目录（`third_party/`），依赖单向无环，**`sim/` 与 `real/` 零交叉导入**：

```text
policies/     100% 标准库 · 冻结 Fusion v1 策略（walk/sit/constants）+ 源无关 C11 指令监管与起身阻尼
sim/          离线 MuJoCo 仿真、冻结 C 加速引擎（engine.c）、地形/全身碰撞/闭环基准与 3D/MP4 渲染
real/         100% 标准库 · Fusion m02/m03 robotd 服务源码叠加器、实机遥测复算与现场报告
benchmarks/   轻量化校验真值（m02 闭环、m03 起身阻尼、实机窗口对比）
tests/        pytest 回归测试套件与纯标准库仓库规范检查
docs/         架构、复现、设计原则、Sim2Real 边界与真机视频
third_party/  BAM-LICENSE.txt（冻结 sim/engine/engine.c 引用）
```

控制原理与 C11 接口细节见 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) 与 [policies/README.md](policies/README.md)。

## 文档、历史归档与许可

- **当前文档**：[文档索引](docs/INDEX.md) · [项目架构](docs/ARCHITECTURE.md) · [复现指南](docs/REPRODUCE.md) · [项目原则](docs/PRINCIPLES.md) · [Sim2Real 边界](docs/sim2real.md) · [真机部署与实测](real/README.md)
- **历史只读归档**：
  - 双策略完整架构（含 `night01_main`、`real/q09`、148 技能/起身回放与首轮 GIF）：[`archive/dual-policy-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/dual-policy-20270102)
  - 早期 15 个阶段性研究全量数据与看板（6,736 文件 / 2.46 GB）：[`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/research-20270102)
- **许可声明**：原创内容采用 [MIT + NO CLAUDE（MITNC-1.0）](LICENSE)（源码可见许可，限制特定使用主体）。第三方代码与机器人几何保留各自上游许可，见 [NOTICE](NOTICE) 与 [参考来源](docs/references.md)。
