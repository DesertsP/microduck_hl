# 架构重构迁移记录（`main` → `refactor/architecture`）

[项目架构指南](ARCHITECTURE.md) · [大文件与归档治理](ARCHIVE_POLICY.md) · [文档索引](INDEX.md) · [开源声明](../NOTICE)

本文档完整记录 `refactor/architecture` 分支（基于 `main @ 266704e`）从研究态升级为 L2 工程态的**路径迁移、文件淘汰、外部依赖声明、提交历史与逐位回归验证结果**。

---

## 1. 总体规模与质量变化

| 指标 | `main`（`266704e`） | `refactor/architecture`（L2） |
|---|---:|---:|
| 跟踪文件数 | 6,940+ | **213**（-96.9%） |
| 工作区总体积 | 2,550 MB | **99.6 MB**（-96.1%） |
| ≥1 MB 冗余重复文件 | 14 组（浪费 273 MB） | **0 组（0.0 MB）** |
| 活跃 Python `sys.path` 注入 / 硬编码本机路径 | 多处 | **0 / 0** |
| 活跃 Markdown 死链 | — | **0** |
| 自动化 CI 与静态门禁 | 无 | GitHub Actions + `ruff`（0 错）+ `mypy`（0 错）+ `pytest` + `sim.check` + `sim.action_check` |

> [!NOTE]
> **冻结与行为零漂移承诺**：本次重构**未修改任何控制算法参数、冻结权重或物理动力学方程**。`CHALLENGE.md`、`docs/acceptance.md`、`assets.lock.json`、`policies/night01_main/{controller.c,constants.bin,manifest.json}`、`policies/fusion_v1/{walk.c.gz,sit.c.gz,lock.json}` 及 `csrc/engine/{engine.c,arena.c,fixture.h}` 均保持原始字节不变。

---

## 2. 路径迁移对照表（旧路径 → 新路径）

### 核心 Python 底座（统一收敛至 [src/microduck/](../src/microduck/)）

| 原路径（`main`） | 新路径（L2） | 变更说明 |
|---|---|---|
| `lab/world.py` + `lab/policy.py` | [src/microduck/physics/](../src/microduck/physics/)（`world.py` / `adapter.py` / `contract.py`） | 保留 100% 原始 MuJoCo + M6 Stribeck 方程；默认读取 `sim/physics.json`，惰性加载 `onnxruntime` |
| `experiment01/simulator.py` + `omni.py`（及生成的 `sim/frozen_env.py`） | [src/microduck/sim_engine/core.py](../src/microduck/sim_engine/core.py) | 直接驱动 `csrc/engine/engine.c`，淘汰代码生成同步脚本 `sim/sync.py` |
| `terrain/contact.py` + `terrain/lab.py` | [src/microduck/sim_engine/terrain.py](../src/microduck/sim_engine/terrain.py) | 抽取木地板/软垫 12 维柔顺接触参数与 C 引擎补丁 |
| `impulse/world.py` + `rise/lab.py` + `fusion/lab.py` | [src/microduck/sim_engine/full_contact.py](../src/microduck/sim_engine/full_contact.py) | 合并全身碰撞体模型与 `FullContactLab` |
| `experiment01/{score,revision,inference}.py` | [src/microduck/eval/](../src/microduck/eval/)（`scoring.py` / `revision.py` / `inference.py`） | 保留完整步态评分、30 cm/50 cm 双口径修订与统计检验 |
| `sim/native.py` + `experiment01/build.py` 重复编译逻辑 | [src/microduck/compiler.py](../src/microduck/compiler.py) | 统一 Windows TinyCC / Linux-macOS Zig CC 编译与哈希缓存，支持 `-I include` 与 `-D` 宏 |
| `fusion_manual/run.py` + `fusion_manual/brake_build.py` | [src/microduck/controllers/manual.py](../src/microduck/controllers/manual.py) | 用 C11 编译开关替代 Python `str.replace()` 代码拼接，封装 `ManualBench` |
| `fusion_manual/field_compare.py` | [src/microduck/telemetry/field_compare.py](../src/microduck/telemetry/field_compare.py) | 参数化路径，并接入 `uv run microduck telemetry --check` |
| *（新建工程层）* | `src/microduck/{paths,integrity,cli}.py`、`eval/{metrics,hygiene}.py`、`controllers/{native,registry}.py` | 环境变量路径中心、SHA-256 冻结校验、仓库健康巡检、策略注册表与统一 CLI |

### C11 源码、头文件与策略包

| 原路径（`main`） | 新路径（L2） | 变更说明 |
|---|---|---|
| `experiment01/{engine.c,arena.c,fixture.h}` + `impulse/instrument.c` | [csrc/engine/](../csrc/engine/) | 活跃冻结仿真 C 引擎晋升独立目录，逐字节不变 |
| `fusion_manual/{manual.c,brake.c,bench.c}` | [csrc/manual/](../csrc/manual/) + [include/microduck/](../include/microduck/) | 抽出 `abi.h` / `fusion_state.h` / `manual_pad.h` / `rise_brake.h` 消除魔数槽位与字符串注入 |
| `fusion/frozen/{walk.c.gz,sit.c.gz,lock.json}` + `v2/g37` 增益 | [policies/fusion_v1/](../policies/fusion_v1/) | 晋升为一等冻结策略包，绑定 12 个锁定 G37 增益与共享 `constants.bin` 摘要 |
| `experiment01/FROZEN.json`（206 项） | [policies/night01_main/frozen.lock.json](../policies/night01_main/frozen.lock.json) | 精简为活跃核心冻结锁，由纯标准库 [policies/verify.py](../policies/verify.py) 离线校验 |

### 仿真、基准与真机部署

| 原路径（`main`） | 新路径（L2） | 变更说明 |
|---|---|---|
| `sim/frozen_actions.py` + `sim/action_sync.py` | [sim/action_env.py](../sim/action_env.py) | 消除代码生成步骤，直接复用 `microduck.sim_engine` |
| `sim/pyproject.toml` + `sim/uv.lock` | 根目录 [pyproject.toml](../pyproject.toml) + [uv.lock](../uv.lock) | 合并为全仓库唯一环境锁 |
| `experiment01/checkpoints/formal01/data/official01/*`（31+ MB） | [benchmarks/official01_cases.json.gz](../benchmarks/official01_cases.json.gz)（77.5 KB） | 完整提取 11 例步行 + 148 例动作 + `r023296` 参考基准 |
| `fusion_manual/{results.json,brake_results.json.gz,field_comparison.json}` | [benchmarks/](../benchmarks/) | 统一归口至轻量化校验基准目录 |
| `fusion_manual/service.py`（硬编码 `~/.cache/...`） | [real/fusion_overlay.py](../real/fusion_overlay.py) | 参数化 `--base`/`--out`/`--variant m02|m03` 构建器，零硬编码路径 |
| `fusion_manual/{BOARD,BRAKE,DEPLOY,FIELD,PROGRESS,REPORT}.md` | [real/fusion/](../real/fusion/) | 与 `real/` 真机部署文档合流 |

---

## 3. 退场目录与完整只读归档

原根目录 15 个历史阶段研究目录（`advance/`、`brake/`、`experiment01/`、`flamingo/`、`fusion/`、`hop/`、`impulse/`、`lab/`、`q13/`、`reverse/`、`rise/`、`rr/`、`sit/`、`terrain/`、`v2/`，共 6,736 文件 / 2.46 GB）与旧版 `fusion_manual/` 一次性脚本已从主工程树退场，**零字节丢失地永久封存于只读 Git 标签 [`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/research-20270102)**。

- 随时可通过 `git checkout archive/research-20270102` 检出完整历史实验源码与原始 `.jsonl.gz` 轨迹；
- 仓库内所有指向历史报告的 Markdown 链接均已无损指向该只读标签 URL（`uv run microduck audit-links` 为 0 死链）。

---

## 4. 外部代码与依赖清单（完整溯源）

本仓库新增的 `src/microduck/` 与 `include/microduck/` 均为本仓库自有工程代码，**非外部第三方包**。仓库涉及的全部外部开源资产与依赖清单如下（与 [NOTICE](../NOTICE) 保持一致）：

1. **仓库内收录/改编的上游开源资产（3 项）**：
   - `sim/robot/`（及渲染媒体 `docs/walk.gif`、`docs/sim/*.gif`）：Pollen Robotics `microduck_rl` → `fanhao375/microduck-replica@f5580d5296`（CC BY-NC-SA 4.0）。
   - M6 电机 Stribeck 摩擦公式（`src/microduck/physics/world.py`、`csrc/engine/engine.c`）：改编自 Rhoban `bam@62bd8ce`（Apache-2.0，见 [third_party/BAM-LICENSE.txt](../third_party/BAM-LICENSE.txt)）。
   - `real/runtime69/`：针对 `fanhao375/microduck@4d60c300c6`（`control.69`）的差异补丁（Apache-2.0）。
2. **第三方 Python / 编译工具链（`uv.lock` 锁定，独立安装不入库）**：`numpy`、`mujoco`、`triton-windows`（Windows TinyCC）/ `ziglang`（Linux/macOS）；可选 `onnxruntime`、`imageio-ffmpeg`、`Pillow`；开发工具 `pytest`、`ruff`、`mypy`。
3. **本机可选外部私有资产（不随仓库分发，环境变量注入）**：`MICRODUCK_LOCAL_DIR`、`MICRODUCK_DEPLOY_DIR`、`MICRODUCK_SYSID_DIR`、`MICRODUCK_Q12_WALK_C`、`MICRODUCK_SITSTAND_ONNX`。

---

## 5. 提交序列与逐位回归验证记录

### 提交历史（`main..refactor/architecture`）

| 阶段 | 提交 | 摘要 |
|---|---|---|
| L1 整理 | `7cdf765` | 归拢 15 个历史研究目录至 `research/` 并迁移文档引用 |
| L1 统一 | `158d5f5` | 统一根目录 `pyproject.toml`、`uv.lock`、`ruff`/`mypy`/`pytest` 配置 |
| L1 核心 | `91028b3` | 构建 `src/microduck/` 核心层并解耦编译器、物理模型与校验器 |
| L1 C11 | `76a8d95` | 引入 `include/microduck/` C11 头文件与编译宏，消除 `str.replace()` 注入 |
| L1 门禁 | `fdc96e8` | 扩展 `tests/` 回归套件并接入 `.github/workflows/ci.yml` |
| L1 文档 | `2c9d6db` | 新增 `ARCHITECTURE.md`、`ARCHIVE_POLICY.md` 与 `.gitattributes` |
| L1 核验 | `1e3da5f` | 修复兼容绑定并完成首轮全量对齐回归（打只读标签 `archive/research-20270102`） |
| L2 晋升 | `974c7da` | 晋升 `csrc/`、`policies/fusion_v1/`、`benchmarks/`、`sim_engine/` 与 `real/fusion_overlay.py` |
| L2 收口 | `d086d92` | 退场 `research/` 与 `compat.py`，完成纯 L2 测试、文档链接迁移与 CI 升级 |

### L2 实测逐位对齐结果

| 验证项 | 覆盖范围 | 结果 |
|---|---|---|
| 隔离标准库冻结校验 | `python -I -B -S policies/verify.py` + `uv run microduck verify` | **PASS**（`night01_main` + `fusion_v1` + `csrc/engine` + 12 G37 增益） |
| 静态检查与文档巡检 | `ruff`、`mypy`、`audit-readme`、`audit-links`、`audit-repo` | **0 错、0 死链、0 重复、0 `sys.path` 注入** |
| 单元测试 | 干净克隆 / 注入 `MICRODUCK_LOCAL_DIR` | **32 passed, 4 skipped** / **36 passed, 0 skipped** |
| 步行 / 10 m / 站立 / 起停 / 全向 | `python -m sim.check --extended --exact --model policy.onnx` | **33/33 判定与轨迹 SHA-256 逐位一致** |
| 8 项技能 + 承重坐立 + 四向起身 | `python -m sim.action_check --extended --exact --jobs 8` | **148/148 判定、轨迹与共享指标逐位一致** |
| 手柄闭环 13 类任务 × 4 策略 | `ManualBench` vs `benchmarks/fusion_manual_results.json` | **52/52 MuJoCo 回合逐位一致** |
| 跨编译器 WSL Zig CC 制动 | `dev/hold/stress/stop` 16 场景 × m02/m03 vs `fusion_manual_brake.json.gz` | **32/32 轨迹与控制日志 SHA-256 逐位一致** |
| 真机 m02/m03 遥测复算 | `uv run microduck telemetry --check` | **100% 与归档一致** |
