# Microduck-HL 项目架构与工程开发指南

[文档索引](INDEX.md) · [重构迁移记录](MIGRATION.md) · [大文件与归档治理](ARCHIVE_POLICY.md) · [项目原则](PRINCIPLES.md) · [复现指南](REPRODUCE.md)

本文档说明 `microduck-hl` L2 分层架构、C11 控制器 ABI 契约、统一 Python 工具链与新策略的接入规范。历史阶段性研究源码与原始多 GB 轨迹数据已永久固化在只读 Git 标签 [`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/research-20270102) 中，主工程仓库保持零历史研究反向依赖。

---

## 1. 仓库顶层结构

根目录仅保留职责单一、边界清晰的活跃工程目录：

```text
.
├── src/microduck/          # 统一核心 Python 库（严格无循环依赖）
│   ├── paths.py            # 仓库路径与外部资产配置中心（支持环境变量覆盖）
│   ├── integrity.py        # SHA-256 冻结校验（night01_main / fusion_v1 / csrc / assets）
│   ├── compiler.py         # 统一 C 编译工具链（Windows tcc / Linux-macOS zig cc + 指纹缓存）
│   ├── physics/            # MuJoCo + M6 摩擦/电机模型、61 维观测适配、Policy 协议（惰性加载 ONNX）
│   ├── sim_engine/         # 统一高速 C 仿真引擎（平地、木地板/软垫地形、全身碰撞）
│   ├── eval/               # 共享评分、30cm/50cm 双口径修订、配对统计检验、仓库健康巡检
│   ├── controllers/        # NativeController 封装、ManualBench 闭环测试器与策略注册表
│   ├── telemetry/          # 真机 m02/m03 遥测复算与对照分析
│   └── cli.py              # 统一命令行入口 `microduck`
├── include/microduck/      # C11 公共头文件层（ABI、状态槽位、手柄、起身制动）
├── csrc/                   # 活跃 C11 源码（与策略数据分离）
│   ├── engine/             # 冻结 MuJoCo C 回合引擎（engine.c / arena.c / fixture.h / instrument.c）
│   └── manual/             # Fusion 手柄遥控与 m03 起身阻尼制动 C 源码（manual.c / brake.c / bench.c）
├── policies/               # 冻结可发布策略包与零依赖核验脚本
│   ├── night01_main/       # V1 全套步行 + 技能 + 四向起身冻结策略 + frozen.lock.json
│   ├── fusion_v1/          # Fusion 联合步行/起身/坐立冻结源码 + 12 个锁定 G37 增益
│   └── verify.py           # 100% 标准库离线核验入口（供 real/prepare.py `-I -B -S` 调用）
├── benchmarks/             # 轻量化权威参考基准（official01 159 例、README 汇总、手柄/制动/实测对照）
├── sim/                    # 离线 MuJoCo 仿真、148 例动作回放与视频/GIF 渲染
├── real/                   # control.69 真机运行时构建（night01_main 与 fusion_overlay.py）及实测档案
├── docs/                   # 架构说明、文档索引、评测口径与演示媒体
├── tests/                  # pytest 回归套件
└── .github/workflows/      # GitHub Actions CI（Lint、类型检查、冻结核验、C 一致性、仿真）
```

### 依赖方向（严格单向无环）

```mermaid
flowchart TD
    APPS["sim / real / CLI"] --> CORE["src/microduck (physics, sim_engine, eval, controllers, telemetry)"]
    CORE --> CSRC["csrc/ (engine & manual C11 sources)"]
    CORE --> HDR["include/microduck (C11 ABI & State Headers)"]
    CORE --> POL["policies/ (night01_main & fusion_v1)"]
    APPS --> BENCH["benchmarks/ (Compact Reference Baselines)"]
    TESTS["tests/ & CI"] --> APPS
    TESTS --> CORE
```

**架构红线**：
1. 活跃仓库**零 `research/` 依赖、零 `sys.path` 注入、零硬编码本机缓存路径**；外部私有资产统一通过 `microduck.paths` 与环境变量注入。
2. `policies/verify.py`、`real/build.py` 与 `docs/check_readme.py` 保持 **100% Python 标准库自包含**，支持 `-I -B -S` 隔离运行。
3. 严禁在非 ONNX 路径中顶层 `import onnxruntime`（保证纯代码运行、无模型验证与 `sim.check` 零泄漏）。
4. 已冻结的 `policies/*`、`csrc/engine/*`、`assets.lock.json`、`CHALLENGE.md` 与 `docs/acceptance.md` 保持逐字节不变。

---

## 2. C11 控制器头文件与编译开关（`include/microduck/`）

`include/microduck/` 消除了早期源码中的未命名状态槽位魔数与 Python `str.replace()` 代码注入：

| 头文件 | 职责 |
|---|---|
| [abi.h](../include/microduck/abi.h) | 50 Hz 契约维度（`MD_OBS_DIM=61`、`MD_ACT_DIM=14`、`MD_STATE_DIM=4096`）、观测/关节枚举、回调函数指针与跨编译器 `MD_STATIC_ASSERT` |
| [fusion_state.h](../include/microduck/fusion_state.h) | `s[4096]` 与 `seat[4096]` 全部已核验偏移的具名宏（如 `MD_S_GUARD_PHASE`、`MD_S_TASK_MODE`、`MD_S_RISE_FLOW_DONE`、`MD_SEAT_DONE`）及故障码枚举 |
| [manual_pad.h](../include/microduck/manual_pad.h) | `Pad` / `Manual` / `ManualSession` 结构体、100 ms 租约与死区/速度上限常量，以及 `sizeof(ManualSession) <= 4200 * sizeof(double)` 编译期静态断言 |
| [rise_brake.h](../include/microduck/rise_brake.h) | Fusion m03 起身前瞻 95 ms 俯仰阻尼参数常量 |

### 标准编译宏（替代字符串注入）
- `MD_ENABLE_RISE_BRAKE=1`：在 `manual_step()` 跌倒恢复期启用 m03 `damped_rise()`。
- `MD_RUNTIME_BRAKE_TOGGLE=1`：在 `csrc/manual/bench.c` 对照测试中按 `actor == 4` 动态切换 m02 / m03。
- `MD_SUPERVISED_RISE_LEASE=1`：在 `robotd` 服务叠加构建（[real/fusion_overlay.py](../real/fusion_overlay.py)）中将跌倒后租约交由上层恢复监管器校验。
- `MD_FIELD_HANDOFF_RESET=1`：在 m02/m03 对照仿真中镜像现场 `field_handoff`（`RECOVERED` 后清零状态与手柄上下文）。

每次修改 C 控制器均须通过 [test_c_manual_parity.py](../tests/test_c_manual_parity.py)，断言与 `main` 冻结原版逐帧输出 `max_abs_diff == 0.0`。

---

## 3. 统一开发环境与常用命令

项目统一使用根目录 [pyproject.toml](../pyproject.toml) 与 `uv` 管理：

```powershell
# 1. 安装统一环境（含仿真、C 编译器、pytest、ruff、mypy、onnxruntime）
uv sync --group dev --extra video

# 2. 核验全部冻结策略、C 引擎与物理资产（含隔离标准库校验）
python -I -B -S policies/verify.py
uv run microduck verify
uv run microduck policies

# 3. 运行默认仿真冒烟、11 例步行/耐力逐位回归、148 例全技能/起身逐位回归
uv run microduck sim --require-pass
uv run python -m sim.check --extended --exact
uv run python -m sim.action_check --extended --exact --jobs 8

# 4. 运行静态检查、类型检查、文档死链检查、仓库体检与全量测试
uv run ruff check src tests sim real/fusion_overlay.py
uv run mypy src/microduck
uv run microduck audit-readme
uv run microduck audit-links
uv run microduck audit-repo
uv run pytest -v
```

### 外部私有资产环境变量
仓库不含私有 ONNX 权重与真机遥测日志。本机拥有对应目录时可通过环境变量注入（未设置时依赖私有资产的测试会自动显式 `SKIP`，不报错）：

| 环境变量 | 用途 |
|---|---|
| `MICRODUCK_LOCAL_DIR` | 覆盖 `local/`（用于加载 `local/model/policy.onnx` 与运行完整 ONNX 契约/对照测试） |
| `MICRODUCK_DEPLOY_DIR` | 覆盖外部硬件部署工程路径（如 `microduck_deploy`） |
| `MICRODUCK_SYSID_DIR` | 覆盖真机遥测归档目录（供 `uv run microduck telemetry --check` 复算） |
| `MICRODUCK_Q12_WALK_C` | 覆盖外部只读 Q12 参考 `native_walk.c` 路径 |
| `MICRODUCK_SITSTAND_ONNX` | 覆盖外部坐立教师 ONNX 路径（用于 `ManualBench` 坐立任务对照） |

---

## 4. 新增策略与提交门禁

1. **目录归属**：正式冻结交付的新策略以独立子目录放入 `policies/<policy_id>/` 并登记到 [registry.py](../src/microduck/controllers/registry.py) 与 [policies/verify.py](../policies/verify.py)；配套活跃 C 模块放入 `csrc/` 与 `include/microduck/`。
2. **复用核心层**：新实验统一复用 `microduck.compiler`、`microduck.physics`、`microduck.sim_engine`、`microduck.eval`、`microduck.integrity`，不再复制编译脚本、摩擦公式或生成同步文件。
3. **合入前门禁**：所有 PR/分支合入 `main` 前须满足 CI 全绿（`ruff` 0 错、`mypy` 0 错、`policies/verify.py` & `microduck verify` 通过、`audit-links` 0 死链、`pytest` 全绿、`sim.check --exact` 与 `sim.action_check` 全通过）。
