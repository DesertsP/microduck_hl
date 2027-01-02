# Microduck-HL 项目架构与工程开发指南

[文档索引](INDEX.md) · [大文件与归档治理](ARCHIVE_POLICY.md) · [项目原则](PRINCIPLES.md) · [复现指南](REPRODUCE.md)

本文档说明 `microduck-hl` 重构后的分层架构、C11 控制器 ABI 契约、统一 Python 工具链与新实验/新策略的接入规范。

---

## 1. 仓库顶层结构

重构后，所有历史阶段研究收敛至 `research/`，根目录仅保留职责单一的工程层目录：

```text
.
├── src/microduck/          # 统一核心库（无历史研究反向依赖）
│   ├── paths.py            # 仓库路径与外部资产配置中心（支持环境变量覆盖）
│   ├── integrity.py        # SHA-256 冻结校验（FROZEN.json / policies / fusion / g37）
│   ├── compiler.py         # 统一 C 编译工具链（Windows tcc / Linux-macOS zig cc + 指纹缓存）
│   ├── compat.py           # research/ 历史导入兼容垫片（不修改冻结源码字节）
│   ├── physics/            # MuJoCo + M6 摩擦/电机模型、61 维观测适配、Policy 协议（惰性加载 ONNX）
│   ├── eval/               # 共享运动学、跌倒/步态指标与仓库健康度巡检
│   ├── controllers/        # 类型化 ctypes 封装与策略目录注册表
│   └── cli.py              # 统一命令行入口 `microduck`
├── include/microduck/      # C11 公共头文件层（ABI、状态槽位、手柄、起身制动）
├── sim/                    # 离线 MuJoCo 仿真、动作回放与视频渲染（复用 microduck.*）
├── fusion_manual/          # 手柄遥控与 m03 起身阻尼制动服务（基于 include/microduck/）
├── real/                   # control.69 硬件运行时离线构建与模拟总线回归
├── policies/               # 冻结可发布策略包（night01_main 等）及零依赖核验脚本
├── research/               # 14 个历史研究目录 + 冻结版 lab/（只读归档）
├── docs/                   # 架构说明、文档索引、评测口径与演示媒体
├── tests/                  # pytest / unittest 回归套件
└── .github/workflows/      # GitHub Actions CI（Lint、类型检查、冻结核验、C 一致性、仿真）
```

### 依赖方向（严格单向无环）

```mermaid
flowchart TD
    APPS["sim / fusion_manual / real / CLI"] --> CORE["src/microduck (paths, compiler, physics, eval, integrity)"]
    CORE --> HDR["include/microduck (C11 ABI & State Headers)"]
    CORE --> POL["policies/ (Frozen Policy Bundles)"]
    TESTS["tests/ & CI"] --> APPS
    TESTS --> CORE
    TESTS --> RES["research/ (Archived Studies + Frozen lab)"]
```

**架构红线**：
1. `src/microduck/` 不得反向 import `research/` 下的实验脚本，仅通过 `paths.py` 与 `integrity.py` 读取冻结清单与归档数据。
2. 严禁在活跃工程代码中硬编码外部同级仓库路径或手动修改 `sys.path`；外部资产统一通过 `microduck.paths` 与环境变量注入。
3. 严禁在非 ONNX 路径中顶层 `import onnxruntime`（保证纯代码运行、无模型验证与 `sim.check` 零泄漏）。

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
- `MD_RUNTIME_BRAKE_TOGGLE=1`：在 `bench.c` 对照测试中按 `actor == 4` 动态切换 m02 / m03。
- `MD_SUPERVISED_RISE_LEASE=1`：在 `robotd` 服务叠加构建（`fusion_manual/service.py`）中将跌倒后租约交由上层恢复监管器校验。
- `MD_FIELD_HANDOFF_RESET=1`：在 m02/m03 对照仿真中镜像现场 `field_handoff`（`RECOVERED` 后清零状态与手柄上下文）。

每次重构 C 控制器均须通过 [test_c_manual_parity.py](../tests/test_c_manual_parity.py)，断言与冻结原版逐帧输出 `max_abs_diff == 0.0`。

---

## 3. 统一开发环境与常用命令

项目统一使用根目录 [pyproject.toml](../pyproject.toml) 与 `uv` 管理：

```powershell
# 1. 安装统一环境（含仿真、C 编译器、pytest、ruff、mypy、onnxruntime）
uv sync --group dev --extra video

# 2. （可选）写入 site-packages/microduck_research.pth，兼容历史 research 脚本的旧顶层 import
uv run microduck install-compat

# 3. 核验全部冻结策略、物理资产与核心锁文件
uv run microduck verify --full
python -I -B -S policies/verify.py

# 4. 运行默认仿真冒烟与 6 例归档轨迹逐位回归
uv run microduck sim --require-pass
uv run python -m sim.check

# 5. 运行静态检查、类型检查、文档死链检查与全量测试
uv run ruff check src tests sim
uv run mypy src/microduck
uv run microduck audit-links
uv run microduck audit-repo
uv run pytest -v
```

### 外部私有资产环境变量
仓库不含私有 ONNX 权重与真机遥测日志。本机拥有对应目录时可通过环境变量注入（未设置时依赖私有资产的测试会自动显式 `SKIP`，不报错）：

| 环境变量 | 用途 |
|---|---|
| `MICRODUCK_LOCAL_DIR` | 覆盖 `local/`（用于加载 `local/model/policy.onnx` 与运行完整 ONNX 契约测试） |
| `MICRODUCK_DEPLOY_DIR` | 覆盖外部硬件部署工程路径（如 `microduck_deploy`） |
| `MICRODUCK_SYSID_DIR` | 覆盖真机遥测归档目录（供 `fusion_manual/field_compare.py` 复算） |
| `MICRODUCK_Q12_WALK_C` | 覆盖外部只读 Q12 参考 `native_walk.c` 路径 |

---

## 4. 新增实验或策略的工程规范

1. **目录归属**：新离线研究放在 `research/<study_name>/`，不再向仓库根目录新增研究目录；正式冻结交付的策略包以独立子目录放入 `policies/<policy_id>/` 并登记到 [registry.py](../src/microduck/controllers/registry.py)。
2. **复用核心层**：新实验统一复用 `microduck.compiler`、`microduck.physics`、`microduck.eval`、`microduck.integrity`，不再复制 `tcc`/`zig` 编译代码或 MuJoCo 摩擦公式。
3. **遵守对照与冻结红线**：遵循 [AGENTS.md](../AGENTS.md) 与 [PRINCIPLES.md](PRINCIPLES.md)，保持原版 ONNX、当前纯代码基线与新候选的同条件配对，不修改任何已冻结 SHA-256 资产。
4. **合入前门禁**：所有 PR/分支合入 `main` 前须满足 CI 全绿（`ruff` 0 错、`mypy` 0 错、`microduck verify` 通过、`audit-links` 0 死链、`pytest` 全绿、`sim.check` 6/6 通过）。
