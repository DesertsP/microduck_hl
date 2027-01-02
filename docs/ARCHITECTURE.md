# Microduck-HL 项目架构与工程开发指南

[文档索引](INDEX.md) · [项目原则](PRINCIPLES.md) · [复现指南](REPRODUCE.md) · [开源声明](../NOTICE)

本文档说明仓库的按职责分层结构、C11 控制器与指令监管接口、离线校验命令、外部依赖清单与历史归档溯源。

---

## 1. 仓库顶层结构（按职责划分）

根目录仅保留职责单一、边界清晰的 6 个工程目录与 1 个上游许可证目录（`third_party/`），无多余中间包或按编程语言拆分的目录：

```text
.
├── policies/                 # 【上真机核心控制策略 + 指令监管护栏（100% 标准库，零外部依赖）】
│   ├── night01_main/         #   V1 冻结策略（步行 + 8 项技能 + 四向起身 + 共享 30.7 MB constants.bin）
│   ├── fusion_v1/            #   Fusion 旗舰冻结策略（walk.c.gz + sit.c.gz + 12 个锁定 G37 增益）
│   ├── supervisor/           #   源无关实时指令监管与起身阻尼 C11 头文件/源码
│   │                         #     abi.h, fusion_state.h, command_session.h, rise_damping.h,
│   │                         #     command_supervisor.c, rise_damping.c, compose.py
│   ├── registry.py           #   清晰区分底层策略（policy）与监管封装（supervisor）的目录注册表
│   └── verify.py             #   纯标准库冻结校验入口（支持 `python -I -B -S`、--local、--list）
│
├── sim/                      # 【电脑端离线 MuJoCo 仿真、C 加速引擎、评测与渲染（只依赖 policies/）】
│   ├── engine/               #   冻结 MuJoCo C 加速引擎（engine.c, arena.c, fixture.h, instrument.c）
│   ├── physics/              #   参考 Python MuJoCo + M6 摩擦模型、61 维观测适配（惰性加载 ONNX）
│   ├── rollouts/             #   步行、木地板/软垫地形、全身碰撞、技能/起身、4 策略监管闭环测试
│   ├── render/               #   交互查看器、H.264 MP4 录屏、对比 GIF 拼图与离线 HTML 回放页
│   ├── maint/                #   维护者专用资产/初态导入脚本
│   ├── robot/                #   机器人 MuJoCo XML 与 38 个 STL 几何网格
│   └── __main__.py, compiler.py, paths.py, session.py, scoring.py, stats.py, check_walk.py, check_skills.py
│
├── real/                     # 【真机 robotd 服务构建、部署与实测分析（100% 标准库，只依赖 policies/）】
│   ├── runtime69/            #   上游 control.69@4d60c30 离线恢复补丁
│   ├── q09/                  #   night01_main 真机服务构建、模拟总线回归与 Q08/Q09 实测记录
│   └── fusion/               #   Fusion m02/m03 服务叠加器（build_overlay.py）、实机录波复算（field_compare.py）与报告
│
├── benchmarks/               # 【轻量化验证真值基准（全部大文件 gzip 压缩）】
├── tests/                    # 【去重后的 pytest 回归套件 + 纯标准库 repo_hygiene.py】
├── docs/                     # 【架构/复现/原理文档、历史 night01 记录与演示媒体】
└── third_party/              # 【BAM-LICENSE.txt（冻结 sim/engine/engine.c 原文引用）】
```

### 依赖方向（严格无环，`sim` 与 `real` 零交叉）

```mermaid
flowchart TD
    POL["policies/<br/>100% 标准库 · 冻结策略 · supervisor C11"]
    SIM["sim/<br/>离线 MuJoCo 仿真 · C 引擎 · 评分 · 渲染"] --> POL
    REAL["real/<br/>100% 标准库 · 真机构建 · 实机遥测"] --> POL
    SIM --> BENCH["benchmarks/<br/>轻量化校验真值"]
    REAL --> BENCH
    TESTS["tests/ & CI"] --> SIM
    TESTS --> REAL
    TESTS --> POL
```

**架构红线**：
1. `policies/` 与 `real/` 保持 **100% Python 标准库**（无需 MuJoCo / NumPy 即可校验冻结哈希、生成真机源码叠加层或复算实机录波）。
2. 严禁在非 ONNX 路径中顶层 `import onnxruntime`（保证纯代码运行、`sim.check_walk` 与 `sim.check_skills` 零泄漏）。
3. 严禁在活跃代码中手动修改 `sys.path` 或硬编码本机个人路径；外部可选私有资产统一通过环境变量注入。
4. 冻结策略（`policies/night01_main/*`、`policies/fusion_v1/*`）、冻结引擎（`sim/engine/{engine.c,arena.c,fixture.h}`）、`assets.lock.json`、`CHALLENGE.md` 与 `docs/acceptance.md` 保持逐字节不变。

---

## 2. C11 指令监管层与编译开关（`policies/supervisor/`）

[policies/supervisor/](../policies/supervisor/) 面向**任意实时速度指令源**（蓝牙手柄、网页控制、RPC 客户端或上层规划器；真机允许哪些来源接入由 `real/q09/service/rpc.rs` 的上层鉴权决定），负责 100 ms 会话租约、防乱序、死区限幅、断流归零重武装、坐立与跌倒恢复交接，以及可选的 m03 起身防后仰阻尼：

| 文件 | 职责 |
|---|---|
| [abi.h](../policies/supervisor/abi.h) | 50 Hz 契约维度（`MD_OBS_DIM=61`、`MD_ACT_DIM=14`、`MD_STATE_DIM=4096`）、观测/关节枚举、回调函数指针与静态断言 |
| [fusion_state.h](../policies/supervisor/fusion_state.h) | `policies/fusion_v1/{walk,sit}.c.gz` 内部状态槽位偏移具名宏（取代原始魔数）与故障诊断码 |
| [command_session.h](../policies/supervisor/command_session.h) | 通用实时指令包与会话结构体、100 ms 租约与速度安全边界，以及 `sizeof(ManualSession) <= 4200 * sizeof(double)` 编译期静态断言 |
| [rise_damping.h](../policies/supervisor/rise_damping.h) | m03 起身前瞻 95 ms 俯仰阻尼常数 |
| [command_supervisor.c](../policies/supervisor/command_supervisor.c) / [rise_damping.c](../policies/supervisor/rise_damping.c) | m02 指令监管状态机与 m03 起身俯仰阻尼实现 |
| [compose.py](../policies/supervisor/compose.py) | 纯标准库 C 片段拼装器，由 `sim/rollouts/supervisor_bench.py` 与 `real/fusion/build_overlay.py` 共享 |

### 标准编译宏（零字符串注入）
- `MD_ENABLE_RISE_DAMPING=1`：在跌倒恢复期启用 m03 `damped_rise()`。
- `MD_RUNTIME_DAMPING_TOGGLE=1`：在离线对照测试桥（`sim/rollouts/supervisor_bench.c`）中按 `actor == 4` 动态切换 m02 / m03。
- `MD_SUPERVISED_RISE_LEASE=1`：在 `robotd` 服务叠加构建（`real/fusion/build_overlay.py`）中将跌倒后租约交由上层恢复监管器校验。
- `MD_FIELD_HANDOFF_RESET=1`：在 m02/m03 离线对照中镜像真机交接清零语义。

---

## 3. 常用开发与验证命令

```powershell
# 1. 安装统一 Python 环境（含仿真、C 编译器、渲染、pytest、ruff、mypy、onnxruntime）
uv sync --group dev --extra video

# 2. 纯标准库隔离校验（冻结策略清单、README 统计汇总、仓库链接与卫生巡检）
python -I -B -S policies/verify.py --list
python -I -B -S docs/check_readme.py
python -I -B -S tests/repo_hygiene.py

# 3. 仿真冒烟、11 例步行/耐力逐位回归、148 例全技能/起身逐位回归
uv run python -m sim --require-pass
uv run python -m sim.check_walk --extended --exact
uv run python -m sim.check_skills --extended --exact --jobs 8

# 4. 代码风格、类型检查与全量单元测试
uv run ruff check policies sim tests real/fusion
uv run mypy
uv run pytest -v

# 5. 真机 m02/m03 遥测复算（需本地 sysid 录波）
python -I -B -S real/fusion/field_compare.py --check
```

### 可选外部私有资产环境变量
仓库不含私有 ONNX 权重、原厂合约与真机原始录波。本地存在对应目录时可通过环境变量注入（未设置时依赖私有资产的测试自动 `SKIP`）：

| 环境变量 | 用途 |
|---|---|
| `MICRODUCK_LOCAL_DIR` | 覆盖 `local/`（加载 `local/model/policy.onnx` 运行 ONNX 契约与对照测试） |
| `MICRODUCK_DEPLOY_DIR` | 覆盖外部硬件部署目录（如 `microduck_deploy`） |
| `MICRODUCK_SYSID_DIR` | 覆盖真机遥测录波目录（供 `real/fusion/field_compare.py --check` 复算） |
| `MICRODUCK_Q12_WALK_C` | 覆盖外部只读 Q12 参考 `native_walk.c` 路径 |
| `MICRODUCK_SITSTAND_ONNX` | 覆盖外部坐立教师 ONNX 路径（供 `SupervisorBench` 坐立对照） |

---

## 4. 历史研究归档、体积治理与外部开源声明

- **历史研究归档**：早期 15 个阶段性研究目录（6,736 文件 / 2.46 GB）已完整固化在只读 Git 标签 [`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/research-20270102)，随时可 `git checkout archive/research-20270102` 复核原始 `.jsonl.gz` 轨迹；当前主工作区精简至约 **96 MB**（**0 组 ≥1 MB 冗余重复文件**），大文件仅含不可替代的冻结权重（`policies/night01_main/constants.bin` 30.7 MB、`policies/fusion_v1/walk.c.gz` 11.4 MB，`policies/night01_main/controller.c` 仅 42 KB）、机器人 STL 网格与演示媒体。
- **外部开源资产与依赖（详见 [NOTICE](../NOTICE)）**：
  - `sim/robot/`（及渲染 GIF）：Pollen Robotics `microduck_rl` → `fanhao375/microduck-replica@f5580d5`（CC BY-NC-SA 4.0）；
  - M6 电机 Stribeck 摩擦公式（`sim/physics/world.py`、`sim/engine/engine.c`）：改编自 Rhoban `bam@62bd8ce`（Apache-2.0，[BAM-LICENSE.txt](../third_party/BAM-LICENSE.txt)）；
  - `real/runtime69/`：针对 `fanhao375/microduck@4d60c30`（`control.69`）的离线补丁（Apache-2.0）；
  - 第三方 Python/编译依赖均通过 [uv.lock](../uv.lock) 独立安装，不入源码树。
- **未来体积红线**：后续实验新增 `>5 MB` 回放或批量轨迹不直接提交进普通 Git 历史，改用轻量化 `benchmarks/*.json.gz` 摘要或 Git LFS / Release。
