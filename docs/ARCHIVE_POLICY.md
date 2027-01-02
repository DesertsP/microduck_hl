# 大文件、归档证据与仓库体积治理策略

[项目架构指南](ARCHITECTURE.md) · [文档索引](INDEX.md)

运行 `uv run microduck audit-repo --json` 可随时复算当前仓库体积与重复文件清单。

## 1. 当前仓库资产盘点（基线审计）

- **总跟踪规模**：约 6,940+ 文件，约 **2.55 GB**（核心代码 `src/`、`include/`、`sim/`、`real/`、`tests/` 合计仅约 23 MB，99% 体积来自 `research/` 与冻结常量表）。
- **大文件（≥10 MB）**：共 33 个，主要构成：
  - `research/advance/journey.html`（71.1 MB，内嵌多段 3D 轨迹 JSON 的单页交互回放）
  - `research/experiment01/checkpoints/formal01/data/official01/stats.jsonl.gz`（31.1 MB，`docs/check_readme.py` 复算依据）
  - `policies/night01_main/constants.bin` 与 `research/experiment01/release/night01_main/constants.bin`（各 30.7 MB，由 `policies/verify.py` 交叉校验）
  - `research/experiment01/checkpoints/h*/data/build/assembly*/constants.bin.gz`（各约 27.8 MB）
- **完全重复的大文件（≥1 MB，SHA-256 逐字节一致）**：共 14 组，合计冗余 **273.0 MB**，其中最大头是 `research/v2/evidence/*/source.c`（3.4–3.7 MB 源码在 5–13 个证据子目录中重复拷贝，合计冗余约 **206 MB**）。

## 2. 三级分级治理策略

| 分级 | 范围 | 策略 |
|---|---|---|
| **Tier 1 · 锁定只读证据** | `research/experiment01/FROZEN.json` 覆盖资产、`policies/night01_main/*`、`research/fusion/frozen/*`、`docs/check_readme.py` 所读 `.gz` | **严禁在常规重构分支中删改**，保留字节完整与离线复核能力 |
| **Tier 2 · 未锁定重复产物** | `research/v2/evidence/*/source.c`（206 MB 重复拷贝）等历史中间产物 | 本分支保持无损归档；后续若需瘦身工作区，可按内容寻址清单去重为单一 `source.c` 引用 |
| **Tier 3 · 未来新增大产物** | 新实验的 `>5 MB` HTML 回放、轨迹 `.jsonl.gz`、权重 `.bin` | **不再直接提交进 Git 普通历史**，改用 Git LFS 或 GitHub Release + 仓库内轻量化 SHA-256 `manifest.json` 索引 |

## 3. Git 历史瘦身迁移说明（维护者按需执行）

> [!NOTE]
> 在常规分支上仅执行 `git rm` **不会**缩小 `.git` 对象库体积，反而会增加一次删除提交。如需将仓库克隆体积从 ~2.5 GB 降至 <100 MB，应在明确版本里程碑处执行一次性归档迁移：

1. 将历史 `research/*/evidence/**`、`research/experiment01/checkpoints/**` 与 `*.bin`/`*.bin.gz` 打包发布至只读 GitHub Release（附 `SHA256SUMS`），或配置 Git LFS 跟踪（`git lfs track "*.bin" "*.bin.gz" "*.jsonl.gz"`）。
2. 为新实验提供下载校验脚本（类似 `microduck.integrity.verify_file_sha256`），按需拉取而非全量随代码克隆。
3. 如确需重写远程 Git 历史（`git filter-repo`），须提前通知所有协作者并重新同步所有本地 `git worktree`。
