# 大文件、归档证据与仓库体积治理策略

[项目架构指南](ARCHITECTURE.md) · [文档索引](INDEX.md)

运行 `uv run microduck audit-repo --json` 可随时复算当前工作区体积、重复文件与健康度指标。

## 1. L2 瘦身前后对比

- **历史基线（`main` / `archive/research-20270102`）**：约 **6,940+ 跟踪文件、2.55 GB**，其中 `research/` 占 6,736 个文件（2.46 GB），包含 33 个 ≥10 MB 大文件及 273 MB 完全重复的中间证据拷贝（如 `v2/evidence/*/source.c` 重复 206 MB）。
- **L2 重构后（活跃工程树）**：约 **212 跟踪文件、99.6 MB**（减少 97% 文件数与 96% 工作区体积），**0 组 ≥1 MB 冗余重复文件**。核心体积仅为不可替代的冻结策略与仿真资产：
  - `policies/night01_main/constants.bin`（30.7 MB，由 `night01_main` 与 `fusion_v1` 共享，仅保留一份）
  - `policies/fusion_v1/walk.c.gz`（11.4 MB）与 `policies/night01_main/controller.c`（7.9 MB）
  - `docs/sim/*.gif` 与 `docs/hardware/microduck.mp4` 演示媒体
  - `benchmarks/` 轻量化验证基准（`official01_cases.json.gz` 仅 77.5 KB，完整覆盖全部 11 例步行 + 148 例技能/起身逐位对照）

## 2. 三级分级治理策略

| 分级 | 范围 | 策略 |
|---|---|---|
| **Tier 1 · 锁定活跃交付物** | `policies/night01_main/*`、`policies/fusion_v1/*`、`csrc/engine/*`、`assets.lock.json`、`benchmarks/*` | 留在主树中并通过 `policies/verify.py` 与 `microduck verify` 强制 SHA-256 校验，严禁私自修改冻结字节 |
| **Tier 2 · 历史阶段研究档案** | 原 15 个阶段研究目录（`experiment01`、`v2`、`advance`、`fusion`、`sit`、`terrain`、`impulse`、`q13`、`brake`、`flamingo`、`hop`、`reverse`、`rise`、`rr`、`lab`）与旧版 `fusion_manual/` | 已完整固化于只读 Git 标签 [`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/research-20270102)，主分支工作区已退场；随时可通过 `git checkout archive/research-20270102` 或 GitHub 标签链接逐字节审计 |
| **Tier 3 · 未来新增大产物** | 未来实验产生的 `>5 MB` HTML 回放、原始 `.jsonl.gz` 批量轨迹、临时权重包 | **不得直接提交进 Git 主干**，改用 Git LFS 或 GitHub Release + 仓库内轻量化 SHA-256 `manifest.json` 索引 |

## 3. Git 对象库瘦身说明（可选维护步骤）

> [!NOTE]
> L2 已彻底清理主分支工作区与浅克隆（`git clone --depth 1`）体积；完整历史对象库仍保留 `archive/research-20270102` 以确保零数据丢失和完整审计数源。如需新克隆仅下载活跃工程树，使用 `git clone --depth 1 -b refactor/architecture <repo>` 即可将下载量控制在 ~65 MB 以内。
