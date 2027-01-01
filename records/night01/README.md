# Microduck HD1910 实验记录索引

大文件索引生成于 2027-01-01T09:56:46+08:00。登记表和文档快照更新于 2027-01-01T09:59:43+08:00。此分支为独立的资料快照。正式交付和后续研究独立统计。

- [正式报告](../../night01/REPORT.md) 和 [V2 复算](../../night01/V2_COMPARISON.md) 对应首夜交付分支 `experiment/night01` 的 `04668bd`。唯一正式冻结标签为 `night01/frozen`，提交 `04378a3`。
- [救险研究](../../night01/RESCUE.md) 取自 `research/night01-rescue` 的 `55c3c41`，该提交是本次归档合并的研究来源。保留未完成、作废和失败项。
- [登记表](../../night01/EXPERIMENT_REGISTRY.csv) 收录 222 个批次。原状态按登记时点保留。结合[启动及结束回执](../../night01/receipts)、[优化记录](../../night01/OPTIMIZATION_LOG.md)和[版本谱系](../../night01/CONTROLLER_EVOLUTION.md)判断完成情况。未记录的启动提交不能用后来封存的提交代替。
- [控制器说明草稿](../../docs/controller.md) 对应文中标注的开发版。冻结包的实际接口与回放方法见[复核说明](../../night01/REPRODUCE.md)。

## 已随 Git 上传的记录

[归档成员表](archive-members.csv) 逐一列出 1,024 个归档成员、解压后的 SHA-256 和仓库路径。清单中的多个路径可能指向同一份内容。恢复方式见复核说明。[补充记录表](additional-files.csv) 另列 16 份原登记目录的附加记录、配置、独立回放源文件及资源采样，其副本在 [additional](additional/) 下。资源采样仅截取快照时完整写入的行。

## 只保留索引的本地原始文件

[逐文件索引](local-files.csv.gz) 是 gzip 压缩的 UTF-8 CSV，解压后共 123,717 行数据，原文件共 38,670,967,887 字节。按登记批次扫描运行目录，排除已入归档的同路径成员。记录相对路径、类别、字节数和 Unix 纳秒修改时间。没有把这些额外文件上传，也没有重新逐个计算其内容哈希。未压缩索引的 SHA-256 为 `5ece47447167fcbec6329511aef49d59dbb1f8b4466d623a8b40db8ba9c609dd`。

| 类别 | 文件数 | MiB |
|---|---:|---:|
| 逐帧关节请求和保护结果 | 119,217 | 25,765.07 |
| 姿态和输入诊断 | 1,399 | 1,853.96 |
| 搜索逐代数组 | 2,686 | 137.32 |
| 其他数组、参数和测试向量 | 415 | 9,123.16 |

原始请求与保护动作摘要在对应批次的 stats.jsonl 中，字段为 request_sha、protected_sha。两者与整个二进制文件的摘要不同。原文件不可从索引还原。

索引不扫描隐藏的测试保管目录、本地授权资产、依赖、编译缓存及未登记的运行目录。本次更新仍在运行的批次（rescueCheck）不新增运行目录副本，已封存内容仍列入归档成员表。回执可能早于登记表更新。启动回执仅说明开始执行，后续更新以新的提交和回执为准。此快照不含冻结版本的真机测试或视频证据。

## 核验范围

登记表中 221 个批次已有结局，包括失败、作废和异常退出，另有 rescueCheck 在运行。已结束的 220 个批次有与主记录摘要相符的归档或单独压缩记录。teach-30000 的 data.npy 只保留索引和原记录摘要。113 个旧批次未登记确切启动提交。原工作目录的资料未因此回填到正式冻结包。

[复现入口](../../night01/REPRODUCE.md) 的离线检查与重新跑完整机器人物理仿真需要不同的输入。后者还需要外部资产和可用的独立运行时钟。研究分支的全批次检查要求没有在跑的批次，在 rescueCheck 结束和封存前不能将它记为完成。

以下文档为同步时工作目录中的草稿，仅随资料快照保留。正式分支和研究分支的原始提交未修改。

- [CHALLENGE.current.md](../../CHALLENGE.current.md)
- [README.md](../../README.md)
- [docs/acceptance.current.md](../../docs/acceptance.current.md)
- [docs/night-01.md](../../docs/night-01.md)
- [docs/plan.md](../../docs/plan.md)
- [docs/references.md](../../docs/references.md)
- [docs/sim2real.md](../../docs/sim2real.md)
