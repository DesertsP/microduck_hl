# 参考实现与数据来源

三个参考仓库在本项目的同级目录。它们只供阅读，实验运行不导入其中的代码。为减少无关下载，前两项采用稀疏检出。

| 本地目录 | 锁定版本与入口 | 在这里如何用 |
|---|---|---|
| beating-neural-nets | [0a8b311 · env/mujoco_eval.py](https://github.com/Trinkle23897/beating-neural-nets/blob/0a8b3111993b4d71584fcee4a73641dab42c0d54/env/mujoco_eval.py) | [文章](https://trinkle23897.github.io/beating-neural-nets/#zh)的逐回合对照，检查 results/mujoco-episodes.csv 的种子、步数和结局，失败不删除 |
| envpool-hl-ref | [v1.4.0 · 3baecd0 · heuristic.py](https://github.com/sail-sg/envpool/blob/3baecd0ce50c0e9b1664b4a9e291ed0c8e68dd74/envpool/mujoco/gym/heuristic.py) | 阅读 Walker2d、Humanoid 的状态与反馈。模型、传感器和执行方式不同，不能直接移植参数 |
| heuristic-learning-swap-stack-so101 | [f6b09f1 · 中文说明](https://github.com/XuyangZz/heuristic-learning-swap-stack-so101/blob/f6b09f1932af9f056fcb77642997f609bcb102b6/README.zh-CN.md) | 仿真与部署共用策略接口，标定后再验收，实机次数单列，记录失败与版本差异 |

## 本机实验输入与核对依据

- [microduck-replica](https://github.com/fanhao375/microduck-replica/tree/f5580d52964ac5ea716a5486422b6d19205a75d1/software/training) 的 HD1910 齿隙场景和引用的 STL。首夜实验使用本地副本。独立入口按[原始许可](../repro/robot/UPSTREAM-LICENSE)和[署名](../NOTICE)收录经摘要核对的两个 XML 和 38 个网格。
- 同级 `microduck-agent/run/hd1910` 里缓存的 walk 包。来源记录见该项目 `rua/README.md`。原始 ONNX、导出契约、清单、执行及配置快照留在本地。[资产清单](../assets.lock.json)锁定文件，XML 对 CRLF 统一为 LF 后计算 SHA-256。velstand 导出与执行链模拟分别统计，历史倍率只作补充，见[配置差异](sim2real.md)。
- [robotd 控制链参考快照](https://github.com/pollen-robotics/microduck/blob/40f02ee9a4d21d5dd97a4194ff83a688341cf137/robotd/src/control.rs) 只用于理解接口。具体板端构建和生效参数待核对。
- 本地 `microduck-agent/rua/pitch.py` 给出了 [Rhoban BAM](https://github.com/Rhoban/bam/tree/62bd8ce) M6 在 CPU 上的参考计算。核心步态环境独立实现传感器、评测和策略。技能扩展另建全身碰撞与球接触评测，踢球参考同一文件中的球体物理。保留 [BAM 许可](../third_party/BAM-LICENSE.txt)。不复用原项目的运行环境或网络入口。

## 动作扩展后的本地来源

| 来源 | 适用范围 |
|---|---|
| 同级 `microduck_first_trial/runtime69` 内的模型包、部署契约与控制源码 | [模型清单与哈希](../night01/evidence/skills.json)核对 sitstand、左右踢球、ground_pick、roulade 和 RollerCrouch 等资料。[交接核对](../night01/HANDOFF.md)记录 raw 历史、滤波、动作时长、供电补偿和限位顺序 |
| [九项动作登记](../night01/NINE.md)与[最终抽样](../night01/FINAL_PROTOCOL.md) | 普通 crouch 缺同契约对照，轮足模型只作旁证。idle_chest、hop_stable 和倒地恢复缺可核对的对应原版。共同 hold 前后段与 velstand 原路径模拟分表 |
| 同级 `microduck_first_trial` 的现场摘要与观测 | [现场证据范围](../night01/P0.md)限早期开发版。不能用作冻结包的实测留出，也不能据此确认当前设备状态 |
| [冻结清单](../night01/FROZEN.json)、[复现步骤](../night01/REPRODUCE.md)与[实验索引](../night01/EXPERIMENT_REGISTRY.csv) | 用于核对正式源码、常量、规则、依赖与归档。原任务书和验收条文保留冻结时的内容，历次修订见[现行任务书](../CHALLENGE.current.md) |

参考模型只用于独立基准、离线采样和诊断。纯代码受测路径不加载 ONNX。完整 robotd 可能仍装载其他技能，控制器依赖审计仅覆盖相应交付包。

## 揭盲后独立研究资料

[教师查询与干预来源](../night01/RESCUE.md)区分已有侧线程的九例内存诊断和本项目在新开发个体上的离线辨识。复核时按[复现说明](../night01/REPRODUCE.md)使用 [h33](../night01/checkpoints/h33/manifest.json) 的统计量、[研究版本锁定记录](../night01/review/rescue_choice.json)及 [h37](../night01/checkpoints/h37/manifest.json) 的留出记录。8 号未被采纳，原版 ONNX 保留。
