# 参考实现与数据来源

三个参考仓库在本项目的同级目录。它们只供阅读，实验运行不导入其中的代码。为减少无关下载，前两项采用稀疏检出。

| 本地目录 | 锁定版本与入口 | 在这里如何用 |
|---|---|---|
| beating-neural-nets | [0a8b311 · env/mujoco_eval.py](https://github.com/Trinkle23897/beating-neural-nets/blob/0a8b3111993b4d71584fcee4a73641dab42c0d54/env/mujoco_eval.py) | [文章](https://trinkle23897.github.io/beating-neural-nets/#zh)的逐回合对照，检查 results/mujoco-episodes.csv 的种子、步数和结局，失败不删除 |
| envpool-hl-ref | [v1.4.0 · 3baecd0 · heuristic.py](https://github.com/sail-sg/envpool/blob/3baecd0ce50c0e9b1664b4a9e291ed0c8e68dd74/envpool/mujoco/gym/heuristic.py) | 阅读 Walker2d、Humanoid 的状态与反馈。模型、传感器和执行方式不同，不能直接移植参数 |
| heuristic-learning-swap-stack-so101 | [f6b09f1 · 中文说明](https://github.com/XuyangZz/heuristic-learning-swap-stack-so101/blob/f6b09f1932af9f056fcb77642997f609bcb102b6/README.zh-CN.md) | 仿真与部署共用策略接口，标定后再验收，实机次数单列，记录失败与版本差异 |

## 本机实验输入

- [microduck-replica](https://github.com/fanhao375/microduck-replica/tree/f5580d52964ac5ea716a5486422b6d19205a75d1/software/training) 的 HD1910 齿隙场景和引用的 STL。保留在本地，遵循原始授权。
- 同级 microduck-agent/run/hd1910 里缓存的 walk 包。来源记录见该项目 rua/README.md。原始 ONNX、导出契约、清单、执行及配置快照均不入 Git。assets.lock.json 锁定每个文件，XML 对 CRLF 统一为 LF 后计算 SHA-256。
- [robotd 控制链参考快照](https://github.com/pollen-robotics/microduck/blob/40f02ee9a4d21d5dd97a4194ff83a688341cf137/robotd/src/control.rs) 只用于理解接口。具体板端构建和生效参数待核对。
- 本地 microduck-agent/rua/pitch.py 给出了 [Rhoban BAM](https://github.com/Rhoban/bam/tree/62bd8ce) M6 在 CPU 上的参考计算。本项目重新组织动力学计算，去除球场、技能和导航逻辑，另行实现传感器、评测和策略。保留 [BAM 许可](../third_party/BAM-LICENSE.txt)。不复用原项目的运行环境或网络入口。
