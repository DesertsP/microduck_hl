# Microduck-HL 研究归档目录（`research/`）

本目录集中存放 Microduck-HL 各阶段的离线研究代码、冻结基线与实验证据，保持与核心工程层（`src/microduck/`、`include/microduck/`、`sim/`、`real/`、`policies/`、`fusion_manual/`）的清晰隔离。

## 目录索引

| 目录 | 主题 | 说明 |
|---|---|---|
| `experiment01/` | 首轮 12 小时挑战档案 | 含 `FROZEN.json`、`uv.lock.frozen`、`engine.c` 与首轮正式评测证据（冻结只读） |
| `lab/` | 首轮评测基线套件 | `FROZEN.json` 锁定的原始物理/策略对照套件（冻结只读） |
| `terrain/` | 地面适应与软垫接触模型 | 木地板与软垫接触建模与现场对比 |
| `reverse/` | B01 后退起步研究 | 后退步态早期探索 |
| `rise/` | R01 承重转移与坐起 | 坐姿起立早期探索 |
| `hop/` | 前跳距离专项 | 离地腾空与落地稳定性专项 |
| `rr/` | RR01 后退起步独立研究 | 后退增益独立验证 |
| `v2/` | 三小时稳定性挑战（G37 等） | 含 G37 步行候选、G37+RR01 联合验收与交互看板 |
| `sit/` | 坐姿站起 V2–V6 | 坐下、等待、站起迭代与轨迹蒸馏 |
| `flamingo/` | 金鸡独立（单脚平衡） | V1–V3 离线单脚站立专项 |
| `impulse/` | 抗扰动前期三方试验 | 受推世界封装与步态响应记录 |
| `advance/` | 九档受推与 24 秒恢复研究 | 首跌、起身、续行与同步回放 |
| `q13/` | 坐姿制动与延迟历史分析 | q13 阶段控制权与回调研究 |
| `brake/` | 起身后前冲/后仰制动研究 | 坐姿起立制动机制与离线发布 |
| `fusion/` | 四小时全程联合优化 | 双教师连续反馈、`frozen/walk.c.gz` & `sit.c.gz` 与 46,668 条 C 复跑核验 |

## 导入兼容性

项目统一环境安装了 `microduck_research.pth`，自动将 `research/` 加入模块搜索路径：
- 新代码优先使用 `src/microduck/` 公共核心层，引用归档研究时显式写 `research.<study>`。
- 历史脚本中原有的 `import experiment01`、`from impulse import world`、`from lab.policy import ...` 无需修改即可保持兼容。
