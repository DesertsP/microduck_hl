# Microduck-HL 文档索引

[中文首页](../README.md) · [English overview](../README.en.md) · [项目架构指南](ARCHITECTURE.md) · [复现指南 / Reproduction](REPRODUCE.md)

## 按目标导航

| 我想做什么 | 入口文档 |
|---|---|
| 了解 Pure Fusion 6 目录架构、依赖红线与 C11 监管接口 | [项目架构指南](ARCHITECTURE.md) · [策略与监管层说明](../policies/README.md) · [Fusion v1 冻结包](../policies/fusion_v1/README.md) |
| 运行纯 C Fusion 仿真、3D 回放、导出视频或执行回归检查 | [独立 MuJoCo 仿真](../sim/README.md) · [复现与核对](REPRODUCE.md) · [基准真值清单](../benchmarks/README.md) |
| 构建真机 `robotd` Fusion m02/m03 叠加层与复算实机录波 | [真机工具总览](../real/README.md) · [部署流程](../real/reports/DEPLOY.md) · [主板复测](../real/reports/BOARD.md) · [现场试验](../real/reports/FIELD.md) |
| 深入查阅 m02 指令监管与 m03 起身阻尼的仿真数据 | [m02 仿真报告](../real/reports/REPORT.md) · [m03 起身末段制动](../real/reports/BRAKE.md) · [迭代进度](../real/reports/PROGRESS.md) |
| 了解纯代码策略的设计原则、Sim2Real 边界与第三方来源 | [项目原则](PRINCIPLES.md) · [Sim2Real 边界](sim2real.md) · [参考实现与数据来源](references.md) · [开源声明](../NOTICE) |

## 当前活动版本与只读归档边界

| 标识 | 范围与定位 | 访问方式 |
|---|---|---|
| **Pure Fusion（当前主线）** | `policies/fusion_v1`（冻结步行/坐立 + 12 个 G37 增益 + `constants.bin`）+ `policies/supervisor/`（源无关 C11 指令监管 m02 与起身阻尼 m03） | 当前工作树（`policies/`、`sim/`、`real/`、`benchmarks/`） |
| **`archive/dual-policy-20270102`** | 双策略完整版快照（含首轮 `night01_main`、`real/q09` 服务、148 技能/起身回放与首页对比 GIF） | 只读 Git 标签 [`archive/dual-policy-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/dual-policy-20270102) |
| **`archive/research-20270102`** | 早期 15 个阶段性研究全量数据、看板与同步回放页（6,736 文件 / 2.46 GB） | 只读 Git 标签 [`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/research-20270102) |

## 历史研究报告快速外链（只读归档）

- **Fusion 联合优化起源**：[盲测结论](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REPORT.md) · [同步回放](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/replay.html) · [交互看板](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/dashboard.html) · [奖励设计](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REWARDS.md)
- **地面、步态与后退**：[地面适应](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/terrain/README.md) · [G37 步态](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/v2/g37/README.md) · [后退起步](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/rr/README.md)
- **坐立与起身后仰溯源**：[坐立 V6](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/sit/V6.md) · [前冲机制](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/brake/MECHANISM.md) · [真机后仰标定](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/brake/CALIBRATION.md)
- **首轮 V1 / Q09 历史记录**：[首轮报告](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPORT.md) · [策略来源表](https://github.com/DesertsP/microduck_hl/blob/archive/dual-policy-20270102/docs/POLICY_PROVENANCE.md) · [现行任务书](https://github.com/DesertsP/microduck_hl/blob/archive/dual-policy-20270102/CHALLENGE.current.md) · [Q09 历史服务](https://github.com/DesertsP/microduck_hl/tree/archive/dual-policy-20270102/real/q09)
