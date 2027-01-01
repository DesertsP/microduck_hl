# Microduck 后退与坐起优化

**保留 RR01 后退作为离线候选，坐起沿用 q09。** [独立测试协议](PROTOCOL.md)按模块判定。以冻结的 q09 为基线，未合入 V2、未连接或修改真机。所有数据均为配对仿真。最终[独立后退包](evidence/standalone/source.c)使用 V2 仿真回调接口，须配合[参数](evidence/standalone/knobs.json)及原常量，入口为 adaptive。直接调用原 control 仍为 q09。

## 结果

| 面板 | 配对 | 完整通过 q09 → 候选 | 跌倒 | 结论 |
|---|---:|---:|---:|---|
| [RR01 基础后退](evidence/holdout/summary.json) | 1792 | 1156 → 1185 | 11 → 11 | 提高 1.62 个百分点 |
| RR01 压力后退 | 840 | 387 → 387 | 16 → 16 | 未改善 |
| [持续轻推后切回前进](evidence/switch/summary.json) | 576 | 69 → 85 | 20 → 20 | 补充诊断，单列 |
| RR01 坐起 | 352 | 344 → 344 | 8 → 8 | 改变 1 条木地原通过轨迹，否决 |
| [RR02 坐起](evidence/seat_final/summary.json) | 2816 | 2694 → 2694 | 98 → 98 | 只改变 2 条，未改善 |

基础与压力后退均无原通过丢失、无新增跌倒或其他硬失败，1052 条木地原通过轨迹全部相同。基础后退按 0.021、0.025、0.030、0.034 m/s 分别多通过 18、5、2、4 条。其中木地代理增加 18 条，负向入垫增加 11 条，完整过界仍为 175 条，标准垫无变化。补充诊断在持续 145、175、230 帧后转前进，新增通过全部在木地。另用原版 V2 回归工具核对[仅后退包](evidence/standalone/complete.json)，816 对中通过仍为 488，跌倒仍为 13，保护通过。收益有个体差异，不能推断真机表现。

## 控制与淘汰

[后退](walk.c)只处理持续、近乎直线的弱负向输入。保留死区。用第 11–120 次更新的 15 个通道均值和标准差，分别估计硬地响应和纵向速度。第 130 次更新起，只有硬地分数大于 0.88、估计速度大于 +0.0025 m/s 时才渐进调整内部指令，峰值请求 −0.075 m/s，第 220 次更新恢复原值。松杆或改变方向立即退出。评分始终使用原指令。按 50 Hz 约 2.6 秒才介入，无法处理第一两步摔倒。[拟合](estimate.py)使用三个旧开发批次的 q09 轨迹和仿真标签，运行时没有真值输入。仅按髋部运动判断曾误改木地原通过轨迹。加入软垫加力的 [devwalk3](evidence/devwalk3/summary.json) 虽多过 100 条，仍在组合干扰新增跌倒和滑移，故撤掉软垫分支。[devwalk4](evidence/devwalk4/summary.json) 仍误改木地，冻结前再次收紧速度判断。

[RR01 坐起](rise.c)在起立后第 30、34、38 次更新附近分析俯仰和腿部状态，再用髋部纠偏。RR02 改为[提前判别](preload.c)和[一次联合纠偏](forward.c)。[已知后倒样本的动作搜索](evidence/backpulse.jsonl)中，固定在零基第 18 帧介入、髋膝踝系数为 0.20、−0.115、−0.087，11 帧脉冲可使 26 条中的 22 条通过。这个数来自预选的失败轨迹。用 560 台开发机器拟合的判别器在独立样本里很少触发。不能把已知失败时的成功率当作自主识别能力。两版均未放入后退包。

## 复核

在仓库根目录使用 sim 锁定的 Python 环境。以下命令不连接机器人。前两条分别复核 RR01 及 RR02。第三条将通过源码哈希验证的后退包写入全新 runs/rr_reverse 目录，现有归档可直接使用。

~~~powershell
python -B -m rr.verify
python -B -c "from rr.seat import verify,HERE; print(verify(HERE/'evidence/seat_final'))"
python -B -m rr.export
~~~

RR01 设计与原始逐对记录在 [holdout](evidence/holdout/)，RR02 在 [seat_final](evidence/seat_final/)。原始数据见各目录 pairs.jsonl.gz。开发复现可按顺序运行 rr.features、rr.estimate 拟合后退，或 rr.new、rr.more、rr.train 拟合坐起。重拟合会写入模型头文件，应使用单独工作树。主线控制器和历史验收未改。
