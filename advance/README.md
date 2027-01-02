# MicroDuck 运动抗扰动与自主恢复

本模块提供纯 C 闭环控制器、离线仿真和可复核的同机对照。目标是在七种运动中主动修正步态，失衡时连续调整落脚、降低行进需求，无法挽回时做头颈和全身保护。授权起身后，按手动或自主任务的新指令恢复。普通停止和撤销锁存，仍允许补步找回平衡。

**验收为 7/9 档。** 27,216 个受推运动条件中，纯 C 候选跌倒率 24.26%，RL 为 29.78%，原主线为 51.95%。0.14 和 0.24 N·s 两档未达标。延长观察暴露起身中停止会阻断恢复的问题，暂不切换默认策略。

- [24 秒三方回放](journey.html) · [起身和续行实测](LONG.md) · [停止与撤销对照](journey/halt.csv) · [长窗设计](LONG_DESIGN.md)
- [交互看板](dashboard.html)可用浏览器离线打开。切换动作、地面、波形、候选支撑阶段和轨道后，可分别看跌倒率、净救回、通过率及触限。
- [三维回放](replay.html)可逐帧核对接触、支撑、起身与二次受推。[轻推失败分析](LIGHT.md)和[补测](CHECKS.md)单独披露。
- [独立验收](REPORT.md) · [既定口径](PROTOCOL.md) · [研究记录](PROGRESS.md) · [相位、支撑与落点](PHASE.md)
- [冻结源码](frozen/controller.c) · [身份锁](frozen/lock.json) · [主要参数](frozen/settings.json) · [复核说明](REPRODUCE.md)
- [开发指标](development.csv) · [验收统计](results/totals.json) · [全身反例](results/full-discordant.csv) · [逐例证据](evidence/)

默认控制器与真机均未改动。完整恢复服务依赖外部任务管理和场地许可。所有结果来自模拟，不能用于推断硬件可靠性。
