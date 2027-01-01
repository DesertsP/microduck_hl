# 抗扰动与自主恢复

本模块研究双足机器人受推后的连续补步、倒地保护、获准起身和原任务续行。候选以 50 Hz 纯 C 运行，RL 仅用于离线研究和性能对照。

- [三方指标对比](compare.html)和[逐帧回放](evidence/blind/review.html)可下载后在浏览器打开。选择“只看运动”可排除站立和急停。
- [验收报告](REPORT.md) · [补充测试](CHECKS.md) · [分阶段轨迹对比](PHASES.md) · [研究与合并记录](PROGRESS.md)
- [冻结源码](frozen/impulse.c) · [版本清单](frozen/lock.json) · [离线复现](INTEGRATION.md) · [研发记录](DEVELOPMENT.md)

候选没有通过零新增跌倒验收。主分支保留离线研究及证据，默认控制器未切换。
