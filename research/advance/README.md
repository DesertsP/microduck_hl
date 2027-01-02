# MicroDuck 运动抗扰动与自主恢复

这里可以对比同一只模拟机器人受推后的三种表现，分别来自原主线 G37 + RR01、纯 C 候选 soft 和固定 RL 执行版。控制器每 20 ms 根据观测和历史调整支撑、落点与保护动作。倒地后的任务管理使用外部许可和新的有效指令。

## 查看结果

将仓库下载到本地，用浏览器打开 HTML 即可。回放使用 WebGL，24 秒版还需要支持 gzip 流解压的浏览器。

| 关心的问题 | 交互入口 | 结论与判据 |
|---|---|---|
| 哪些推力、动作或地面更容易跌倒 | [三方看板](dashboard.html) | [正式报告](REPORT.md) · [九档验收登记](PROTOCOL.md) |
| 为什么轻推也会失稳 | [原始案例与服务回放](replay.html) | [失败逐例](LIGHT.md) · [扩样、后退及消融](CHECKS.md) |
| 跌倒后能否站起、续行或停稳 | [24 秒三方同步回放](journey.html) | [长窗报告](LONG.md) · [试验设计](LONG_DESIGN.md) |

**使用边界**　候选只供离线研究。九档中七档达到目标，最轻两档未达标。起身途中收到停止信号会中断恢复。仓库默认策略保持不变，模拟结果不能证明真机可靠性。

## 阅读代码与复核

| 用途 | 入口 |
|---|---|
| 查看纯 C 运行时 | [冻结源码](frozen/controller.c) · [参数](frozen/settings.json) · [模型与依赖锁](frozen/lock.json) |
| 理解离线训练与选优 | [研究记录](PROGRESS.md) · [步态消融](PHASE.md) · [开发指标](development.csv) |
| 核对首跌 | [评测入口](gate.py) · [统计](results/totals.json) · [配对分歧](results/full-discordant.csv) · [原始记录](evidence/) |
| 核对恢复与停止 | [长窗仿真](journey.py) · [配对时差](paired_recovery.py) · [停止分叉](halt_check.py) · [逐例记录](journey/cases.csv) |
| 重新生成或验证 | [复核说明](REPRODUCE.md) · [正式复跑](results/recheck.json) · [长窗复跑](journey/recheck.json) |

在仓库根目录运行 `python -m advance.paired_recovery`，可直接从已归档的长窗轨迹记录复算起身时差、头部累计冲量和复跌时序。此命令只依赖 Python 标准库，不会启动仿真。
