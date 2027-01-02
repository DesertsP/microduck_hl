# 主线程复核与集成

研究分支 research/impulse12 基于 def52a8。核心代码与证据位于 advance，仓库首页、文档索引和测试提供对应入口。合并研究记录与切换默认步态分开处理。先核对 [登记](PROTOCOL.md)、[冻结清单](frozen/lock.json)、[统计报告](REPORT.md) 和失败样本。开发产物在本机 runs/advance，独立留出逐例数据在本模块 evidence，二者严格分开。旧专项的 83 开头样本和已揭盲反例未用于新一轮拟合。

## 直接核验归档

无需 ONNX 或仿真器即可核对配对时差、冻结文件和主要统计。请在仓库根目录使用 Python 3.12。

```powershell
python -B -m advance.paired_recovery
python -B -m unittest discover -s tests -p test_advance.py
```

完整仓库测试还需按 [复现指南](../docs/REPRODUCE.md) 准备本地资产。历史仿真器只在两组单元测试里使用固定时钟，另测截止后拒绝执行。正式计时与验收脚本保持原样。

## 离线复核

Windows PowerShell 在仓库根执行。Python 环境版本见冻结清单，实测环境为 3.12.9、MuJoCo 4.2.0、NumPy 2.5.5 和 ONNX Runtime 1.32.0。使用仓库锁定的 triton-windows 内置 TCC 和物理资产。三方复现需要同级目录 microduck_heuristic/local/model/policy.onnx。模型 SHA256 为 1cbf8730eadd75a5704332c9f3c10f60bfa9412135b907831c9dbd731ce1795f，不随研究分支分发。不要代换另一个策略槽。

```powershell
$py = "..\microduck_hl_v2\sim\.venv\Scripts\python.exe"
$env:PYTHONUTF8 = "1"
& $py -B -m advance.verify
& $py -B -m advance.totals official
& $py -B -m advance.diagnostics
& $py -B -m advance.weak
& $py -B -m advance.panel official
```

首行模块检查参数、资产、引擎和逐例压缩记录的摘要。统计模块按设计顺序校验，再生成 results 下的 CSV 和 JSON。看板完全离线。额外运行以下命令可用独立工作进程抽取 108 台个体的全部条件，重放两轨三方和部分服务案例，逐字段核对包含轨迹哈希的记录。

```powershell
& $py -B -u -m advance.verify 8
```

若需要全量重算，单独输出到一个新目录。重算的压缩文件头、时间记录和进程数可不同，应对比解压后的逐例轨迹哈希与指标。无需重新训练、生成源码或再次冻结。

```powershell
& $py -B -u -c "import advance.gate as g; g.RESULT=g.STORE/'independent-replay'; g.RESULT.mkdir(); g.run('all',10)"
```

## 纯 C 接口

- [controller.c](frozen/controller.c) 已包含原控制器、反馈常量、救险策略和恢复服务，单独编译。不要拼接另一份 merged.c。使用 [原参数](../policies/night01_main/constants.bin) 的 little-endian double 数组并由 duck_check 校验。进程启动时用 tune 装入 lock.json 中 metadata.gains 的 12 个 double，之后只读。每个实例独占初始清零的 4,096 个 double。周期 20 ms，观测 61 个 double，输出 14 个相对 home 的目标。每周期只调用一个入口，非零返回时禁止写入目标。
- adaptive 用于 G37 + RR01 对照。candidate 用于不含授权起身服务的闭环测试。task_r(p,s,o,u,flags,bits,token,sequence) 接收任务包和外部许可。手动和自主使用不同标志。与原服务相比新增 OPEN_R 位 1024，表示上层已确认补步与机身活动空间。旧版上层不能直接替换。仿真只在模拟空旷场地中显式置位。真实场地判断、定位、路径重规划、总线和硬件急停均未接入。
- 停止和撤销锁存旧任务。控制器能在零任务指令下主动补步，物理停止需要时间。获准起身后先验证稳定，再等待新的连续有效包。手动使用新机身坐标指令，自主需要重新定位、重规划与路径许可。接管或健康故障时禁止恢复。不得借清空控制器状态绕过拒写。
- 纯 C 运行时无 Python、ONNX、神经网络推理和模拟器真值输入。控制只用惯性、关节、前次目标、速度请求和授权状态。离线生成使用 RL 观测、动作标签和仿真反馈。反馈表有 512 个局部线性区，最近 8 个加权，约 1.52 MiB 常量，另有原控制器常量和运行时状态。未量测板载占用、最坏执行时间或真机跌倒保护能力。

## 复查路径

[开发记录](PROGRESS.md) 与 [分组统计](development.csv) 可追溯筛选取舍。最终运行逻辑以冻结源码为准。源模板中的其他实验模式和搜索权重不表示验收时启用。原始回合包含同一机器上各策略独立闭环的哈希，重放使用记录中的 seed、任务、地面、施力帧、方向、波形和冲量。阶段间不要混用分母或把不同候选的成绩拼在一起。

## 补测与复跑

下列命令从归档重算分层统计、失败个案和离线回放。不要开启 Python 的 -O 优化。重放需编译仿真器。

```powershell
& $py -B -m advance.supplement
& $py -B -m advance.rare
& $py -B -m advance.journey_stats
& $py -B -m advance.halt_check
& $py -B -m advance.scenes official
& $py -B -m advance.longview
& $py -B -m advance.presentation_check
& $py -B -m advance.panel official
node advance/panel_check.js
```

- [supplement.py](supplement.py) 校验轻推、镜像和后退的脚本及数据身份，重建两份 summary.csv 和分层表。`advance.extra` 和 `advance.reverse` 也使用这一汇总入口，分别生成轻推与镜像组和后退组表格。带下划线的两个 v1 文件保留原始采集代码字节，供归档核对。
- [recheck.py](recheck.py) 在新进程池按相反的机器顺序运行正式两轨、服务和回归，双轨也将策略顺序反转。使用 `& $py -B -u -m advance.recheck 10` 逐字段核对，进度记录写入 results/recheck.json。仅在独立副本复跑，避免覆盖原始复核时间。
- [fork.py](fork.py) 与 [ablate.py](ablate.py) 的本机开发数据来自 runs/advance 目录中的 stage/control、stage/soft 和分叉试验。该目录体积较大，未纳入版本控制。分支保留实验脚本、逐组统计、正式独立评测和冻结后的各项补测。分叉试验不替换正式记录。
- [journey.py](journey.py) 保持冻结控制器及 RL 参数不变，附加离线任务适配器与观测日志。重跑完整长窗时在另一个空目录归档，例如 `& $py -B -u -c "import advance.journey as j; j.archive(j.locked(), list(j.schedule()), j.STORE/'long-replay', 4)"`。按源文件摘要、逐例观测哈希、控制与上层指令哈希核对。
- [长窗回放](journey.html) 使用浏览器本地 gzip 解压和 WebGL。可核对 [回放索引](journey/gallery.csv) 中的逐条轨迹、控制和指令摘要。动画不用于重新评分。长窗条件与旧 7 秒步行入口不同，只有相同场景内三方可按同条件对比。

最后一行是可选的 Node 看板检查，覆盖双轨 42 种筛选及 9 种长窗分组。halt_check 不带参数只核查归档，包含对两种启发式撤销后旧任务重发的轨迹一致性断言。

独立复跑全部长窗三方条件可用 `& $py -B -u -m advance.journey_recheck 10`。该命令反转条件与策略顺序，另写 journey/recheck.json，建议在独立副本上复跑。
