# MicroDuck Fusion · 四小时离线联合研发

[先读盲测结论](REPORT.md) · [研究记录](RECORD.md) · [打开对比看板](dashboard.html) · [查看同步回放](replay.html) · [验收口径](ACCEPTANCE.md) · [奖励设计](REWARDS.md) · [唯一候选清单](frozen/lock.json)

从 a167565 独立开发，不替换主线默认控制器。控制周期 20 ms。已导出两个分开编译的 C 单元，分别用于运动和坐立。各自保留原参数接口、单独状态及相同的联合参数，离线桥接代码负责传递控制权。无运行时 Python、模型推理和外部权重文件依赖。依旧需要项目现有的机器人参数表、观测数据、仿真或上层任务调用。冻结版交付覆盖仿真。手柄版已有独立真机服务接入及现场试验，详见 [手柄遥控版](../fusion_manual/README.md) 和 [部署流程](../fusion_manual/DEPLOY.md)。

## 本地查看与复算

看板和回放可直接在新版 Edge 或 Chrome 打开，无网络依赖。数据包含逐回合事件、动作哈希、部分三维轨迹和 5 ms 诊断的聚合值。核验和导出只需 Python 3.12 标准库，在仓库根目录执行下列命令。导出目录中的同名文件已存在时拒绝覆盖。

```powershell
python -I -B fusion/portable.py
python -I -B fusion/portable.py --extract local/fusion-export
```

便携包中的 frozen/walk.c.gz 与 frozen/sit.c.gz 是原始纯 C 源码的无损压缩。两份源码存在同名 ABI，按两个动态库分别编译。使用项目 sim/native.py 的编译环境和 v2/g37/original 的既有增益。坐起用 sit 单元的 duck_action 和 brake_transfer，随后用 walk 单元的 candidate。全程服务用 walk 单元的 task_r，传入独立的任务身份、序号与环境许可。禁止把两个库的裸状态指针互换。完整样例见 chain.c、chain.py 和 events.py。候选直接加载导出的常量，与搜索时动态传参版本核对了 34 个开发条件的轨迹哈希。封版后又以独立编译的 C 单元[复跑全部 46,668 条候选轨迹](static_recheck.json)，输出哈希逐条一致。

安装 NumPy 后可从已归档证据复算结果。浏览器测试另需 Playwright 和本机 Edge。

```powershell
python -B -m fusion.audit
python -B -m fusion.supplement
python -B fusion/browser_test.py
```

audit.py 输出 results.json，顺序为 soft、Fusion、G37 + RR01、RL 执行版。坐立和同起点的不同顺序见 evidence/manifest.json。supplement.py 处理迟到指令、许可时刻、机械测量与续行失败分类，机械数组顺序为 soft、Fusion、RL。evidence/hashes.json 为正式验收哈希，evidence/extra.json 为追加诊断哈希。已冻结的主判与追加诊断不可混算。复算轻推需原仿真依赖，可通过 python -B -m fusion.weak count 读取新机器归档。

## 方法和限制

1. collect.py 取得 1,344 组开发轨迹。步行教师输入重建后动作逐元素最大误差为零。fit.py 拟合局部分区线性反馈，harvest.py 记录候选内部真实动作历史再离线查询教师，relabel.py 要求同一前缀起身接管轨迹动作一致。seated.py 从 262 个坐立教师成功片段拟合未来 80 ms 关节运动。GPU 用于分区和距离计算，仿真与固定 ONNX 使用 CPU。
2. flow.c 和 step.c 将运动反馈、载荷分配、髋膝踝制动和头颈配平串入同一控制更新。起身根据姿态和角速融合有效任务，不等待单独站稳阶段。失去许可、身份变更和撤销由独立任务逻辑处理。保留显式服务状态和已有抗扰步态，连续融合仍存在动作交接点。
3. search.py、evolve.py、frontier.py 共运行 315、370、140 轮，每轮混合动作和多类扰动，同一候选所有动作参数共同参与竞争。各轮使用完整轨迹；最后一组把全任务进展和复跌加入回报。搜索日志记录不同时间点的实验版本，复现过程需匹配版本，不能将历史输出描述为当前脚本逐位重跑的结果。
4. 第一组独立复评 17 个版本，补充联合搜索后在新机器复评 10 个版本。保留两批独立复评，首轮位于 history，最终见 arms.json、selection.json。最终第 5 号为唯一候选。13:18 封版，随后才做 113 段盲测。冻结脚本依赖本机私有仿真资产、教师模型、开发缓存和编译器。便携核验与导出不依赖这些资产。
5. 所有动作联合优化，运行时保留运动和坐立两套接口及各自的授权边界。未穷尽所有倒姿、连续多次跌倒后的重复起身或所有硬件故障。当前控制沿用单次服务尝试约束，内部回正后再跌可能阻断。站起成功不能代替稳定续行；坐姿的意图识别依赖上层动作槽。详见报告中的剩余风险。

## 附加验证

- python -B -m fusion.check 重新计算两轮候选排名、任务分母、冻结身份和正式结果。history 中两组复评压缩文件只保留判定字段。三份 joint 日志是搜索代价和提案，不能当成独立试验的通过率。
- python -B -m fusion.static_test 需要整套本地仿真环境，解压冻结 C，按原任务顺序重新仿真并逐条核对输出。不会重新训练或挑选候选。
- 许可敏感性、截止后迟到包、连续坐立、机械诊断和机制移除试验不参与原始排名。弱扰动追加组详见 [LOW.md](LOW.md)。动态权重拟合与追加诊断依赖的本地开发缓存未随仓库交付。
