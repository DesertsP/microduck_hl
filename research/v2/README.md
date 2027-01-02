# Microduck-HL · V2 核心稳定性挑战

后续研究见 [G37 新盲测](g37/BLIND.md)和 [RR01 三方验收](g37/README.md)。下文是上一轮三小时挑战的历史结论。

**[结果总览](REPORT.md) · [交互式配对对照](dashboard/index.html) · [防跌优先的研发规则](rescue/RULES.md)**

S29H 在独立测试的 9,720 对工况中少跌 61 次，没引入新跌倒，木地原通过的 2,365 对轨迹均未变。标准垫相对降幅 23.40%，低于 30% 目标。[另外 128 台开发机器的时延与滤波压力测试](interaction/README.md)暴露了 3 次新增跌倒。设备端未变。

**[防跌优先复评](rescue/OVERVIEW.md)** 中 P37 在 564 台开发机器的 22,864 对工况上救回 398 次，未新增跌倒，3,008 条木地原通过轨迹完全一致。G37 救回 846 次，新增 2 跌。优先保留 P37 做下一轮独立验证，G37 用于研究减少漏救。这些开发成绩不替换 S29H 的独立验收。

当小鸭子从木地板踩上爬爬垫，步行代码能否从自己的关节和惯性读数识别危险，在需要的时候补一步，再把控制权平稳交还？这次实验用相同虚拟个体、命令、初态和干扰比较每个动作。重要的是，原先没摔的那台机器改完后还站得住。

本目录是独立的三小时开发与验证。历史 [experiment01](../experiment01/REPORT.md) 正式分数和[同数据 V2 复算](../experiment01/V2_COMPARISON.md)保持原样。真机 q09 使用的冻结步行内核是本轮仿真对照。本轮不连接设备。另一线程后续服务层测试不计入此处的仿真通过数。

## 先看这些证据

| 问题 | 可复核材料 |
|---|---|
| 防跌优先后哪些版本重新进入评测 | [追加研究](rescue/README.md) · [逐版对照](rescue/OVERVIEW.md) · [风险清单](rescue/risks.csv) |
| 独立验证的分母与保护 | [三面板统计](result/REPORT.md) · [含后退坐起的审计](independent_audit/REPORT.md) · [锁定控制器](final/) |
| 滑移影响了哪些判断 | [独立同数据分级](slip/scenario/FROZEN.md) · [六版开发对照](slip/scenario/README.md) · [曾淘汰版本](rescue/history/README.md) · [A/B 历史](rescue/ab_history/README.md) |
| 试验前约定了什么 | [预注册](PROTOCOL.md) · [时间线与淘汰原因](PROGRESS.md) |
| 降速是否足够 | [调速、步幅、回到硬地的配对分析](speed_review/README.md) |
| AI 改动了哪些控制算法 | [策略与演变](ROUTES.md) · [A 预测与制动](a/README.md) · [B 支撑与落脚](b/README.md) · [组合方式](either.py) |
| 哪些候选在换机器后失效 | [384 台机器配对对比](CROSS.md) · [B 路审计](b/AUDIT.md) · [资格核对](qualification_review/README.md) |
| 救回后为什么仍然不合格 | [连续承重滑移复盘](slip/README.md) · [承重切换的计分方式](../experiment01/score.py) |
| 时延、供电、掉帧怎么影响反摆 | [同机专项和曲线](reversal/README.md) · [冻结策略对照](reversal/locked/REPORT.md) · [扩大复核](interaction/README.md) |
| 其他动作会退化吗 | [后退与坐起回归](regress/README.md) |
| 原始证据在哪里 | [主线批次](EXPERIMENT_REGISTRY.csv) · [A 批次](a/index.csv) · [B 批次](b/index.csv) · [评测统计说明](summary/README.md) |

## 评测口径

1. 保存原始物理、时限和评分。独立试验沿用当时的预注册条件，包括新增连续承重滑移超过 50 mm 的否决。用户随后要求防跌优先，研发改为先比较逐对新增跌倒、木地保护和救回数，滑移按 30 / 50 / 80 / 100 mm 分档，保留所有事件供复核。单一滑移超线不阻止一个版本参加后续研究。完整通过仍检查实际完成、承重、换脚、过界与收稳。
2. 木地代理原通过的每一对必须保持逐帧 96 列哈希。已失败的木地样本允许修复。木地仿真没有使用实测地板参数，不代表现场通过率。
3. 主目标是标准垫跌倒相对降幅，30%、60%、90% 为三档。未跌倒、完整通过、原先跌倒且现在完整通过分别统计。其他地面、指令和硬件压力不能与标准垫互相抵扣。
4. 同一份 C 和参数要跑齐各面板。开发筛查可以只重算首次动作或保护分歧之后受影响的回合，每个这样的回合从头闭环仿真，保留原有物理和传感器历史。真正的独立验证始终全量从头仿真，不能拼接局部成绩。
5. 跌倒样本上的前瞻时间、触地、支撑、真实姿态和地面信息用于离线解释。候选控制只接收 61 个公开通道和自己的历史。局部线性增益、二次多项式和门槛来自开发数据及离线对照，运行时没有 ONNX 路径。训练时查询 ONNX 的分支在各自索引标出。

## 怎样审核

在项目根目录使用 [sim 的锁定环境](../sim/README.md)。批次按独占创建，复制测试时使用新名称。下面的命令只读 Git 中的证据，无需机器人或原始模型。

```powershell
$py = '.\sim\.venv\Scripts\python.exe'
& $py -B -m v2.record --check
& $py -B -m v2.check v2/evidence/parity01 --parity
& $py -B -m v2.check v2/evidence/pre24_main
& $py -B -m v2.slip.review
& $py -B -m v2.reversal.compare --out v2/reversal/results --check
& $py -B -m v2.summary --main v2/evidence/pre24_main --stresses v2/evidence/pre24_stresses --forward v2/evidence/pre24_forward --actor C70T --out runs/v2/review_example
```

第三条有意复核已被否决的 C70T。退出码 1 说明新失败真实存在，退出码 2 才表示证据或调用有问题。综合报告命令的退出码仅标识报告生成是否成功，判断见报告及 manifest。

### 仅从归档重建本轮结果

下列命令都不运行物理。最后的交互表可用本地浏览器打开。可选的 Node 测试核对筛选、配对计数和重置。

```powershell
& $py -B -m v2.summary --main v2/evidence/final_main --stresses v2/evidence/final_stress --forward v2/evidence/final_forward --actor S29H --freeze v2/final/freeze.json --out v2/result --check
& $py -B -m v2.qualification_review --archive pre63 --archive broad64 --frozen v2/final/freeze.json v2/evidence/final_main v2/evidence/final_stress v2/evidence/final_forward v2/regress/evidence/final --regress-count 32 --protocol v2/PROTOCOL.md --out v2/independent_audit --check
& $py -B -m v2.speed_review.report --batch v2/evidence/final_main --out v2/actual_speed --check
& $py -B -m v2.slip.scenario.review
& $py -B -m v2.slip.scenario.frozen_review
& $py -B -m v2.reversal.candidate --check v2/reversal/locked
& $py -B -m v2.interaction.review
& $py -B -m v2.dashboard.build --check
node v2/dashboard/check.mjs
& $py -B -m v2.rescue.panels
& $py -B -m v2.ledger
```

资格复核退出码 3 表示独立保护满足、标准垫降幅未达目标。16 台开发机收步专项退出码 1 表示不均垫通过数下降。其余检查应正常退出。

### 归档范围

[计数与校验](ledger.py)核对到 1,589,982 个物理仿真回合，含对照、调参、重复测试和消融。独立评估只占 28,400 回合。主线、A、B、后退坐起四项合计 1,488,754，另有两组低速反摆共 2,304、扩域预试 364、扩域 46,592、两批滤波共 43,008、P37 追加 8,960。统计不重复计入复用的基线或原样复算。

- 主线 [record.py](record.py) 复核清单、参数、源文件和原始统计 SHA-256。全量批次逐项核验样本完整性、机器条件和评分；预筛按回合键、实际重算数与哈希核验。新源代码可在各批次 `source.c` 中找到。启动提交和本批次确切源码分别保存。A、B 目录各自说明其物理回放和受控输入的留存范围。
- 主线 `stats.jsonl.gz` 是逐回合统计，非逐帧真值。离线观测缓存、所有轨迹文件、编译缓存和 ONNX 没有整体提交。B02 支撑头文件按提交 3b564b5 提取，使用带 Git 历史的工作树重建。原模型使用本地已核验的授权副本。
- 仅有摘要的输入需要用原种子、模拟器和参数重建，不能从哈希还原。部分旧脚本保留了运行环境的本机路径，可以在仓库根目录使用 `python -m` 模块名代替。物理回合数包含对照、调参与反事实复跑，同一虚拟机器或同一轨迹可以被多次计入工作量。
