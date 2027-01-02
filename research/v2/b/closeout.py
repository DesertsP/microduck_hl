"""Write the research archive audit after U76 has sealed. No simulation."""
import json
from .archive import HERE,create
from .ledger import summarize
def number(v):return f"{v:,}"
def main():
    root=HERE/'evidence'
    a=summarize()
    assert a['all_pairs_recomputed']['u76']==4480
    create(root/'ledger.json',(json.dumps(a,indent=1)+'\n').encode())
    d=json.loads((root/'u76-cross.json').read_bytes())
    t=d['overall']['totals'];m=d['groups']['kind']['mat']['totals']
    audit=json.loads((root/'u76-cross-audit.json').read_bytes())
    q=audit['counters']
    c=a['screening_and_pressure_only']
    r=a['rows_by_stage'];b=a['batches_by_stage']
    low=q['passed-fast']
    quiet=q['passed<8']
    changed=[k for k,v in d['net_pass_by_surface']['u76'].items() if v<0]
    readable='、'.join(changed) if changed else '无'
    table='\n'.join(f"| {v} | {b[k]} | {number(r[k])} |" for k,v in {
        'probe':'时机和动作通路探针','screen':'常规开发候选，含全部重算的交叉组','expand':'本路线自行采集 q09',
        'pressure':'附加物理压力与耐久候选','teacher':'相同起点的教师动作对照','cases':'已披露反例及其附加诊断'}.items())
    doc=f"""# B 路线归档核对

核对范围为本路线单独登记的开发物理仿真。主线正式留出、其他路线、历史正式成绩和真机不在范围内。所有版本筛选仅限开发数据。按独立门槛判断时，B50、B76、B80、B81 都已有新增硬失败的反例，复核结果见[决策日志](README.md#长行与不均匀垫反例)。B71 只是晚收步专项，不能与任何其他候选的单项成绩相加。

## 最后一批预选前交叉验证

[B76](b76.py) 及[参数](b76.json) 在 BU 采集前固定。BU 在 9636000–9636127 的 128 台新开发个体上执行 5 类命令和 7 类地面，[q09](evidence/bu/design.json) 和[统一 B76](evidence/u76/design.json) 分别重算全部 4,480 条。原控制器的传感器、动作限制、物理和验收逻辑均不变。已排队时发现的其他开发反例单独记录，未因此调整本批候选。

| 配对指标 | q09 | B76 |
|---|---:|---:|
| 全部跌倒 | {t['base_fall']} | {t['fall']} |
| 标准垫跌倒 / {m['n']} | {m['base_fall']} | {m['fall']} |
| 全部完整通过 | {number(t['base_pass'])} | {number(t['passed'])} |
| 标准垫完整通过 | {m['base_pass']} | {m['passed']} |

[汇总](evidence/u76-cross.json)中 B76 介入 {t['active']} 条，免跌 {t['rescued']}，完整救回 {t['full_rescue']}。新增跌倒 {t['new_fall']}，新增硬失败 {t['new_hard']}，原通过木地变轨 {t['protected']}，新增动作突变 {t['new_jump']}。获得完整通过 {t['gained']}，失去完整通过 {t['lost']}。净通过数下降的地面为{readable}。标准垫相对跌倒变化按减幅计算为 {(1-m['fall']/m['base_fall'])*100:.2f}%，免跌 {m['rescued']}，完整救回 {m['full_rescue']}。本组和 V50 的个体不同，不能直接把两组差异归于控制器升级。

[误触发分层](evidence/u76-cross-audit.json)中，执行延迟 ≤20 ms、IMU 无额外延迟的原通过 {low['n']} 例，介入 {low['on_success']}、损失 {low['lost']}。q09 峰倾角低于 8° 的原通过 {number(quiet['n'])} 例，介入 {quiet['on_success']}、损失 {quiet['lost']}。

## 记录边界与计算量

[批次索引](index.csv) 含 {a['batches']} 个完整批次，合计 **{number(a['stats_rows'])} 条已封存物理评分记录**。[机器汇总](evidence/ledger.json) 按原始统计行计数，包括相同条件的反复开发，不等于不同个体、不同工况或独立留出数量。各候选共用的主线 q09 历史不重复计入本路线自行采集量。

| 用途 | 批次 | 封存物理行 |
|---|---:|---:|
{table}

常规和压力候选合计包含 {c['controller_programs']} 份不同哈希的控制器程序、{c['variants_with_repetitions']} 次参数组合登记，含重复使用。参数与工况的笛卡尔积为 {number(c['candidate_case_pairs'])} 对，其中 {number(c['not_resimulated'])} 对在真实基线公开历史中未发现首次介入并复用原分数，{number(c['resimulated'])} 对重跑物理，后者已包含在表格。Y39、Z44、W45、V50、U76 五组逐条件完整重算。

[targets](evidence/targets.json) 与 [hx](evidence/hx.json) 是两批离线动作查询，共 187,046 与 72,289 个观测样本。hx 用 825 次既有轨迹复演提取观测。这些重复复演及只读诊断没有新增独立评分，不计入表中。未将机内矩阵、参考模型或训练缓存归入仓库。

## 可恢复性

- 使用 `python -m v2.b.verify` 校验索引、程序和参数摘要、固定入口、两份[关键片段](windows.py)及文档链接。开发机可加 `--local` 对比所有本地统计文件原始 SHA-256 和启动记录。使用 `python -m v2.b.ledger` 重建计算量。
- 归档中的 `design.json`、`complete.json` 和 `counts.json.gz` 提供参数、运行条件、计数与校验值。绝大多数全量 `stats.jsonl` 和逐帧数据留在本地。仅持摘要不能还原这些文件。反例另留 `matched.jsonl.gz`，长行和不均匀垫补存必要的 96 列原始片段。跨平台文本换行可能不同，脚本文件摘要按启动时字节记录。
- B00、B01、BX、BY 没有记录实际启动提交。其他批次的 HEAD 是启动时所在节点，工作树可能含未提交实现，复现应同时核对程序和参数摘要。没有把后续提交冒充启动版本。
- 本地旧目录 `runs/v2/b/b43/` 仅有设计和程序快照，未形成物理评分，原任务和等待队列均未被取消或重启。另行产生的单进程补全批次各有独立编号。B67–69、B82–85 等固定草案不计入运行量。末次审计后若新增真实批次，应单列增量，不改本期封存表。
"""
    create(HERE/'AUDIT.md',doc.encode())
    print(a)
if __name__=='__main__':main()
