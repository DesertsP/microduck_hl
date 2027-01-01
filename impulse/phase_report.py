"""Generate the phase table from the verified records, retaining denominators."""
from .statistics import *
from .phase_groups import main as classify
def generate(name):
    path=OUT/name
    classify(name)
    doc=json.loads((path/'phase_metrics_groups.json').read_bytes())
    groups=doc['groups']
    lines=['# 三方与各自无推力对照的差异','',
      '正式验收后补做的解释性回放，未调参。7,776 条有施力条件与各自同机零扰动轨迹逐一对齐，三方共重算 27,216 个回合。按策略核对原始 96 列哈希和施力前每帧相等。每一窗只保留三方受推与各自零扰动六条轨迹截至窗末均未越过子步跌倒阈值的条件。各窗样本可能不同，越靠后越偏向能站稳的样本。','',
      '每格依次为父版 / 候选 / RL 的中位数。角速差先对横滚与俯仰角速度向量作同帧差，再取模和窗内最大值。脚位差取两脚平面位置相对各自无推力参考的最大距离。髋膝为髋俯仰与膝四轴，头颈为四轴。两者均取限幅后目标相对参考的最大绝对差，使用 78–91 列。与外部首达延迟使用的滤波后、限幅前目标口径不同。','',
      f"355 条揭盲反例中的 79 条 RL 无硬失败样本，有 {doc['execution_test_mismatch']} 条候选与 RL 支撑分类不同。三方同支撑要求三者施力前实际分类都相同。分类相同仍不保证步态历史相同。该样本内 3 条施力前就已跌倒，保留在原分母，按有效窗口排除。",'',
      '完整分层见 [分组数据](evidence/blind/phase_metrics_groups.json)。按各自支撑分层时，例如 test_right 表示按候选右脚支撑选取同一批三方配对，execution_left 表示按 RL 左脚支撑选取。原始分窗文件另存于 [逐条记录](evidence/blind/phase_metrics.jsonl.gz)。','']
    lines+=['同支撑反例里，前 100 ms 角速差中位数为候选 0.524、RL 0.608 rad/s。到 100–300 ms 则为 1.220 和 0.926 rad/s，脚位差接近。300–600 ms 的有效 27 条里，RL 脚位差更大，候选 83.8 mm、RL 98.6 mm。不能从前段小位移推论全程应缩小补步。运动组同支撑 1,973 个有效条件在 100–300 ms 的角速差为 1.065 和 1.045 rad/s，差距小于精选反例。','']
    for key,label in [('motion','运动组，排除站立和急停'),('neck79','头先触地反例中 RL 无硬失败'),('RL_strict','运动组中候选跌倒且 RL 完整通过'),('reverse','运动组中 RL 跌倒且候选未倒')]:
        lines+=['## '+label,'','| 条件 | 窗口 ms | 有效 / 总数 | 角速差 rad/s | 脚位差 mm | 髋膝差 rad | 头颈差 rad |',
                '|---|---|---:|---:|---:|---:|---:|']
        for subset,title in [('any','全部'),('matched','同支撑')]:
            if subset not in groups[key]:continue
            z=groups[key][subset]
            for i,v in enumerate(z['windows']):
                def fmt(j):
                    if not v['n']:return '—'
                    return ' / '.join(format(v['median'][a][j],'.3f') for a in ['base','test','execution'])
                lines.append(f"| {title} | {[0,100,300,600][i]}–{v['end_ms']} | {v['n']} / {z['n']} | "+' | '.join(fmt(j) for j in [4,1,2,3])+' |')
        lines.append('')
    lines+=['## 解读限制','',
        '侧线程补充的同机无扰动髋膝参考替换实验中，前 300 ms 左转跌倒 6/26，右转 0/13。按 RL 支撑分组，右单足 4/16、左单足 1/12、换脚 1/25、双足 2/26。扩至前 600 ms 左转 20/26、右转 7/13。示例 296 对应 8311023、左转右支撑、持续推 0.44 N·s。小样本经过按结果筛选，不能据此认定机器有固定左右差异。后续开发宜用新机器做左右转与支撑阶段的镜像配对。','',
        '复现时在完整工作树对已有正式回放前缀依次运行 python -B -m impulse.phase_vectors audit01 与 python -B -m impulse.phase_groups audit01。正式绩效、盲测结论与此诊断分开。']
    (HERE/'PHASES.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
if __name__=='__main__':generate(sys.argv[1])
