"""Post-hoc sensitivity report only. No physics, tuning, network or writes by default.
From the repository root: python -I -S -B -X utf8 experiment01/review/v2_compare.py
Use --output NEW.md for an exclusive-create copy. Python 3.12 stdlib.
"""
import argparse
import csv
import gzip
import hashlib
import itertools
import json
import math
from collections import defaultdict
from pathlib import Path
from statistics import median

ACTORS = ('export', 'execution', 'code')
LABEL = dict(zip(ACTORS, ('NN 导出', 'NN 执行', 'Code')))
CORE = {'short12':'短测 0.12', 'short16':'短测 0.16', 'short20':'短测 0.20',
        'stand':'600 秒站立', 'long16':'10 m 低档', 'long20':'10 m 高档', 'cycle':'50 次起停'}
OMNI = dict(zip('forward back left right ccw cw arcL arcR mixL mixR reverse lateral pivot blend'.split(),
                '前进 后退 左移 右移 原地左转 原地右转 左弧线 右弧线 前左混合 后右混合 前后反转 横移变向 原地换向 五段混合'.split()))
DIGEST = 'd2e91a4a0bfa6e7546921e781ced73a429b1afaf3049cbcee98fd97b86b0e0c0'


def check(test, msg):
    if not test:
        raise ValueError(msg)


def passed(r, *, basic=False, stand='net', stop=40, lateral=0.5, compliance=False):
    """Reclassify recorded outcomes. Preserve all failure flags except the named ones."""
    if compliance and 'limit' in r['hard']:
        return False
    flags = set(r['hard']) - {'limit'}
    errors = set(r['errors'])
    if r['task'] == 'stand':
        if stand != 'original':
            flags.discard('slide')
        if stand == 'net' and max(r['foot_net']) > 0.05:
            return False
    elif r['task'] == 'cycle':
        errors.discard('p95')
        if stop is not None and r.get('stop95', math.inf) > stop / 1000:
            return False
    elif r['task'] == 'long':
        errors.discard('lateral')
        if r['peak_lateral'] > lateral:
            errors.add('lateral')
    if basic and r['task'] in ('short', 'long'):
        errors -= {'heading','lateral'}
    return not (flags or errors)


def count(rows, **kw):
    return sum(passed(r, **kw) for r in rows)


def share(n, d):
    return f'{n}/{d} ({100*n/d:.2f}%)'


def grade(n, d):
    return next((f'≥{v}%' for v in (99,95,90) if n*100 >= v*d), '<90%')


def p95(a):
    x = sorted(a)
    i = .95 * (len(x)-1)
    lo = int(i)
    return x[lo]+(x[math.ceil(i)]-x[lo])*(i-lo)


def collect(root):
    base = root/'experiment01'
    f = root/'runs/official01/stats.jsonl'
    archived = base/'checkpoints/formal01/data/official01/stats.jsonl.gz'
    buf = hashlib.sha256()
    audit = json.loads((base/'evidence/traces_official01.json').read_bytes())
    check(audit['stats']==DIGEST, 'official digest changed')
    walk = json.loads((base/'evidence/official01_walk.json').read_bytes())
    skill = json.loads((base/'evidence/official01_actions.json').read_bytes())['skills']
    limits = defaultdict(list)
    with (base/'evidence/official01_limits.csv').open(encoding='utf-8-sig',newline='') as src:
        for v in csv.DictReader(src):
            limits[v['group'],v['policy']].append(v)
    sizes = [0,0]
    def stream(inp):
        for line in inp:
            buf.update(line)
            sizes[0] += 1
            yield json.loads(line)
    result = {}
    with (f.open('rb') if f.exists() else gzip.open(archived,'rb')) as raw:
        for name, block in itertools.groupby(stream(raw),key=lambda r:r['group']):
            sizes[1] += 1
            if name.startswith('rise-'):
                continue
            d = defaultdict(list)
            for r in block:
                if r['policy'] in ACTORS:
                    d[r['policy']].append(r)
            check(name not in result and 'code' in d, name)
            n = 1024 if name in CORE else 256 if name.startswith('stress-') else 768
            check(len(set(r['seed'] for r in d['code'])) == n,name)
            for policy,rows in d.items():
                check(len(rows)==n,name)
                base_keys = ('schedule','seed','family','group')
                keys = base_keys + (('pair',) if name in walk else ('world',))
                check(all(all(x[k]==y[k] for k in keys) for x,y in zip(rows,d['code'],strict=True)), name)
                check(all(r['success']==(not r['hard'] and not r['errors']) for r in rows), name)
                check(all(r['success']==passed(r,stand='original',stop=30,compliance=True) for r in rows),name)
                before = sum(r['success'] for r in rows)
                expected = (walk[name]['actors'][policy]['pass'] if name in walk
                            else skill[name+'/'+policy]['passed'])
                check(before==expected,(name,policy))
                after = [passed(r) for r in rows]
                fam = [sum(b for b,r in zip(after,rows) if r['family']==x) for x in range(4)]
                check(all(sum(r['family']==x for r in rows)==n//4 for x in range(4)), name)
                a = d['code']
                wins = sum(passed(c) and not z for c,z in zip(a,after))
                losses = sum(z and not passed(c) for c,z in zip(a,after))
                check(wins-losses==count(a)-sum(after),name)
                v = dict(n=n,before=before,after=sum(after),fam=min(fam),wins=wins,losses=losses,
                         falls=sum('fall' in r['hard'] for r in rows),
                         hard=sum(bool(r['hard']) for r in rows),
                         limit=sum('limit' in r['hard'] for r in rows),
                         only_limit=count(rows,stand='original',stop=30),
                         compliant=count(rows,compliance=True))
                result[name,policy]=v
                if name in CORE:
                    lim=limits[name,policy]
                    check(len(lim)==14 and int(lim[0]['any_over'])==v['limit'],(name,policy,'limits'))
                    v.update(frames=int(lim[0]['unique_frames']),
                             worst=math.degrees(max(float(z['worst_rad']) for z in lim)),
                             duration=max(int(z['max_consecutive_frames']) for z in lim),
                             tilt=p95(r['tilt'] for r in rows),
                             slip=p95(r['slip']*1000 for r in rows),
                             protected=count(rows,stand='original',stop=30))
                    if name.startswith('short'):
                        check(all(r['ticks']==350 for r in rows),name)
                        v.update(basic=count(rows,basic=True),course=count(rows,basic=True,compliance=True),
                                 dx=median(r['dx'] for r in rows),
                                 ratio=median(r['dx']/(4*r['vx']) for r in rows),
                                 high=sum(r['dx']>=.8*4*r['vx'] for r in rows),
                                 lateral=p95(abs(r['dy'])*1000 for r in rows),
                                 yaw=p95(abs(r['yaw']) for r in rows),
                                 stop=p95(r['stop']*1000 for r in rows))
                    elif name=='stand':
                        v.update(noslide=count(rows,stand='omit',compliance=True),
                                 foot=p95(1000*max(r['foot_net']) for r in rows),
                                 drift=p95(1000*r['peak_displacement'] for r in rows),
                                 slides=sum('slide' in r['hard'] for r in rows))
                    elif name=='cycle':
                        complete=[r for r in rows if 'truncated' not in r['errors']]
                        v.update(ladder=[count(rows,stop=t) for t in (30,35,40,50)],
                                 strict40=count(rows,stop=40,compliance=True),
                                 stop=median(r['stop95']*1000 for r in complete),full=len(complete))
                    elif name.startswith('long'):
                        v.update(basic=count(rows,basic=True),advanced=count(rows,lateral=.3),
                                 full=sum('distance' not in r['errors'] for r in rows),
                                 peak=median(1000*r['peak_lateral'] for r in rows),
                                 laterr=sum('lateral' in r['errors'] for r in rows),
                                 yawerr=sum('heading' in r['errors'] for r in rows))
    check(buf.hexdigest()==DIGEST and sizes==[89600,95],(buf.hexdigest(),sizes))
    check(len(result)==((7+14)*3+15*2),len(result))
    check([result['cycle',p]['after'] for p in ACTORS]==[748,508,1003], 'cycle')
    check([result['stand',p]['after'] for p in ACTORS]==[752,716,1015], 'stand')
    check([sum(result[g,p]['falls'] for g in CORE) for p in ACTORS]==[0,0,9], 'fall counts')
    return result

def report(d):
    out=[]
    def prose(text):
        if out and out[-1]:
            out.append('')
        out.extend([text.strip(),''])
    def row(*values):
        out.append('| '+' | '.join(map(str,values))+' |')
    def table(labels):
        out.append('')
        row(*labels.split())
        row('---',*(['---:']*(len(labels.split())-1)))
    def line(group,metric):
        return [metric(d[group,p]) for p in ACTORS]
    def val(v):
        return share(v['after'],v['n'])
    def group_sum(keys, field, policy):
        return sum(d[k,policy][field] for k in keys)

    prose("""# Microduck HD1910 · V2 仿真对比报告

**Code Policy 在短程直行中的横向偏移和停距更小。NN Policy 的两种配置在七项核心测试中均未跌倒，Code Policy 在长直行倒了 4 次、反复起停倒了 5 次。** 短距离走得准与长时间保持直立需要分别判断。

这是对 official01 的事后复算。使用原来的 37,376 个场景、89,600 条记录，未增加样本、重跑物理、重选版本或改动 V1。新口径在揭盲后提出，不能作为第二次盲测、替代正式验收或用于真机准入。

- **NN 导出** 为主对照 velstand，动作倍率、头部和腿部滤波均为 1。**NN 执行** 为同一模型，依次为 1、0.5、0.7，模拟现场配置，未运行完整 robotd。
- **Code** 为单一冻结包 assembly17 / night01_main，提交 `04378a3`。所有结果都来自这套候选。
- 核心每格 1,024 个体，四族各 256，按相同个体、初态、扰动和地面配对。各项分母包含提前结束者。代码和原版按同一规则计算。

## 1　核心结果

每格为 V2 **综合评分**通过数和比例。站立和起停还考核位置和停距，不能用通过率推算跌倒次数。

- 站立 600 秒，每回合受推 60 次。Code Policy 和 NN Policy（执行配置）各 1,024 回合均未跌倒。后者 308 次未通过均有脚的位置偏移超过 50 mm，其中 91 次机身也超出 50 mm。
- 连续起停 50 次。Code Policy 跑完 1,019 回合，NN Policy（执行配置）跑完 1,024 回合。后者有 467 回合只因停距 P95 超过 40 mm 未通过。[逐项复算](../docs/check_readme.py)

三档短测仍考核直行。长测低、高档分别指 0.16、0.20 m/s。""")
    table("任务 NN导出 NN执行 Code")
    for k,label in CORE.items():
        row(label,*line(k,val))
    prose("""
### 如何读 V2

1. **稳定性** 单列跌倒和非预期支撑等事件。倒地后成功恢复不冲抵已经发生的跌倒。
2. **运动能力** 保留起步、真实换脚、前进与停稳等判据。位置和方向要求另做单因素分析。移动期间的异常滑移、无抬脚滑行、数值错误、非法支撑、控制异常和其他未明确调整的失败均保留。
3. **运动质量** 另报偏移、停距、姿态和指令达成情况。站立用两足各自从初始到末帧的水平净位移较大值 ≤50 mm 代替累计承重路径门槛。50 次起停的回合内停距 P95 调为 ≤40 mm，保留每次 ≤50 mm、末段双足接触和收敛要求。
4. **硬件合规** 原始请求越界单列。V2 只评价已有保护后轨迹，保持所有原始物理保护。V1 仍对请求越界一票否决。V2 通过不代表原始请求合法。

### 通过率分档与最弱族

格内为总体达到的最高分档及最弱族通过数 / 256。90%、95%、99% 仅描述样本比例，安全事件独立判断。最后两列为同机配对的 Code 独过 / 对照独过，双方都过或都失败者均未列入这两数。""")
    table("任务 NN导出 NN执行 Code 对导出 对执行")
    for k,label in CORE.items():
        row(label,*line(k,lambda v:f"{grade(v['after'],1024)} · {v['fam']}/256"),
            *(f"{d[k,p]['wins']} / {d[k,p]['losses']}" for p in ACTORS[:2]))
    prose("""
## 2　门槛敏感性

表内均为通过数，每格分母 1,024。中间两列各自只调整一项。两项同时调整的结果在末列。""")
    table("任务与策略 V1原成绩 仅分离请求越界 仅改任务门槛 V2两项并用")
    for k,label in CORE.items():
        for p in ACTORS:
            v=d[k,p]
            row(label+' · '+LABEL[p],v['before'],v['only_limit'],v['compliant'],v['after'])
    prose("""此表的任务门槛仅调整站立和反复起停，三档直行短测及两档 10 m 没有改变任务门槛。以 NN 执行的连续起停为例，只调整停距有 454 条通过，把请求越界分列后有 508 条。后者含 54 条触发限幅的记录。

### 受扰站立

持续 600 秒、60 次 0.09 N·s 冲量。保留峰值倾角 ≤12°、基座离起点最大位移 ≤50 mm、每次撤力后 1.5 秒内回到 4° 并维持 1 秒的要求。下表路径、足心净移和基座最大位移为跨个体 P95，单位 mm。""")
    table("策略 原滑移失败数 只撤累计滑移门槛 只改足心净移 V2通过数 路径 足心净移 基座最大位移 峰值倾角P95")
    for p in ACTORS:
        v=d['stand',p]
        row(LABEL[p],v['slides'],v['noslide'],v['compliant'],v['after'],
            *(f"{v[x]:.2f}" for x in ('slip','foot','drift')),f"{v['tilt']:.2f}°")
    prose("""原连续承重路径会累加往返微滑。足心净位移会漏掉离开后再回原位的情况，两者须并列查看。仅撤累计滑移的结果仍检查请求越界。逐帧足心峰值、快速滑动和真实磨损无法由现有全样本汇总重建，未将其判为通过。

### 短测的基础行走与方向控制

短测含 1 秒静止、4 秒指令、2 秒停令。基础行走临时去掉末端横漂 ≤120 mm 和航向变化 ≤20° 两项，仍需在 1.5 秒内前进 30 mm、至少四次有效换脚、前进 ≥指令积分的 40% 并可靠停止。""")
    table("速度与策略 V1直行 仅去方向要求 V2基础行走 V2直行 前进中位mm 指令达成中位 ≥80%条数 横漂P95mm 航向P95 停距P95mm")
    for k in ('short12','short16','short20'):
        for p in ACTORS:
            v=d[k,p]
            row(CORE[k]+' · '+LABEL[p],v['before'],v['course'],v['basic'],v['after'],
                f"{v['dx']*1000:.1f}",f"{v['ratio']*100:.1f}%",v['high'],
                f"{v['lateral']:.1f}",f"{v['yaw']:.2f}°",f"{v['stop']:.1f}")
    prose("""0.20 m/s 时，NN 执行的基础行走通过 1,017 次，加入方向要求后为 285 次。Code 两项都全过，但实际前进中位数只占请求积分约 63%。达成率取四秒前进量除以请求距离，包含起步时间。≥80% 一列只数距离达标者。缺全样本稳态速度序列，不推算稳态增益。

### 10 m 跨地面直行

保留 120 秒、换脚、收步及绝对航向偏差 P95 ≤10°。全程最大绝对横偏正式 50 cm，进阶 30 cm。距离与收步记录完整表示按时到达并记录完两秒停令，仍可能有收步质量或其他失败。""")
    table("速度与策略 距离与收步记录完整 V2去方向要求 V2正式50cm V2进阶30cm 横偏超标 航向超标 最大横偏中位mm")
    for k in ('long16','long20'):
        for p in ACTORS:
            v=d[k,p]
            row(CORE[k]+' · '+LABEL[p],v['full'],v['basic'],v['after'],v['advanced'],v['laterr'],v['yawerr'],f"{v['peak']:.0f}")
    prose("""原版很多回合没有走到 10 m。去掉方向评分不会改变实际走过的路径，尤其不会把转圈变成沿初始方向前进。最大横偏含截断记录，双方运动长度不同。方向与距离失败可重叠。

### 连续 50 次起停

下表四档使用 V2 的请求越界分列规则。只改 40 mm 一列保留 V1 请求合规要求。最后一列先求每条完整回合的 50 次停距 P95，再取跨回合中位数。""")
    table("策略 完整回合 进阶30mm 35mm 常规40mm 50mm 只改40mm P95中位mm")
    for p in ACTORS:
        v=d['cycle',p]
        row(LABEL[p],v['full'],*v['ladder'],v['strict40'],f"{v['stop']:.2f}")
    prose("""Code 由 304 条升到 1,003 条，物理轨迹完全相同。5 次跌倒仍计失败，另有 16 条未通过。原版导出 748 条 V2 通过中仅 1 条同时满足原请求限位。不要把限幅后的可用性当成请求合规。

## 3　稳定性与请求合规

各格按回合去重。每一列固定顺序为 NN 导出 / NN 执行 / Code。越界幅度为原始请求与裁剪后目标的最大绝对差。最长持续帧数取任一单轴最长连续超限，50 Hz 下每帧 20 ms。""")
    table("任务 跌倒回合 越界回合 越界帧 最大请求超限° 单轴最长帧")
    for k,label in CORE.items():
        row(label,*(' / '.join(line(k,lambda v:f"{v[x]:.2f}" if x=='worst' else str(v[x])))
                    for x in ('falls','limit','frames','worst','duration')))
    prose("""七项核心每策略 7,168 条。两种 NN 均零跌倒，Code 共 9 次，10 m 各 2 次，连续起停 5 次。不能用完成率抵消跌倒。请求超限只说明目标经过裁剪，不能推出真实机械位置、温度、电流或损伤。按原阈值 1e−7 rad 计算。逐轴原表见 experiment01/evidence/official01_limits.csv。

## 4　全方向与动作

全方向每项 768 台。采用原机身坐标命令积分、零指令轴漂移、有效换脚和收步判据，V2 仅将请求越界分列。各格为 V2 通过数 / 跌倒数。""")
    table("动作 NN导出 NN执行 Code")
    for key,label in OMNI.items():
        row(label,*line('omni-'+key,lambda v:f"{v['after']} / {v['falls']}"))
    groups=['omni-'+k for k in OMNI]
    row('14 项合计',*(share(group_sum(groups,'after',p),10752) for p in ACTORS))
    row('跌倒合计',*(group_sum(groups,'falls',p) for p in ACTORS))
    prose("""分母相同的动作合计只描述本组回合，不能代替逐项放行标准。原地转向及弧线的原版效果明显好于其 V1 严格成绩。

### 共同前导和返回静止的动作对照

每格为通过数 / 跌倒标记数。常规 768 台、压力 256 台。横线表示无同契约 ONNX。未以轮足下蹲替代普通脚垫下蹲。倒置类动作的主动接地按技能自身定义计分。""")
    table("动作 原版常规 Code常规 原版压力 Code压力")
    for skill_name in ('sitstand','crouch','idle_chest','ground_pick','kick_left','kick_right','hop_stable','roulade','from_seated'):
        cells=[]
        for group in ('skill-','stress-'):
            for p in ('export','code'):
                v=d.get((group+skill_name,p))
                cells.append('—' if not v else f"{v['after']} / {v['falls']}")
        row(skill_name,*cells)
    prose("""这张表只适用于共同交接条件。参与对比的同契约原版技能每条都触发过请求限位，V1 严格通过为零。原版换回 velstand 前后衔接后，末段平衡显著改善，详见 experiment01/HANDOFF.md。踢球还应比较实际力度。原版左右脚球速中位约 1.31 / 1.35 m/s，Code 约 0.60 / 0.60 m/s。ground_pick 验证触达，未验证抓取。from_seated 为独立坐姿入口。

四向已倒地恢复沿用原判据，Code 确认 3,048/3,072。没有同契约原版，未将 walk 当起身对照。恢复和外部联锁原始成绩不变，见 experiment01/evidence/official01_actions.md。

## 5　复算方法与证据范围

从仓库根目录执行 `python -I -S -B -X utf8 experiment01/review/v2_compare.py`。脚本只用 Python 标准库，默认向标准输出写报告。可用 `--output 新文件名.md` 创建不存在的文件。若脚本与仓库分开存放，使用脚本实际路径并传 `--root 仓库根目录`。

复算优先读取 runs/official01/stats.jsonl，也可直接读 Git 中 experiment01/checkpoints/formal01/data/official01/stats.jsonl.gz。逐组核对策略配对、原分数、分族样本、超限回合数和原始统计摘要。另读 experiment01/evidence/ 下的 traces_official01.json、official01_walk.json、official01_actions.json、official01_limits.csv。未读取隐藏种子、修改历史结果或启动仿真。技能力度和四向恢复引用既有汇总，不参与新分级。

原始统计 SHA-256 为 `"""+DIGEST+"""`。所有结果仅限同一批离线仿真。稳态速度、全时足心轨迹、板端实时性及真实执行器负载证据仍不足。""")
    return '\n'.join(out).replace('\n\n\n','\n\n').rstrip()+'\n'


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root',type=Path,default=Path.cwd())
    ap.add_argument('--output',type=Path)
    args=ap.parse_args()
    text=report(collect(args.root))
    if args.output:
        with args.output.open('x',encoding='utf-8',newline='\n') as f:
            f.write(text)
    else:
        print(text,end='')


if __name__=='__main__':
    main()
