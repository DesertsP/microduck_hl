"""Audit the disjoint 384-machine development replication, including all
baseline cases in each denominator. This is a replay screen, not a holdout.
"""
from . import trial as t,check,record
import sys,json,gzip
from pathlib import Path

NAMES=['cross48_B50X','cross48_U08X','cross48_S29X','cross59_U08T','cross59_S29T','cross63_S29H']
def make():
    root=t.ROOT/'v2/evidence'
    d,g,end=check.read(root/'bank_cross')
    assert d['stage']=='development' and set(g)==set(t.cases('main',9665300,384))
    out=dict(baseline=end['sha256'],paired=len(g),runs={})
    lines=['# 新增 384 台开发机器的跨版本复核','',
      '每版按相同的 384 × 35 个工况配对，标准垫 1920 对。沿用原 q09，回放纯代码直到出现不同请求、记录到介入或遇到拒写。需要重新仿真的从初态开始。其它条件沿用原轨迹。这里单列重新计算的物理回合数，未将筛查数当作独立实跑数。属于开发证据，不能替代独立终验。','',
      '|程序|物理重算|标准垫跌倒|全组跌倒|原跌变完整通过|新增跌倒|新增硬失败|净增通过|原通过丢失|木地保护变化|',
      '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for name in NAMES:
        p=root/name
        m,e=record.check_replay(p)
        assert m['banks']=={'bank_cross':end['sha256']} and len(m['variants'])==1 and m['cases']==len(g)
        actor=next(iter(m['variants']))
        with gzip.open(p/'stats.jsonl.gz','rb') as stream:
            delta={tuple(r[k] for k in check.KEY):r for r in map(json.loads,stream)}
        assert set(delta)<=set(g) and len(delta)==e['n']
        a=check.audit({k:{'code':v['code'],actor:delta.get(k,v['code'])} for k,v in g.items()},actor)
        c=a['counts'];q=a['by_kind']['mat']
        assert q['n']==1920 and c['n']==13440
        out['runs'][actor]=dict(batch=name,source=m['controller'],knobs=m['variants'][actor],sha256=e['sha256'],physical=e['n'],audit=a)
        lines.append(f"|[{actor}](evidence/{name}/)|{e['n']}|{q['base_fall']}→{q['fall']}|{c['base_fall']}→{c['fall']}|{c['full_rescue']}|{c['new_fall']}|{c['new_hard']}|{c['passed']-c['base_pass']:+d}|{c['lost']}|{c['protected']}|")
    lines+=['','## 否决与解释','']
    for actor,r in out['runs'].items():
        a=r['audit']
        errors=[str(k['case'])+' '+','.join(k['new_flags']) for k in a['errors'] if k['new_flags']]
        lines.append(f"- {actor} 本组保护{'通过' if a['protected_gates'] else '未通过'}。"+('新增硬失败出现在 '+'、'.join(errors)+'。' if errors else '')+
          ('原通过数下降的地面为 '+','.join(a['regress'])+'。' if a['regress'] else '')+
          ('完整穿越下降的地面为 '+','.join(a['cross_regress'])+'。' if a['cross_regress'] else ''))
    lines+=['','[完整分组与变化明细](cross_audit.json) · [复算脚本](cross_audit.py) · [主线批次](EXPERIMENT_REGISTRY.csv)','']
    return {'CROSS.md':'\n'.join(lines).encode(),'cross_audit.json':t.encode(out)+b'\n'}

if __name__=='__main__':
    for name,b in make().items():
        p=Path(__file__).parent/name
        if sys.argv[1:]==['--check']:assert p.read_bytes()==b
        else:
            with p.open('xb') as f:f.write(b)
        print(p,len(b))
