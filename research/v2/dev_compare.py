"""Join *same* programs across completed development panels.
A family must keep every panel's paired vetoes and net task counts.
No estimates from adding the benefits of separate actors are allowed.
"""
import json,sys
from collections import Counter
from .trial import OUT,sha

def score(names):
    programs={}
    grouped={}
    for batch in names:
        path=OUT/batch
        d=json.loads((path/'design.json').read_bytes())
        e=json.loads((path/'complete.json').read_bytes())
        assert d['stage']=='development_replay' and d['controller']==sha((path/'source.c').read_bytes())
        assert e['design_sha256']==sha((path/'design.json').read_bytes())
        assert e['sha256']==sha((path/'stats.jsonl').read_bytes())
        for name,k in d['variants'].items():
            spec=d['controller'],k
            assert programs.setdefault(name,spec)==spec
            g=e['changes'][name]
            p=g.get('all',{})
            conditions={'wood','mat','patch','enter','exit','split','splitR','shear','firm','deep','slick'}
            penalty=0
            for label in conditions&set(g):
                a=g[label]
                penalty+=max(0,a['lost']-a['gained'])+max(0,a['base_cross']-a['cross'])
            v=sum(p.get(j,0) for j in ['new_hard','new_fall','protected','new_jump'])
            grouped.setdefault(name,{})[batch]=(v,penalty,g.get('mat',{}).get('rescued',0),p.get('full_rescue',0))
    table={}
    for n,k in grouped.items():
        if set(k)!=set(names):continue
        t=list(zip(*k.values()))
        order=(sum(t[0]),sum(t[1]),-sum(t[2]),-sum(t[3]))
        table[n]=(order,k)
    return dict(sorted(table.items(),key=lambda i:i[1][0]))
if __name__=='__main__':
    for n,(rank,m) in list(score(sys.argv[1:]).items())[:12]:
        print(n,rank,list(m.values()))
