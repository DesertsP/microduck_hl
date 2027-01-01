from .north import *
def check():
    d=json.loads((root/'trial.json').read_bytes())
    p,rows=read('trial')
    q,nrows=nn('nntrial')
    assert p['params']['candidate']==d['params']
    assert hashlib.sha256((root/'trial/assist.c').read_text().encode()).hexdigest()==d['sha']
    assert p['keys']==q['keys'] and p['walk_parent']==q['walk_parent']=='unified'
    ids={k[0] for k,g in rows}
    assert ids==set(range(d['start'],d['start']+d['count'])) and len(rows)==28*len(ids)
    for plan in root.glob('*/plan.json'):
        if plan.parent.name not in ('trial','nntrial'):
            assert not ids.intersection(k[0] for k in json.loads(plan.read_bytes())['keys'])
    for kind in ('all','wood','mat','q12','grid','near',0,1):
        table('nntrial','trial',kind)
    print(report(rows))
    for k,g in rows:
        a,b=g.values()
        if (b['fall'] and not a['fall']) or (effect(a) and not effect(b)):
            print('lost',k,b['on'],b['fall_tick'],b['fall_pitch'],b['errors'])
    for name in ('stock','candidate'):
        paired=Counter()
        for (k,g),(key,r) in zip(rows,nrows):
            v=g[name]
            paired.update(net_only_fall=r['fall'] and not v['fall'],code_only_fall=v['fall'] and not r['fall'],
                net_only_done=effect(r) and not effect(v),code_only_done=effect(v) and not effect(r))
        print(name,paired)
if __name__=='__main__':check()
