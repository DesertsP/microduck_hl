"""Predefined downselection. Ranking is only used to nominate validation arms."""
from .screen import *
def nominated():
    src=OUT/'late01'
    cfg=json.loads((src/'plan.json').read_bytes())['options']
    data=read('late01',OUT)
    shortlist={k:cfg[k]for k in ['A4t104','A5r']}
    for group in ['A','B']:
        scored=[]
        for name,k in cfg.items():
            if not name.startswith(group)or name in shortlist:continue
            n=sum(g[name]['fall'] for key,g in data)
            new=sum(not g['student']['fall']and g[name]['fall']for key,g in data)
            wood=sum(not g['student']['fall']and g[name]['fall']for key,g in data if key[4]=='wood')
            complete=sum(g[name]['done']for key,g in data)
            scored.append((n+.5*new+wood,-complete,name))
        for a,b,name in sorted(scored)[:4 if group=='A' else 2]:
            if cfg[name] not in shortlist.values():shortlist[name]=cfg[name]
    return shortlist
def refined():
    d=OUT/'reserve01'
    cfg={}
    for j in [2,4,6,7]:
        ranks=json.loads((d/f'rank{j:02}.json').read_bytes())
        for row in ranks:
            if row[2]!='anchor' and row[3] not in cfg.values():
                cfg['R'+str(j)]=row[3]
                break
    return cfg
if __name__=='__main__':
    tag,n=sys.argv[1:]
    late=tag=='pick01'
    assert late or tag=='pick02'
    while not (OUT/('late01' if late else 'reserve01')/'end.json').exists():time.sleep(6)
    cfg=nominated()if late else refined()
    run(tag,[k for k,g in read('selectionbase01',OUT)],cfg,int(n),ref='selectionbase01',module='reflex3.c')
