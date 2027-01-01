"""Replay all actually activated trajectories from a finished A47 check."""
from .retire import *

def rerun(name,refs):
    cases={}
    for ref in refs:
        assert (OUT/ref/'complete.json').exists()
        d=data(ref)
        b=next(v for n,v in d.items() if n!='code')
        for k,y in b.items():
            if y['trigger']:cases[k]=d['code'][k]
    s,k=restore('a47','v01')
    info=json.loads((OUT/'a47'/'design.json').read_text())['extra']
    v={n:k for n,k in versions().items() if n in ('v00','v01')}
    run(name,dict(code=None,**v),list(cases),s,save=True,runner=record,workers=1,
        initializer=panel_trace.initialize,extra=info)
    d=data(name)
    for k,v in d['code'].items():assert cases[k]['trajectory']==v['trajectory']
    for n,b in d.items():
        if n!="code":print(n,*diff(d['code'],b))
if __name__=="__main__":rerun(sys.argv[1],sys.argv[2:])

