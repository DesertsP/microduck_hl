"""Nested A47 admission thresholds on every actual A49/A50 v05 activation."""
from .verifyset import *
from .brakelock import versions
from . import panel_trace,runner
from .entry import *

def filtered():
    observed={}
    for name in ("a49","a50"):
        assert (OUT/name/"complete.json").exists()
        d=data(name)
        for k,y in d['a47-v05'].items():
            if y['trigger']:observed[k]=d['code'][k]
    return observed

def record(item):
    n,k,c=item
    row=runner.bench.run(*c,'code' if k is None else 'adaptive',k)
    row['actor']=n
    row['observed_sha']=sha(panel_trace.sensors.tobytes())
    np.save(runner.storage/("-".join(map(str,c))+"-"+n+".npy"),panel_trace.sensors)
    return row

def verify(name):
    selected=filtered()
    s,k=restore('a47','v05')
    info=json.loads((OUT/'a47'/'design.json').read_text())['extra']
    run(name,dict(code=None,**versions()),list(selected),s,save=True,runner=record,
        initializer=panel_trace.initialize,extra=info)
    d=data(name)
    for k,v in d['code'].items():assert selected[k]['trajectory']==v['trajectory']
    for n,b in d.items():
        if n!="code":print(n,*diff(d['code'],b))

if __name__=="__main__":verify(sys.argv[1])

