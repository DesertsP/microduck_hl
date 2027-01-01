"""Direction-specific bracing decisions on identical development cases."""
from .transit import *
from .impact import audit_impact
from .cradle import trial,save
from .shield import metrics
def audition(n=4):
    folder=STORE/'impact3'
    folder.mkdir()
    # Same seeds as stage, one of three waveforms per level. Reuse only matching rows.
    cases=[c for c in grid(91300000,1296,[.44,.54,.68,.84,1.,1.2],False) if c[1] in TASKS[1:-1]]
    assert set(cases).issubset(set(stage_cases()))
    selected=set(cases)
    ref={tuple(c):r for c,r in load(STORE/'stage/control') if tuple(c) in selected}
    assert len(ref)==len(cases)
    tbl=table('cradle1')
    cfg=trial_cfg('rapid24')
    specs=[(cfg,tbl),(guard(cfg,7,0.,0.),tbl)]
    for i in [10,18,25,29]:
        specs.append((specs[1][0],table('cradle3',i)))
    src=cradle(rapid_src())
    (folder/'meta.json').write_text(dump(dict(cases=cases,spec=specs,source=sha(src.encode()))))
    with gzip.open(folder/'control.gz','xb') as f:
        for c in cases:f.write((dump([c,ref[c]])+'\n').encode())
    Lab(source=src)
    with ProcessPoolExecutor(n,initializer=init,initargs=(src,)) as pool:
        for i,(config,tab) in enumerate(specs):
            rows=list(pool.map(trial,((c,config,tab) for c in cases),chunksize=6))
            save(folder,i,rows)
            print(i,metrics(rows),flush=True)
    audit_impact('impact3')
if __name__=='__main__':audition()
