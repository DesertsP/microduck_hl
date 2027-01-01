"""Paired whole-body bracing checks. All outcomes and non-events retained."""
from .cradle import *
from .blend import blend_source
def study_guard(name,initial,start,n,workers=4):
    folder=STORE/name;folder.mkdir(exist_ok=False)
    cases=grid(start,n,[.44,.54,.68,.84,1.,1.2],False)
    src=cradle(blend_source())
    orig=seed_table()
    spec=[(initial,orig),(guard(initial,2,.72,1.),orig),(guard(initial,3,.56,1.),orig)]
    for index in (7,15,23,31):
        spec.append((guard(initial,7,0,0),table('cradle1',index)))
    meta=[(cfg,np.array(tab).tolist()) for cfg,tab in spec]
    (folder/'meta.json').write_text(dump(dict(cases=cases,spec=meta,source=sha(src.encode()))))
    (folder/'code.c').write_bytes(src.encode())
    Lab(source=src)
    suite.execute(name+'/control',cases,['base','execution'],['full'],workers,restore())
    with ProcessPoolExecutor(workers,initializer=init,initargs=(src,)) as pool:
        for i,(cfg,tab) in enumerate(spec):
            rows=list(pool.map(trial,((c,cfg,tab) for c in cases),chunksize=6))
            save(folder,i,rows)
            print(name,i,metrics(rows),flush=True)
def audit_impact(name):
    folder=STORE/name
    meta=json.loads((folder/'meta.json').read_text())
    ref=None
    for i,(cfg,tab) in enumerate(meta['spec']):
        p=folder/f'{i}.gz'
        if not p.exists():break
        rows=list(map(json.loads,gzip.open(p)))
        if ref is None:ref=rows
        eligible=[j for j,(r,q) in enumerate(zip(rows,ref)) if r['fall'] and q['fall']]
        ok=[rows[j] for j in eligible]
        assert all(a['prefix']==b['prefix'] for a,b in zip(rows,ref))
        print(i,metrics(rows),sum(r['fall'] and not p['fall'] for r,p in zip(rows,ref)),
            np.round(np.mean([r['peaks'][:3]+r['short'][:3] for r in ok],0),3).tolist())
if __name__=='__main__':study_guard('impact1',get('integrate',61),91230000,864,4)
