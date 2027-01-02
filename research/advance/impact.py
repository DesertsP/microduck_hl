"""Paired whole-body bracing checks. All outcomes and non-events retained."""
from .cradle import *
from .blend import blend_source
def study_guard(name,initial,start,n,workers=4,follow=False):
    folder=STORE/name;folder.mkdir(exist_ok=False)
    cases=grid(start,n,[.44,.54,.68,.84,1.,1.2],False)
    src=cradle(blend_source())
    orig=seed_table()
    spec=[(initial,orig),(guard(initial,2,.72,1.),orig),(guard(initial,3,.56,1.),orig)]
    for index in (7,15,23,31):
        spec.append((guard(initial,7,initial[1][62],initial[1][63]),table('cradle1',index)))
    if follow:
        spec=[spec[j] for j in (0,3,6)]
        for index in [8,19,29,37]:
            spec.append((guard(initial,7,initial[1][62],initial[1][63]),table('cradle2',index)))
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
        assert len(rows)==len(ref)==len(meta['cases'])
        eligible=[j for j,(r,q) in enumerate(zip(rows,ref)) if r['fall'] and q['fall'] and r['prefix']==q['prefix']]
        early=[j for j,(r,q) in enumerate(zip(rows,ref)) if r['prefix']!=q['prefix']]
        assert all(all(0<=a['at5']<4*meta['cases'][j][3] for a in (rows[j],ref[j])) for j in early)
        ok=[rows[j] for j in eligible]
        print('same prefix common falls',len(ok),'early divergence',len(early))
        print(i,metrics(rows),sum(r['fall'] and not p['fall'] for r,p in zip(rows,ref)),
            np.round(np.mean([r['peaks'][:3]+r['short'][:3] for r in ok],0),3).tolist())
if __name__=='__main__':study_guard('impact1',get('integrate',61),91230000,864,4)
