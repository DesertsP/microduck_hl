from .stress import *
def shielded():
    s=mirrored()
    marker='API int candidate('
    s=s.replace(marker,(DIR/'shield.c').read_text(encoding='utf-8-sig')+'\n'+marker)
    return s.replace('if(k[47])shape_d(s,o,u,k,risk);','if(k[61])brace_d(o,s,u,k);\n    if(k[47])shape_d(s,o,u,k,risk);')
def activate_guard():
    api.source=opt.source=ship.source=shielded
def guard(cfg,mode,thresh,body):
    m,k=cfg[0],cfg[1].copy()
    k[61:64]=[mode,thresh,body]
    return m,k
def grid_guard(cfg):
    return [cfg]+[guard(cfg,mode,j,f) for j in [.56,.72,.86] for mode,f in [(1,0.),(2,.5),(2,1.),(3,1.),(4,0.),(5,.75),(6,.75)]]
def pilot(name,cfg,n=864,workers=4):
    activate_guard()
    folder=STORE/name
    folder.mkdir(exist_ok=False)
    cases=grid(91080000,n,[.54,.84,1.2],False)
    src=source_guard=shielded()
    configs=grid_guard(cfg)
    (folder/'code.c').write_bytes(src.encode())
    (folder/'trials.json').write_text(dump(dict(cases=cases,configs=configs)))
    suite.execute(name+'/control',cases,['base','execution'],['full'],workers,restore())
    st=time.time()
    Lab(source=src)
    with ProcessPoolExecutor(workers,initializer=init,initargs=(src,)) as pool:
        for i,config in enumerate(configs):
            rows=list(pool.map(evaluate_guard,((c,config) for c in cases),chunksize=5))
            with gzip.open(folder/f'{i}.gz','xb') as f:
                for row in rows:f.write((dump(row)+'\n').encode())
            print(name,i,round(time.time()-st),metrics(rows),flush=True)
def evaluate_guard(job):
    c,(m,k)=job
    if m not in api.bank:api.bank[m]=readfit(m)
    n,b=api.bank[m]
    v=np.array(k,float)
    lab=api.lab
    lab.dll.set_b(n,b.ctypes.data,v.ctypes.data)
    d=lab.simulate(c,'test')
    r=measure(c,d)
    r['brace']=d[3][3481:3485].tolist()
    return r
def metrics(rows):
    fall=sum(r['fall'] for r in rows)
    protect=sum(r['protect']>0 for r in rows)
    first=sum(0<=r['first_head']==r['impact'] for r in rows)
    rates=np.percentile([r['peaks'][:3]+r['short'][:3] for r in rows],95,axis=0)
    return [fall,protect,first]+np.round(rates,3).tolist()
def summary(path):
    f=STORE/path
    rows0=list(map(json.loads,gzip.open(f/'0.gz')))
    trial=json.loads((f/'trials.json').read_bytes())
    for i,cfg in enumerate(trial['configs']):
        if not (f/f'{i}.gz').exists():break
        rows=list(map(json.loads,gzip.open(f/f'{i}.gz')))
        print(i,cfg[1][61:],metrics(rows),sum(not p['fall'] and q['fall'] for p,q in zip(rows0,rows)))
if __name__=='__main__':pilot('brace1',sweep()[4],432,4)
