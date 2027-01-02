"""Teacher labels from offline simulation. No holdout seeds accepted."""
from .race import *
from impulse import queries
def init_collect(src):
    import advance.race as race
    global lab
    if src:
        race.init(src)
        lab=race.lab
        queries.init_net()
    else:lab=Lab(True,walk=False)
def variant(c):
    rng=np.random.default_rng([c[0],int(c[-1]*1000)])
    v=np.array(COMMANDS[c[1]])
    if c[1]=='stand':v=np.array([.12,0.,0.])
    if c[1].startswith('side'):v[1]*=1.25
    v=v*rng.uniform(.68,1.16,3)+rng.normal(size=3)*[.02,.019,.13]
    return v
def rollout(job):
    c,cfg=job
    seed,t,_,on,*_=c
    assert 91000000<=seed<92000000
    if cfg:
        model,k=cfg
        n,b=readfit(model)
        knob=np.array(k,float)
        lab.dll.set_b(n,b.ctypes.data,knob.ctypes.data)
        d=lab.simulate(c,'test')
    else:
        def extra(x,*args):
            x[50:155 if t=='stop' else 250,:3]=variant(c)
        d=lab.simulate(c,'execution',extra=extra)
    y,z,aux,s,x,seg,off=d
    r=score(c,d)
    end=min(v for v in [r['at'],r['at5']//4,r['refuse'],350] if v>=0)
    b=np.zeros((end,65),'f')
    b[:,:34]=y[:end,16:50]
    b[1:,34:48]=y[:max(end-1,0),50:64]
    b[:,48:51]=x[:end,:3]
    b[:,51:]=y[:end,50:64]
    tt=np.arange(end)
    ix=((tt>=on)&(tt<on+75))|((tt>=48)&(tt<270)&(tt%2==0))|(tt%11==0)
    if cfg:
        assert k[0]==0 and k[9]==0
        b[:,48:51]*=k[3]
        # Undo only native actuation filter to reconstruct the student's state.
        alpha=np.array([k[5]]*5+[k[4]]*4+[k[5]]*5)
        b[1:,51:]=(y[1:end,50:64]-(1.-alpha)*y[:end-1,50:64])/alpha
        b[1:,34:48]=b[:-1,51:]
        b=b[ix]
        b[:,51:]=queries.ask(b)
    else:b=b[ix]
    return c,r,b
def gather(name,start,n,configs=(None,),levels=(.24,.44,.54,.68,.84,1.0),workers=9):
    cases=grid(start,n,levels)
    folder=STORE/name;folder.mkdir(exist_ok=False)
    src=source() if configs[0] else None
    if src:(folder/'code.c').write_bytes(src.encode())
    (folder/'meta.json').write_text(dump(dict(configs=configs,start=start,n=n,levels=levels)))
    st=time.time()
    jobs=((c,configs[(i+i//(len(levels)+1))%len(configs)]) for i,c in enumerate(cases))
    with ProcessPoolExecutor(workers,initializer=init_collect,initargs=(src,)) as pool,gzip.open(folder/'index.gz','xb') as f,(folder/'data.f32').open('xb') as out:
        for i,(c,r,b) in enumerate(pool.map(rollout,jobs,chunksize=4)):
            f.write((dump([c,r,len(b)])+'\n').encode())
            out.write(b.tobytes())
            if i%1000==0:print(name,i,len(cases),round(time.time()-st,2),flush=True)
    print('done',len(cases),time.time()-st)
def dataset(*tags):
    return np.vstack([samples() if t=='train' else np.fromfile(STORE/t/'data.f32','f').reshape(-1,65) for t in tags])
if __name__=='__main__':
    gather('variants',91020000,1296)
    gather('student',91030000,864,[config('b3',0,v,h=4,temp=1.) for v in (1,.75,.55)])

