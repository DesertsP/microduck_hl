"""Record development-only rollout windows for off-policy causal checks."""
from .suite import *
def collect(case):
    global scene
    data=scene.simulate(case)
    y,z,aux,s,x,seg,off=data
    r=score(case,data)
    t=case[3]
    # Observations use exactly previous raw targets; future slots are separate labels.
    obs=np.zeros((len(y),51),'f')
    obs[:,:34]=y[:,16:50];obs[1:,34:48]=y[:-1,50:64];obs[:,48:51]=x[:,:3]
    window=slice(t-12,t+89)
    return (case,r),np.c_[obs,y[:,50:64],y[:,7:9],z[:,-1,12:16],y[:,0:7],y[:,15],y[:,94]][window].astype('f')
def startup():
    global scene
    scene=Lab(walk=False)
def build(name,start,n,levels,workers):
    cases=grid(start,n,levels)
    folder=OUT/name;folder.mkdir(exist_ok=False)
    file=ROOT/'runs/impulse'/f'{name}.npy'
    if file.exists():raise FileExistsError(file)
    a=np.lib.format.open_memmap(file,mode='w+',dtype='f',shape=(len(cases),101,80))
    meta=dict(start=start,n=n,levels=levels,parent=sha(parent().encode()),engine=sha(engine().encode()))
    (folder/'design.json').write_text(dump(meta))
    begin=time.time()
    with ProcessPoolExecutor(workers,initializer=startup) as p,gzip.open(folder/'pairs.jsonl.gz','xb',compresslevel=2) as f:
        for i,(r,m) in enumerate(p.map(collect,cases,chunksize=4),1):
            f.write((dump(r)+'\n').encode());a[i-1]=m
            if i%1000==0:print(name,i,len(cases),round(time.time()-begin),flush=True)
    a.flush()
    end=dict(episodes=len(cases),seconds=round(time.time()-begin,2),sha256=sha((folder/'pairs.jsonl.gz').read_bytes()),
             archive=sha(a.tobytes()))
    (folder/'end.json').write_text(dump(end))
    print(end,flush=True)
def load(name):
    f=ROOT/'runs/impulse'/f'{name}.npy'
    return read(name),np.load(f,mmap_mode='r')
if __name__=='__main__':
    build(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]),[.22,.34,.44,.54,.68],int(sys.argv[4]))

