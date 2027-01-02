"""Ablate timing, swing and stance over the same machine snapshots."""
from .fork import *
from .region_test import code
from .tree import render_tree
from .risk import render_risk,signals
def build(fn='step',extra='',tag='local2'):
    return code(tag,render_risk('risk2')+render_tree('trees')+extra,fn)
def start(src):
    global sim
    sim=Fork(src)
def branch_run(job):
    case,anchor,vectors,common,horizon=job
    sim.prefix(case,anchor,common)
    # Continue the exact same sensor history from here with different gains.
    n=min(anchor+horizon,350)
    scores=[]
    for k in vectors:
        y,z,log,s,x,seg,off=sim.suffix(k,n)
        flags=y[:,15].astype(int)
        zz=z.reshape(-1,16)
        fall=bool(((zz[:,9]<.07)|(zz[:,10]<2**-.5)).any() or (flags&2).any())
        force=zz[:,:4]
        score=[int(fall),int(s[3300]),int(s[3301]),float(sliding(y)),*force.max(axis=0),*force.sum(axis=0)*.005,
           float(zz[-1,10]),float(zz[:,10].min()),float(s[7]),int(np.any(flags&16)),*zz[:,6:9].max(axis=0)]
        scores.append(score)
    return scores
def design(name,count,lo=1.5,hi=2.5,seed=82,subset='all',bank='margin'):
    rows=read(bank)
    ix,x,fall,eta=signals(bank)
    votes=np.load(CACHE/(bank+'_votes.npz'))
    r,t=votes['r'],votes['t']
    select=(r>lo)&(t>hi)&(ix[:,1]>=12)&(ix[:,1]<78)
    ids,pos=np.unique(ix[select,0],return_index=True)
    where=np.flatnonzero(select)[pos]
    rng=np.random.default_rng(seed)
    if subset=='hard':ok=fall[ids]&(x[where,0]<1.6)
    elif subset=='safe':ok=~fall[ids]
    elif subset=='fall':ok=fall[ids]
    else:ok=np.ones(len(ids),bool)
    chosen=rng.permutation(where[ok])[:count]
    trials=[]
    for j in chosen:
        i,h=ix[j]
        c,z=rows[i]
        trials.append((c,z,c[3]+int(h)-12))
    return trials
def run(name,src,cases,configs,common,horizon=78,workers=8):
    folder=OUT/name;folder.mkdir(exist_ok=False)
    cfg=dict(cases=cases,configs=configs,common=common,horizon=horizon,source=sha(src.encode()))
    (folder/'design.json').write_text(dump(cfg))
    (folder/'source.c').write_bytes(src.encode())
    begin=time.time();data=[]
    jobs=[(c,t,configs,common,horizon) for c,b,t in cases]
    with ProcessPoolExecutor(workers,initializer=start,initargs=(src,)) as pool:
        for i,a in enumerate(pool.map(branch_run,jobs,chunksize=2)):
            data.append(a)
            if i%200==199:print(name,i+1,len(cases),np.sum(np.array(data)[:,:,0]==0,axis=0).tolist(),round(time.time()-begin),flush=True)
    a=np.asarray(data)
    np.save(folder/'scores.npy',a)
    (folder/'end.json').write_text(dump(dict(elapsed=round(time.time()-begin,2),episodes=len(data)*len(configs),sha256=sha(a.tobytes()))))
    return a
def load_run(name):
    folder=OUT/name
    cfg=json.loads((folder/'design.json').read_bytes())
    a=np.load(folder/'scores.npy')
    assert sha(a.tobytes())==json.loads((folder/'end.json').read_bytes())['sha256']
    return cfg,a
def step_sweep():
    k=[1.5,3.35,.06,48,.39,1,0,.92,0,0,0,0,0,0]
    opts=[k]
    for j,values in [(1,[2.65,3.,3.75,4.2]),(4,[.28]),(5,[0]),(6,[.7]),(7,[.76,1.,1.12]),(8,[-.22,.24]),
        (9,[-.52,.52]),(10,[-.18,.18]),(11,[-.17,.17]),(12,[-.16,.16]),(13,[-.22,.22])]:
        for v in values:
            x=k.copy();x[j]=v;opts.append(x)
    cases=design('swing',1350,1.5,2.65,subset='fall')
    # Only history and raw observation enter the policy. Start 3 frames
    # before the first expected vote. Initialize with identical gates.
    common=opts[1]
    cases=[(c,b,t-3) for c,b,t in cases]
    a=run('swing',build(),cases,opts,common,88,8)
    print('no falls',np.sum(a[:,:,0]==0,axis=0))
if __name__=='__main__':step_sweep()

