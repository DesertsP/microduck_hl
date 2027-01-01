from .world import *
from concurrent.futures import ProcessPoolExecutor
import time,gzip,sys
TASKS=list(COMMANDS)
FLOORS=['wood','mat','patch','enter','exit','split']
WAVES=['hit','press','train']
def grid(start,n,levels,clean=True):
    # Consecutive blocks of 9*6*8 cover every task, ground and XY heading.
    cases=[]
    for index in range(n):
        b,index2=divmod(index,432)
        task=TASKS[index2%9];kind=FLOORS[(index2//9)%6];d=index2//54
        rng=np.random.default_rng([start,index,8521])
        seed=start+index
        w=WAVES[(b+int(rng.integers(3)))%3]
        if b%3 and rng.random()<.4:d+=8*int(rng.integers(1,3))
        t=int(rng.integers(148,166) if task=='stop' else rng.integers(90,166))
        for j in levels:
            cases.append((seed,task,kind,t,d,w,float(j)))
        if clean and 0 not in levels:cases.append((seed,task,kind,t,d,w,0.))
    return cases
def dump(obj):
    return json.dumps(obj,ensure_ascii=False,separators=(',',':'),allow_nan=False)
def first(v):
    a=np.flatnonzero(v)
    return int(a[0]) if a.size else -1
def score(case,data):
    y,z,aux,s,x,seg,off=data
    t=case[3];n=len(y);full=z is not None
    refused=first(y[:,15].astype(int)&16)
    if not full and refused>=0:
        y=y[:-1].copy();y[-1,15]=int(y[-1,15])|16
    if not len(y):raise RuntimeError(case)
    tilt,yaw=angles(y)
    flags=y[:,15].astype(int)
    ft=first(flags&2)
    if len(y)<t:phase='early'
    else:
        support0=support(y[:t])
        who=int(support0[-1])
        if who:phase='left' if who>0 else 'right'
        elif (y[t-1,7:9]>.2).all():phase='both'
        else:phase='transfer'
        if np.any(support0[-4:]!=who):phase='transfer'
    end=seg[0][1]
    jump=float(abs(np.diff(y[:,64:78],axis=0)).max(initial=0.))
    orig=assess_motion(y,seg) if case[1]!='stand' else None
    if orig:
        hard=orig['hard']
        # Stop task retains an extra 95 frames to measure late falls. Apply
        # the original brake contract at its own deadline, keep all hard flags.
        if case[1]=='stop':
            due=assess_motion(y[:end+100],seg)
            err=due['errors']
            hard=sorted(set(hard+due['hard']))
        else:err=orig['errors']
    else:
        hard=[k for i,k in enumerate(['limit','fall','support','solver','invalid']) if np.any(flags&(1<<i))]
        if sliding(y)>.05:hard.append('slide')
        err=[]
        if len(y)<350:err.append('truncated')
        if np.linalg.norm(y[-1,:2]-y[0,:2])>.15:err.append('displacement')
        if max(tilt[-25:])>8 or not np.all(y[-25:,7:9]>=.2):err.append('settle')
    # Unforced gait need not have both feet on ground. Require half a second
    # with low tilt and bounded angular rate, plus independent terminal checks.
    av=np.linalg.norm(y[:,16:19],axis=1)
    good=(tilt<8)&(av<3.5)
    calm=first(np.convolve(good[off:].astype(int),np.ones(25),mode='valid')==25) if len(y)>=off+25 else -1
    r=dict(n=n,phase=phase,fall=ft>=0,at=ft,refuse=refused,tilt=round(float(tilt.max()),4),
           calm=calm,hard=hard,errors=err,steps=int(switches(support(y[t:min(off+50,len(y))]))) if len(y)>t else 0,
           slip=round(float(sliding(y))*1000,3),jump=round(jump,8),dx=round(float(y[-1,0]-y[0,0]),4),
           dy=round(float(y[-1,1]-y[0,1]),4),cross=bool((aux[:len(y),:2]>.5).any() and (aux[:len(y),:2]<.5).any()),
           trigger=int(s[3300]),protect=int(s[3301]),guard=int(s[0]),reason=int(s[9]),
           hash=sha(data[0].tobytes()),prefix=sha(y[:t].tobytes()))
    if full:
        zz=z.reshape(-1,16);dt=.02/z.shape[1]
        force=zz[:,:4]
        touch=first(force.max(1)>.2)
        if touch>=0 and 'support' not in hard:hard.append('support')
        # Independent 5 ms onset criteria are captured in addition to 50 Hz.
        a5=first((zz[:,9]<.07)|(zz[:,10]<2**-.5))
        r.update(impact=touch,at5=a5,first_head=first(force[:,0]>.2),
                 peaks=np.round(force.max(0),4).tolist(),impulses=np.round(force.sum(0)*dt,5).tolist(),
                 loads=np.round(zz[:,6:9].max(0),5).tolist(),floor=round(float(zz[:,11].min()),4))
        if a5>=0:
            r['fall']=True
            if 'fall' not in hard:hard.append('fall')
    r['success']=not(hard or err)
    return r
def init(model,modes,source=None):
    global lab
    lab=Lab(model,full='full' in modes,walk='walk' in modes,source=source)
def run(job):
    case,actors,modes=job
    rows={}
    for mode in modes:
        for actor in actors:rows[mode+'_'+actor]=score(case,lab.simulate(case,actor,mode))
    return case,rows
def execute(name,cases,actors,modes,workers,source=None):
    folder=OUT/name;folder.mkdir(exist_ok=False)
    cfg=dict(actors=actors,modes=modes,cases=cases,parent=sha(parent().encode()),engine=sha(engine().encode()),
             source=sha(source.encode()) if source else None,workers=workers)
    (folder/'design.json').write_text(dump(cfg))
    if source:(folder/'source.c').write_bytes(source.encode())
    model=any(a in ('export','execution') for a in actors)
    start=time.time()
    with ProcessPoolExecutor(workers,initializer=init,initargs=(model,modes,source)) as pool,gzip.open(folder/'pairs.jsonl.gz','xb',compresslevel=3) as f:
        for i,data in enumerate(pool.map(run,((case,actors,modes) for case in cases),chunksize=4),1):
            f.write((dump(data)+'\n').encode())
            if i%500==0:print(name,i,len(cases),round(time.time()-start),flush=True)
    end=dict(cases=i,episodes=i*len(actors)*len(modes),seconds=round(time.time()-start,2),
             sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))
    (folder/'end.json').write_text(dump(end));print(end)
def read(name):
    folder=OUT/name
    meta=json.loads((folder/'end.json').read_bytes())
    assert sha((folder/'pairs.jsonl.gz').read_bytes())==meta['sha256']
    with gzip.open(folder/'pairs.jsonl.gz') as f:
        return list(map(json.loads,f))
if __name__=='__main__':
    execute('pilot',grid(8110000,432,[.12,.28,.46,.68]),['base'],['walk','full'],9)

