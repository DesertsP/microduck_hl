"""Independent workflow, with an explicit simulated open-space permit.
Run from the repository root. No motors, device communication or live routes.
"""
from .shield import *
from .reward import motion
from impulse.recovery import packet,entry,tasks,HEALTH,ENABLE,CLEAR,FRESH,PATH,POSE,PLAN,STOP,CANCEL,TAKEOVER,VALID
from collections import Counter
def setup(src):
    global world
    activate()
    recovery.engine_r=stream_base
    world=recovery.Sequence(src)
saved_engine=recovery.engine_r
def stream_base():
    return saved_engine().replace('logbuf[t*4+3]=state[3609];',
        'logbuf[t*4+3]=(state[3600]==0.||state[3600]==3.)?fabs(state[3613])+fabs(state[3614])+fabs(state[3615]):0.;')
def success(y,i,j,v):
    if i<0 or i>=j-15:return False
    r=motion(y,i,j,v)
    if not r or r['steps']<2 or r['gain']<.12:return False
    axis=2 if v[2] else 1 if v[1] else 0
    return bool(abs(r['actual'][axis])>(.12 if axis==2 else max(.018,r['slip'])))
def recover(job):
    c,kind,condition=job
    rec={}
    for actor in ('base','test'):
        r,d=entry(c,kind,condition,actor,world)
        y,z,log,x=d
        a=r['walk'];b=r['halt'] if r['halt']>=0 else len(y)
        v=x[349,:3]
        r['progress']=motion(y,a,b-1,v) if a>=0 else None
        r['primary']=bool(r['up']>=0 and a>=r['up'] and r['relapse']<0 and r['upright']
                          and r['failure']<0 and success(y,a,b-1,v))
        # The replanned path is a forward arc. Correct yaw alone does
        # not demonstrate progress along this path.
        r['served']=r['primary']
        if kind==2 and r['primary']:
            m=r['progress']
            r['served']=bool(m['actual'][0]>max(.04,m['slip'],v[0]*.12*.02*(b-a-1)))
        r['active']=int((log[:,3]>0.).sum()) if actor=='test' else None
        r['actual_frames']=max(0,b-a) if a>=0 else 0
        rec[actor]=r
    return c,kind,condition,rec
def second(job):
    c,kind,up=job
    on=up+55
    out={}
    for tag,cond in [('active','ok'),('hold','obstacle'),('cancel','cancel')]:
        def inject(x,config,drop,zero):
            packet(c,kind,cond)(x,config,drop,zero)
            alpha=(c[4]+2)%8*np.pi/4
            x[on:on+5,7:10]=[2.4*np.cos(alpha),2.4*np.sin(alpha),0.]
        y,z,log,s,x,seg,off=world.simulate(c,'test',length=1075,extra=inject)
        t=first(log[:,0]==6)
        assert t==up
        fall=first(((z[:,:,9]<.07)|(z[:,:,10]<2**-.5)).any(1)[up:])
        tilt,yaw=angles(y)
        out[tag]=dict(hash=sha(y.tobytes()),up=up,fall=fall>=0,pre=0<=fall<55,at=fall,
            commands=int(np.count_nonzero(log[up:,3]>.001)),upright=bool(max(tilt[-25:])<8.),
            refused=int(np.count_nonzero(y[up:,15].astype(int)&16)),reason=int(s[9]))
        if tag!='active':assert not out[tag]['commands']
    return c,kind,on,out
def cancel(job):
    c,shift,bit=job
    t=c[3];end=t+shift
    def inject(x,*_):
        x[50:320,:3]=COMMANDS[c[1]]
        x[:,3]=HEALTH
        x[:,4]=VALID+1+FRESH+PATH+POSE+PLAN
        x[:,5]=42;x[:,6]=np.arange(len(x))+1
        # One packet, then old motion commands continue to arrive.
        x[end,4]+=bit
    y,z,log,s,x,seg,off=world.simulate(c,'test',length=350,extra=inject)
    support_trace=support(y)
    side=int(support_trace[end-1])
    phase='left' if side>0 else 'right' if side<0 else 'both' if min(y[end-1,7:9])>.2 else 'transfer'
    if np.any(support_trace[end-4:end]!=side):phase='transfer'
    tilt,yaw=angles(y)
    good=(tilt<8)&(np.linalg.norm(y[:,16:19],axis=1)<.55)&(y[:,7:9]>.2).all(1)
    flat=first(np.convolve(good[end:].astype(int),np.ones(25),mode='valid')==25)
    fall=first(((z[:,:,9]<.07)|(z[:,:,10]<2**-.5)).any(1))
    replay=int((log[end:,3]>.001).sum())
    assert not replay
    pos=np.linalg.norm(y[end:,:2]-y[end-1,:2],axis=1)
    drift=foot=None
    if flat>=0:
        k=end+flat+24
        drift=round(float(np.linalg.norm(y[k:,:2]-y[k,:2],axis=1).max()*1000),3)
        feet=z[k:,-1,12:16].reshape(-1,2,2)
        foot=round(float(np.linalg.norm(feet-feet[0],axis=2).max()*1000),3)
    return c,shift,bit,dict(phase=phase,fall=fall>=0,pre=0<=fall<end,flat=flat,
        steps=int(switches(support_trace[end-1:])),after=int(switches(support_trace[end+flat+25:])) if flat>=0 else None,
        after_mm=drift,after_foot_mm=foot,
        max_mm=round(float(pos.max()*1000),3),active=int((log[:end,3]>.001).sum()),replay=replay,
        tilt=round(float(tilt[-1]),3),hash=sha(y.tobytes()))
def batch(folder,jobs,fn,pool,src):
    folder.mkdir(exist_ok=False,parents=True)
    (folder/'design.json').write_text(dump(dict(source=sha(src.encode()),mock=sha(arena_mock(src).encode()),
        engine=sha(stream_base().encode()),kind=fn.__name__,jobs=jobs)))
    st=time.time();rows=[]
    with gzip.open(folder/'pairs.jsonl.gz','xb',compresslevel=2) as f:
        for i,r in enumerate(pool.map(fn,jobs,chunksize=2),1):
            rows.append(r)
            f.write((dump(r)+'\n').encode())
            if i%150==0:print(folder.name,i,len(jobs),round(time.time()-st),flush=True)
    (folder/'end.json').write_text(dump(dict(jobs=len(rows),seconds=time.time()-st,sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))
    return rows
def workflow(folder,src,base,n,workers=5):
    assert n%432==0
    jobs=[(c,k,'ok') for c,k,_,_ in tasks(base,n,.84)]
    neg=['denied','blocked','withdraw','revoked','bus','takeover','cancel','stop','stale','obstacle','lost','unplanned','changed']
    inj=[(c,2,f) for i,(c,k,_) in enumerate(jobs) if i%18==1 for f in neg]
    stops=[(c,shift,bit) for i,c in enumerate(grid(base+5000,n,[0.,.44],False)) if c[1] in TASKS[1:-1]
            for shift,bit in [(0,STOP),(8,CANCEL),(21,STOP)]]
    with ProcessPoolExecutor(workers,initializer=setup,initargs=(src,)) as pool:
        rows=batch(folder/'recover',jobs,recover,pool,src)
        recovery.assessment(rows)
        more=[(c,k,r['test']['up']) for c,k,f,r in rows if 0<=r['test']['up']<920 and c[1] in TASKS[1:-1]]
        for sub,work,fn in [('again',more,second),('fault',inj,recover),('stop',stops,cancel)]:
            if work:batch(folder/sub,work,fn,pool,src)
def recorded(tag):
    cfg=json.loads((STORE/'audit'/tag/'config.json').read_text())
    activate_guard()
    src=build(cfg)
    assert sha(src.encode())==json.loads((STORE/'audit'/tag/'design.json').read_text())['controller']
    return src
if __name__=='__main__':workflow(STORE/'mission1',recorded('mt40'),91100000,432,4)


