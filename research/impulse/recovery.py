"""Uninterrupted physical fall, clearance, get-up, hold and task continuation."""
from .predict import *
from collections import Counter
FRESH,PATH,POSE,PLAN,STOP,CANCEL,TAKEOVER,VALID=4,8,16,32,64,128,256,512
HEALTH,ENABLE,CLEAR=31,32,64
def service(src):return src if 'API int task_r(' in src else src+'\n'+cfile('rejoin')
def mock(src):return service(src)+'\n'+cfile('mock')
def engine_r():
    return engine().replace('    memcpy(o,d->qpos,7*sizeof(double));','''    logbuf[t*4]=state[0];
    logbuf[t*4+1]=state[3600];logbuf[t*4+2]=state[9];logbuf[t*4+3]=state[3609];
    memcpy(o,d->qpos,7*sizeof(double));''')
class Sequence(Lab):
    def __init__(self,source):
        super().__init__(source=mock(source),full=False,walk=False)
        self.policies.update(base=self.dll.mock_base,test=self.dll.mock_test)
        b=native.Sim(self.rt.physics,native.compile_text('recover',engine_r(),True),native.shared_library())
        chair(b)
        b.lib.observe.argtypes=[ct.c_void_p];b.lib.observe.restype=None
        b.lib.set_lab.argtypes=[ct.c_void_p]*4;b.lib.set_lab.restype=None
        self.sims['full']=b
def packet(case,kind,fault):
    # The new manual packet is deliberately different. For autonomous missions
    # the simulated navigator supplies a fresh body-frame route, not a cached yaw.
    old=np.array(COMMANDS[case[1]])
    v=old*.78 if kind==1 else np.array([.165,.0,.28 if case[0]%2 else -.28])
    if case[1] in ('stand','stop'):v*=0
    grant=case[3]+70
    def inject(x,c,drop,zero):
        x[:,3]=HEALTH;x[grant:,3]+=ENABLE+CLEAR
        x[:,4]=VALID+kind+FRESH+PATH+POSE+PLAN
        x[:,5]=42;x[:,6]=np.arange(len(x))+1
        x[349:,:3]=v
        if case[1]=='stop':x[155:,4]+=CANCEL
        if fault=='denied':x[grant:,3]=HEALTH+CLEAR
        if fault=='blocked':x[grant:,3]=HEALTH+ENABLE
        if fault=='withdraw':x[grant+35:,3]=HEALTH
        if fault=='revoked':x[grant+35:,3]=HEALTH+CLEAR
        if fault=='bus':x[grant+35:,3]=126
        if fault=='takeover':x[grant+35:,4]+=TAKEOVER
        if fault in ['cancel','stop']:x[349:,4]+=CANCEL if fault=='cancel' else STOP
        if fault in ['stale','obstacle','lost','unplanned']:
            x[349:,4]-={'stale':FRESH,'obstacle':PATH,'lost':POSE,'unplanned':PLAN}[fault]
        if fault=='changed':x[349:,5]=43
    return inject
def entry(c,kind,fault,actor,world):
    y,z,log,s,x,seg,off=world.simulate(c,actor,length=1075,extra=packet(c,kind,fault))
    phases=log[:,0];modes=log[:,1]
    down=first(phases==1);begin=first(phases==2);up=first(phases==6)
    walking=first(modes==3);halt=first(modes==4);failure=first(modes==5)
    tilt,yaw=angles(y);mask=y[:,15].astype(int)
    f=(z[:,:,9]<.07)|(z[:,:,10]<2**-.5)
    hold=first((phases==6)&(np.arange(len(y))>up+20))
    rel=lambda a,b:round(float((yaw[a]-yaw[b]+np.pi)%(2*np.pi)-np.pi),4)
    resumed=walking>=0
    stop=halt if halt>=0 else len(y)
    delta=0.;nsteps=0;vx=vy=0.
    if resumed:
        transl=y[stop-1,:2]-y[walking,:2]
        delta=float(np.linalg.norm(transl))
        local=(transl[0]+1j*transl[1])*np.exp(-1j*yaw[walking])
        vx,vy=float(local.real),float(local.imag)
        nsteps=int(switches(support(y[walking:stop])))
    # New falls are assessed after a genuinely upright interval only.
    relapse=first(f[up:].any(1)) if up>=0 else -1
    stat=dict(fall=bool(f.any()),down=down,grant=c[3]+70,begin=begin,up=up,hold=hold,
        walk=walking,halt=halt,failure=failure,reason=int(s[9]),attempt=int(s[3606]),
        elapsed=int(s[3609]),steps=nsteps,relapse=up+relapse if relapse>=0 else -1,
        dist=round(delta,4),dx=round(vx,4),dy=round(vy,4),
        turn=rel(stop-1,walking) if resumed else 0.,heading=rel(up,c[3]) if up>=0 else None,
        upright=bool(max(tilt[-25:])<8),tilt=round(float(tilt[-1]),2),
        limit=int(np.count_nonzero(mask&1)),refused=int(np.count_nonzero(mask&16)),
        jump=round(float(np.max(np.abs(np.diff(y[:,50:64],axis=0)))),5),
        pred=sha(y[:c[3]+70].tobytes()),hash=sha(y.tobytes()))
    return stat,(y,z,log,x)
def init_service(source):
    global world
    world=Sequence(source)
def trial(job):
    c,kind,fault,actors=job
    return [c,kind,fault,{a:entry(c,kind,fault,a,world)[0] for a in actors}]
def assessment(rows):
    for actor in rows[0][3]:
        aa=[r[actor] for c,k,f,r in rows]
        totals=[sum(u[j]>=0 for u in aa) for j in ['down','begin','up','walk','halt','failure','relapse']]
        print(actor,len(aa),sum(a['fall'] for a in aa),totals,Counter(a['reason'] for a in aa),sum(a['upright'] for a in aa),flush=True)
def batch(name,source,jobs,workers=8):
    folder=OUT/name;folder.mkdir(exist_ok=False)
    meta=dict(source=sha(mock(source).encode()),engine=sha(engine_r().encode()),jobs=jobs)
    (folder/'design.json').write_text(dump(meta))
    (folder/'source.c').write_bytes(mock(source).encode())
    start=time.time()
    rows=[]
    with ProcessPoolExecutor(workers,initializer=init_service,initargs=(source,)) as pool,gzip.open(folder/'pairs.jsonl.gz','xb') as f:
        for i,r in enumerate(pool.map(trial,jobs,chunksize=2)):
            rows.append(r);f.write((dump(r)+'\n').encode())
            if i%100==99:print(name,i+1,round(time.time()-start),flush=True)
    (folder/'end.json').write_text(dump(dict(elapsed=time.time()-start,episodes=sum(len(z[3]) for z in jobs),sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))
    assessment(rows)
def tasks(start,n,level=.72):
    return [(c,1+((i//54+i//9+i%9)%2),'ok',['base','test']) for i,c in enumerate(grid(start,n,[level],False))]
if __name__=='__main__':
    from .dynamic import dynamic,fixed,learned
    src=locked(dynamic(extra=fixed(learned('care1'))),FORECAST)
    batch('restore1',src,tasks(8170000,432),4)



