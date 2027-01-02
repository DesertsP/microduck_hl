"""Extended matched trials, separate from the frozen first-fall gate.
The external simulator supplies current velocity packets. No controller code is edited.
"""
from .totals import *
from .mission import HEALTH,ENABLE,CLEAR,FRESH,PATH,POSE,PLAN,STOP,CANCEL,VALID
from . import scenes
from impulse import world
N=1200
SECOND=800
OUT_J=DIR/'journey'
WRAP="""
static int long_cmd(const double*p,double*s,const double*o,double*u,int test){
    double a[61];memcpy(a,o,sizeof(a));
    for(int j=51;j<55;j++)a[j]=0.;
    if(test)return task_r(p,s,a,u,(int)o[51],(int)o[52],(int)o[53],(int)o[54]);
    return manage_r(p,s,a,u,(int)o[51],(int)o[52],(int)o[53],(int)o[54],0);
}
API int long_main(const double*p,double*s,const double*o,double*u){return long_cmd(p,s,o,u,0);}
API int long_soft(const double*p,double*s,const double*o,double*u){return long_cmd(p,s,o,u,1);}
"""
def extended():
    # Offline navigator. A location fix is consumed here, not by any of the actors.
    src=scenes.capture(engine())
    defs="""
static double *requests;
static int actor_id,autonomous,onset;
API void navigator(double*req,int actor,int kind,int on){
    requests=req;actor_id=actor;autonomous=(kind==2);onset=on;
}
"""
    src=src.replace('API int rollout(',defs+'API int rollout(')
    src=src.replace('  for(t=0;t<length;t++){','''  int reposition=0;
  double heading=0.;
  for(t=0;t<length;t++){''')
    target='int refused=act(par,state,obs,o+50);'
    assert src.count(target)==1 and 'int reposition=0;' in src
    src=src.replace(target,'''double *q=d->qpos;
    double a=atan2(2.*(q[3]*q[6]+q[4]*q[5]),1.-2.*(q[5]*q[5]+q[6]*q[6]));
    if(t<=onset)heading=a;
    if(autonomous && reposition && fabs(obs[50])<.001){
      double h=heading-a,x=obs[48],y=obs[49];
      obs[48]=(float)(cos(h)*x-sin(h)*y);
      obs[49]=(float)(sin(h)*x+cos(h)*y);
    }
    memcpy(requests+3*t,obs+48,3*sizeof(double));
    int refused=act(par,state,obs,o+50);''')
    end='    o[15]=status;'
    assert src.count(end)==1
    return src.replace(end,'''    o[15]=status;
    if(status&2)reposition=1;
    for(k=0;k<(int)c->ticks;k++){
        double*e=telemetry+16*(t*(int)c->ticks+k);
        if(e[9]<.07||e[10]<.7071067811865476)reposition=1;
    }
    logbuf[4*t]=actor_id==2?-1.:state[0];
    logbuf[4*t+1]=actor_id==2?-1.:state[3600];
    logbuf[4*t+2]=actor_id==2?0.:state[9];
    double applied=fabs(obs[48])+fabs(obs[49])+fabs(obs[50]);
    if(actor_id==1)applied=fabs(state[3613])+fabs(state[3614])+fabs(state[3615]);
    if(actor_id!=2 && state[3600]!=0. && state[3600]!=3.)applied=0.;
    logbuf[4*t+3]=(status&16)?0.:applied;''')

def setup_world(src):
    global lab
    world.engine=extended
    try:lab=Lab(True,True,False,src+WRAP)
    finally:world.engine=engine
    lab.policies.update(base=lab.dll.long_main,test=lab.dll.long_soft)
    lib=lab.sims['full'].lib
    lib.navigator.argtypes=[ct.c_void_p,ct.c_int,ct.c_int,ct.c_int];lib.navigator.restype=None
    lib.set_capture.argtypes=[ct.c_void_p];lib.set_capture.restype=None

def schedule(start=92700000):
    rows=list(grid(start,432,[.44,.84,1.2],False))
    for c in rows:
        if c[1] not in TASKS[1:-1]:continue
        i=c[0]-start
        kind=1+(i%9+i//9%6+i//54)%2
        yield c,kind,'live'
        if c[-1]!=.84:continue
        yield c,kind,'again'
        yield c,kind,'stop'
        if i//54==0:
            for tag in ('cancel','fault','denied','blocked'):yield c,kind,tag

def inputs_for(job,actor):
    c,k,tag=job
    def inject(x,*args):
        x[50:,:3]=COMMANDS[c[1]]
        if tag in ('stop','cancel','fault','blocked'):x[250:,:3]=0.
        if tag=='again':
            a=(c[4]+2)%8*np.pi/4
            x[SECOND:SECOND+5,7:10]=[2.4*np.cos(a),2.4*np.sin(a),0.]
        if actor=='execution':
            assert not np.any(x[:,3:7])
            return
        x[:,3]=HEALTH
        if tag!='denied':x[c[3]+70:,3]+=ENABLE+CLEAR
        x[:,4]=VALID+k+FRESH+PATH+POSE+PLAN+1024
        x[:,5]=42
        x[:,6]=np.arange(len(x))+1
        if tag=='stop':x[250,4]+=STOP
        elif tag=='cancel':x[250,4]+=CANCEL
        elif tag=='fault':x[250:,4]-=VALID+FRESH
        elif tag=='blocked':x[250:,4]-=PATH
    return inject

def trial(job,actor,picture=False):
    c,kind,tag=job
    sim=lab.sims['full']
    q=np.empty((N,sim.m.nq)) if picture else None
    speeds=np.empty((N,3))
    sim.lib.navigator(speeds.ctypes.data,KEYS.index(actor),kind,c[3])
    sim.lib.set_capture(q.ctypes.data if picture else None)
    try:
        y,z,log,state,x,_,_=lab.simulate(c,actor,length=N,extra=inputs_for(job,actor))
    finally:sim.lib.set_capture(None)
    if picture:assert np.array_equal(q[:,:7],y[:,:7])
    if tag in ('stop','cancel','fault','blocked'):
        assert not speeds[250:].any() and not log[250:,3].any()
    # Three-way exogenous streams must agree before any pose-based replanning.
    shared=sha(np.ascontiguousarray(x[:,[0,1,2,*range(7,44)]]).tobytes())
    record=outcome(job,actor,y,z,log,speeds)
    record.update(shared=shared,hash=sha(y.tobytes()),controls=sha(log.tobytes()+speeds.tobytes()),
        pre=sha(y[:min(250,c[3]+70)].tobytes()),prefix5=sha(y[:250].tobytes()),prefix16=sha(y[:SECOND].tobytes()))
    if picture:return record,y,z,log,q,speeds
    return record

def rolling(v,n):
    c=np.r_[0,np.cumsum(v)]
    return c[n:]-c[:-n]
def at(mask,start=0):
    if start<0:return -1
    i=first(mask[start:])
    return i+start if i>=0 else -1
def outcome(job,actor,y,z,log,speeds):
    c,kind,tag=job
    tilt,yaw=angles(y)
    sub=(z[:,:,9]<.07)|(z[:,:,10]<2**-.5)
    fall=sub.any(1)|((y[:,15].astype(int)&2)!=0)
    f=first(fall)
    deep=first((z[:,:,9]<.060).any(1)|(z[:,:,10]<.5).any(1))
    good=(tilt<=15)&(y[:,2]>=.095)&~fall
    stable=np.zeros(N,bool)
    stable[24:]=(rolling(good,25)==25)&(rolling((y[:,7:9]>.2).any(1),25)>=20)&(
        rolling((y[:,16:18]**2).sum(1),25)<=25*3.5**2)
    u=at(stable,f)
    rel=at(fall,u)
    detect=first(log[:,0]==1)
    begin=first(log[:,0]==2)
    ready=first(log[:,0]==6)
    release=first(log[:,1]==3)
    blocked=first(log[:,1]==5)
    # Count only complete post-up intervals with fresh motion requests.
    cmd=log[:,3]>.001
    start=at(cmd,u)
    if actor=='base' and detect>=0 and u>=detect:start=-1
    if rel>=0 and start>=rel:start=-1
    end=rel if rel>=0 else N
    axis=2 if c[1].startswith('turn') else 0
    disp=np.diff(y[:,0]+1j*y[:,1])*np.exp(-.5j*(yaw[:-1]+yaw[1:]))
    req=speeds[1:,0]+1j*speeds[1:,1]
    signed=(np.diff(yaw)*np.sign(speeds[1:,2]) if axis else
        (disp*np.conj(req)).real/np.maximum(abs(req),.0001))
    # Do not credit distance gained while fallen, rolling or without a live request.
    valid=cmd[1:]&cmd[:-1]&~fall[1:]&~fall[:-1]&(tilt[1:]<=18)&(tilt[:-1]<=18)
    target=(abs(speeds[1:,2]) if axis else abs(req))*.02
    steps=support(y)
    slip=(y[:,11:13]*(y[:,7:9]>.2)).sum(1)
    served=-1
    if start>=0 and start+50<end:
        v=slice(start,end-1)
        candidates=np.flatnonzero((rolling(valid[v],50)==50)&
           (rolling(signed[v]-.12*target[v],50)>=0)&(rolling(signed[v],50)>(.12 if axis else .018))&
           (rolling(disp.real[v],50)>0 if axis else rolling(signed[v]-slip[1:][v],50)>0))
        for k in candidates:
            i=start+int(k)
            if switches(steps[i:i+51])>=2:
                served=i+50
                break
    def angle(i):return round(float(abs((yaw[i]-yaw[max(0,c[3]-1)]+np.pi)%(2*np.pi)-np.pi)),5) if i>=0 else None
    def progress(a,b):
        v=slice(a,b-1)
        return round(float(signed[v][valid[v]].sum()),5)
    forces=z[:,:,:4].reshape(-1,4)
    hit=first((forces>0).any(1))
    hit_h=first(forces[:,0]>0)
    def impulse(i,a):
        return round(float(.005*a[i:i+20].sum()),5) if i>=0 else 0.
    interrupted=tag in ('stop','cancel','fault','blocked')
    return dict(fall=f,deep=deep,stable=u,relapse=rel,detected=detect,attempt=begin,ready=ready,
        authorized=release,blocked=blocked,reason=int(log[-1,2]),start=start,served=served,
        heading=angle(u),end_heading=angle(N-1),grant=c[3]+70 if tag!='denied' else -1,
        effective=progress(0,N),post=progress(start,end) if start>=0 else None,axis='rad' if axis else 'm',
        complete_window=bool(start>=0 and start+50<end),
        at_second=bool(tag=='again' and stable[SECOND-1]),
        after_second=at(fall,SECOND) if tag=='again' else -1,
        ever_before=bool(0<=f<SECOND),stable_end=bool(stable[-1]),phase_at_5=int(log[249,0]),
        heading_ready=angle(ready),deep_before=bool(0<=deep and (u<0 or deep<=u)),late=bool(f>N-26),
        stable_pre16=bool(0<=u<SECOND and (rel<0 or rel>=SECOND)),
        upright_time=round(float(good.sum()*.02),3),sum_ns=round(float(.005*forces.sum()),5),
        head_ns=round(float(.005*forces[:,0].sum()),5),first100=impulse(hit,forces),
        head100=impulse(hit_h,forces[:,0]),peaks=forces.max(0).round(4).tolist(),
        stale_frames=int(cmd[250:].sum()) if interrupted else None,
        refused=int(np.count_nonzero(y[:,15].astype(int)&16)))
def execute(job):
    assert not lab is None
    values=[trial(job,a) for a in KEYS]
    assert len({r['shared'] for r in values})==1
    return job,values
def stamp(src):
    return dict(controller=sha(src.encode()),model=HASH,adapter=sha(WRAP.encode()),
        sim=sha(extended().encode()),script=sha(Path(__file__).read_bytes().replace(b'\r\n',b'\n')),n=N,keys=KEYS)
def archive(src,jobs,path,n):
    meta=dict(stamp(src),jobs=jobs)
    if (path/'end.json').exists():
        assert json.loads((path/'design.json').read_bytes())==json.loads(dump(meta))
        return
    path.mkdir(parents=True)
    (path/'design.json').write_text(dump(meta))
    start=time.time()
    with ProcessPoolExecutor(n,initializer=setup_world,initargs=(src,)) as pool,gzip.open(path/'pairs.jsonl.gz','xb',compresslevel=3) as file:
        for i,r in enumerate(pool.map(execute,jobs,chunksize=2),1):
            file.write((dump(r)+'\n').encode())
            if i%84==0:print(i,len(jobs),round(time.time()-start),flush=True)
    (path/'end.json').write_text(dump(dict(episodes=i*3,seconds=round(time.time()-start,2),
        sha256=sha((path/'pairs.jsonl.gz').read_bytes()))))
def smoke():
    src=locked()
    setup_world(src)
    for j,job in enumerate(schedule(91700000)):
        if j>=18:break
        _,r=execute(job)
        print(job[0][1],job[2],[(v['fall'],v['stable'],v['ready'],v['served']) for v in r],flush=True)
if __name__=='__main__':
    if sys.argv[1]=='smoke':smoke()
    else:archive(locked(),list(schedule()),OUT_J/'trials',int(sys.argv[1]))
