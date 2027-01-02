"""Independent event scoring. No generated labels or task outcomes enter control."""
from .evolve import *
from . import fork
import gzip,hashlib
SOFT=[-1]+initial[1:]
def events(job,r,y,z,l,s):
    c,kind,tag=job
    tilt,yaw=j.angles(y)
    fallen=((z[:,:,9]<.07)|(z[:,:,10]<2**-.5)).any(1)|((y[:,15].astype(int)&2)!=0)
    valid=(tilt<=18)&~fallen&(l[:,3]>.001)
    disp=np.diff(y[:,0]+1j*y[:,1])*np.exp(-.5j*(yaw[:-1]+yaw[1:]))
    turn=c[1].startswith('turn')
    v=s[1:,0]+1j*s[1:,1]
    demand=abs(s[1:,2]) if turn else abs(v)
    d=np.diff(yaw)*np.sign(s[1:,2]) if turn else (disp*np.conj(v)).real/np.maximum(abs(v),1e-6)
    good=valid[1:]&valid[:-1]
    steps=j.support(y)
    fall,up,rel=[r[key] for key in ('fall','stable','relapse')]
    def progress(start):
        g=good[start:]
        dist=float(d[start:][g].sum())
        gain=dist/max(.00001,float(demand[start:].sum()*.02))
        steps_ok=j.switches(steps[start:])>=4
        slip=(y[start+1:,11:13]*(y[start+1:,7:9]>.2)).sum(1)[g].sum()
        other=disp[start:].real[g].sum()>0 if turn else dist>slip
        return round(gain,6),bool(gain>=.4 and steps_ok and other)
    total,travel=progress(49)
    tail,end=progress(len(y)-201)
    post,after=progress(max(up,49))
    f=fall>=0
    motion=tag in ('live','again','early','late')
    late=bool(f and (fall>=len(y)-200 or up>len(y)-201))
    no_time=bool(up>=0 and up>len(y)-251)
    stop=tag in ('cancel','halt')
    still=bool(np.linalg.norm(y[-1,:2]-y[-51,:2])<.025 and abs(yaw[-1]-yaw[-51])<.15)
    replay=int((l[250:,3]>.001).sum()) if stop else 0
    sustained=bool(r['stable_end'] and rel<0 and (not f or up>=0))
    resumed=bool(f and r['served']>=0 and sustained and end and after and not late)
    north=bool(sustained and ((motion and travel and end and (not f or resumed)) or (stop and still and not replay)))
    r.update(north=north if motion or stop else None,continued=resumed if motion and f else None,
        gain=total,last_gain=tail,post_gain=post,late4=late,short5=no_time,still=still,
        replay=replay,repeat5=bool(rel>=0 and rel-up<=250),
        external=bool(tag=='again' and rel>=j.SECOND and up<j.SECOND),
        slip=float(np.sum(y[:,11:13]*(y[:,7:9]>.2))),clip=int(((y[:,15].astype(int)&1)!=0).sum()),
        peak_load=z[:,:,6:9].max((0,1)).tolist(),changes=float(np.mean(np.diff(y[:,78:92],axis=0)**2)),
        idle=float(((z[:,:,10].mean(1)<.5)&(np.linalg.norm(y[:,16:18],axis=1)<.7)).sum()*.02))
    return r
def command(job,actor):
    if job[-1]!='halt':return grant(job,actor)
    def inject(x,*args):
        original_inputs(job,actor)(x,*args)
        x[250:,:3]=0.
    return inject
def long(job,k,actor='test'):
    setp(k)
    r,y,z,l,q,s=j.trial(job,actor,True)
    return events(job,r,y,z,l,s)
def short(c,k,actor='test'):
    setp(k)
    sim=j.lab.sims['full']
    speeds=np.empty((350,3))
    sim.lib.navigator(speeds.ctypes.data,j.KEYS.index(actor),1,c[3])
    sim.lib.set_capture(None)
    old=j.lab.policies[actor]
    if actor!='execution':j.lab.policies[actor]=j.lab.dll.adaptive if actor=='base' else j.lab.dll.candidate
    try:
        d=j.lab.simulate(c,actor)
        return j.score(c,d)
    finally:j.lab.policies[actor]=old
def earlier(c):
    b.H.params({'previous':params+[0.]*56})
    return chair(c,initial,'previous')
def start_score():
    init()
    j.inputs_for=command
def measure(job,ks,controls):
    typ,c=job
    if typ=='seat':
        a=[chair(c,k)for k in ks]
        if controls:a.extend([earlier(c),chair(c,initial,'student'),chair(c,initial,'onnx')])
    else:
        fn=short if typ=='short' else long
        a=[fn(c,k) for k in ks]
        if controls:a.extend([fn(c,SOFT,'base'),fn(c,SOFT,'execution')])
        if typ=='long':assert len({r['shared'] for r in a})==1
    return a
def runjob(t):
    job,ks,controls=t
    return job,measure(job,ks,controls)
def dump_rows(folder,name,pool,jobs,ks,controls=False):
    path=folder/(name+'.gz')
    begin=time.time()
    with gzip.open(path,'xt',compresslevel=2) as f:
        for i,v in enumerate(pool.map(runjob,((job,ks,controls) for job in jobs),chunksize=3),1):
            f.write(json.dumps(v,default=float,separators=(',',':'),allow_nan=False)+'\n')
            if i%500==0:print(name,i,round(time.time()-begin,2),flush=True)
    print(name,len(jobs),round(time.time()-begin,2),flush=True)
def read(folder,name):
    with gzip.open(folder/(name+'.gz'),'rt') as f:
        yield from map(json.loads,f)
if __name__=='__main__':
    start_score()
    for job in [('short',j.grid(111980000,3,[.84])[2]),('long',cohort(111980000,5)[0]),('seat',next(b.C.disturbances(111980900,1)))]:
        r=measure(job,[SOFT,anchor()],True)
        print(job,[tuple(z.get(t) for t in ['fall','stable','north','gain','success','done']) for z in r])

