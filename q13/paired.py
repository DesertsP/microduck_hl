"""Counterfactual windows on one event. Archive metrics only."""
from . import lab as L
from .lab import r,np,ct,select,HERE,json,hashlib,SYS
import itertools,sys
mj=r.mj
arms=['q12','v5','q13','onnx']
def run(actor,par,start,fr=.8,imu=0,mode='diff',own=False,push=None,observer=None):
    select(actor)
    i0=r.T+start
    c=r.b.init(i0,mode)
    m,d=r.s.m,r.s.d
    m.geom_friction[m.geom_contype==4,0]=fr
    r.apply(r.s,c,par)
    if not par.get('stock'):c.voltage=r.x['volt'][i0];c.drop=0
    mj.mj_forward(m,d)
    pen=min([ctc.dist for ctc in d.contact if 0 in ctc.geom]+[0.])
    if pen<-.0002:d.qpos[2]-=pen+.0002;mj.mj_forward(m,d)
    h,u,prefix=r.prime(start)
    seq=np.empty((300-start+8,14));seq[:8]=r.b.cmd[i0-8:i0]
    if own:
        assert len(prefix)>=8
        seq[:8]=np.clip(prefix[-8:],c.low[:],c.high[:])
    state=[];fault=None;prev=r.real[i0].copy()
    walk=np.zeros(4096);tmp=np.empty(22);tail=[];clipped=0;peakjump=0
    complete=False
    for i,t in enumerate(range(start,300)):
        y=r.measure();state.append(y)
        a=y.copy()
        if imu:a[14:]=prev[14:]
        speed=d.qvel[6::2]+d.qvel[7::2]
        if t<200:
            prev_u=u
            u,rc=L.act(h,t,a,speed,u)
            if observer is not None:
                u=observer(t,a,speed,prev_u,u,rc,h,m,d,c)
            if t==199:complete=not fault and (actor=='onnx' or bool(h[902]))
        elif fault is None:
            obs=np.r_[a[17:],a[14:17],a[:14]-r.home,speed,u,np.zeros(13)].astype('f').astype('d')
            out=np.zeros(14)
            args=(r.p.ctypes.data,walk.ctypes.data,obs.ctypes.data,out.ctypes.data)
            if actor in ('joint','student'):
                rc=L.models[actor].candidate(*args)
            else:
                rc=L.models['q12'].duck_step(*args,31)
            if not rc:u=out.astype('f').astype('d')
        if rc and fault is None:fault=t
        target=r.home+u
        seq[i+8]=np.clip(target,c.low[:],c.high[:])
        clipped+=int(abs(target-seq[i+8]).max()>1e-7)
        peakjump=max(peakjump,abs(seq[i+8]-seq[i+7]).max())
        if t>=274:
            feet=list(map(int,r.s.w.feet));loads=np.zeros(3)
            for j,contact in enumerate(d.contact):
                if 0 not in contact.geom:continue
                gid=sum(contact.geom)
                force=np.zeros(6);mj.mj_contactForce(m,d,j,force)
                loads[feet.index(gid) if gid in feet else 2]+=force[0]
            tail.append(np.r_[d.qpos[:3],loads])
        prev=y
        if push is not None:
            onset,impulse=push
            assert m.body_jntadr[1]==0 and m.jnt_type[0]==mj.mjtJoint.mjJNT_FREE
            d.xfrc_applied[1,0]=impulse/.1 if onset<=t<onset+5 else 0.
        r.b.gap(m._address,d._address,r.s.v.mj_step,ct.byref(c),seq[i:].ctypes.data,1,par.get('lag',4),tmp.ctypes.data)
        assert not any(w.number for w in d.warning)
    state=np.array(state);tail=np.array(tail)
    v=r.metrics(state,start)
    end=r.metrics(state[-25:],275)['peak']
    support=bool((tail[1:,3:5]>=.2).all() and tail[1:,5].max()<.2)
    drift=float(np.linalg.norm(tail[1:,:2]-tail[0,:2],axis=1).max())
    v.update(fault=fault,trigger=bool(h[926]),finished=bool(complete),clip=clipped,
        stable=bool(v['first45'] is None and fault is None and complete and support and end<8 and drift<=.015),
        support=support,end=round(end,3),drift_mm=round(drift*1000,2),jump=round(float(np.degrees(peakjump)),3))
    if push is not None:
        v.update(response=int(walk[3300]),shield=int(walk[3301]))
    return v,state
def cases():
    for group in ['stock','old','new']:
        for start in [-166,0,30,50,60,70]:
            yield 'standard',group,start,{}
    for t,mode,own in itertools.product([55,60,65,70],['diff','zero','native'],[False,True]):
        yield 'anchor','new',t,dict(mode=mode,own=own)
    for lag,fr,res in itertools.product([2,3,4],[.4,.5,.6,.7,.8,1.],[1.15,1.175,1.2,1.225,1.25]):
        yield 'stress','new',-166,dict(lag=lag,fr=fr,res=res,imu=1)
def one(case):
    label,model,start,kw=case
    par=dict(r.pars[model])
    options=kw.copy()
    for n in ['lag','res']:
        if n in options:par[n]=options.pop(n)
    row={}
    for name in arms:
        v,y=run(name,par,start,**options)
        if name=='q12':
            if label=='standard':
                with np.load(r.DIR/'rise.npz') as ref:
                    assert np.array_equal(y[:200-start],ref[f'{model}_1_{start}'])
            if label=='stress':
                idx=list(cases())[42:].index(case)
                with np.load(r.DIR/'near.npz') as ref:
                    assert np.array_equal(y[:126-start],ref[str(idx)])
        row[name]=v
    return case,row
if __name__=='__main__':
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(6,initializer=L.load) as pool:
        rows=list(pool.map(one,cases()))
    with (HERE/'paired.json').open('x') as f:json.dump(rows,f,allow_nan=False)
    print(len(rows))
