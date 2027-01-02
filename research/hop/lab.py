"""H01 offline paired, locked mechanics. All distances in mm."""
import os
for key in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS"):os.environ[key]="1"
from pathlib import Path
import ctypes as ct, hashlib
import numpy as np
from sim import native
from sim.frozen_env import Sim,inputs
from terrain import contact
from terrain.bench import source
from rise.lab import chair
from experiment01.score import angles,sliding
HERE=Path(__file__).parent

def engine():
    code=source()
    for a,b in [
        ("static void dynamics(",(HERE/"observe.c").read_text()+"\nstatic void dynamics("),
        ("*v)/p[12];","*v)/p[12];if((weak==1&&i<5)||(weak==2&&i>=9))d->ctrl[i]*=.90;"),
        ("step(m,d);","step(m,d);capture(m,d,c,force,t,k);"),
        ("if(leg<0){if(f[0]>.2)return 4;continue;}","if(leg<0)continue;"),
        ("if(!(o[2]>=.07 && (1.-2.*(o[4]*o[4]+o[5]*o[5]))>=.7071067811865476))status|=2;",
         "if(!(o[2]>=.003&&o[2]<=.45))status|=2;")]:
        assert code.count(a)==1,a
        code=code.replace(a,b)
    return native.compile_text("hop",code,True)

WRAP="""
API int replay(const double*p,double*s,const double*o,double*u){
    int j=(int)s[992]++;
    if(!s[990]){
        int status=j<210?duck_action(p,s,o,u,ACTION_READY,HOP_STABLE):
                        duck_step(p,s+2048,o,u,HEALTH);
        if(!status)return 0;
        s[990]=j+1.;
    }
    /* No write. Keep the last request for diagnostic continuation only. */
    for(int i=0;i<14;i++)u[i]=o[34+i];
    return 0;
}
"""

def intervals(mask):
    a=np.diff(np.r_[0,mask,0].astype(int))
    return list(zip(np.flatnonzero(a==1),np.flatnonzero(a==-1)))

def metrics(y,h,state):
    tilt,yaw=angles(y)
    fr=(h[:,15].reshape(-1,4).max(1)==0)
    air=intervals(fr[50:210])
    clearance=h[3::4,9:11].min(1)
    rise=y[50:210,2].max()-y[35:50,2].mean()
    gap=clearance[50:210][fr[50:210]].max(initial=0)
    flight=max((j-i for i,j in air),default=0)>=2 and gap>=.005 and rise>=.01
    def stable(t):
        return (tilt[t-25:t].max()<8 and (y[t-25:t,7:9]>=.2).all()
            and np.linalg.norm(y[t-25:t,:2]-y[t-26,:2],axis=1).max()<=.015)
    limit=bool((y[:,15].astype(int)&1).any())
    support=h[:,13].max()>.2
    fall=tilt.max()>45
    strict=flight and not (limit or support or fall or state[990]) and stable(210) and stable(len(y)) and state[902]>0
    # Geometric no-contact intervals. Exclude step transitions and contact after fall.
    runs=[(i+200,j+200) for i,j in intervals(h[200:440,14]==0)
          if j-i>=8 and i>0 and j<240]
    f=np.array([np.cos(yaw[49]),np.sin(yaw[49])])
    net=float((y[-25:,:2].mean(0)-y[49,:2])@f*1000)
    side=float((y[-25:,:2].mean(0)-y[49,:2])@[-f[1],f[0]]*1000)
    d=foot=impact=pre=post=duration=dxbase=0.
    slip=sliding(y)*1000
    i=j=0
    if runs:
        i,j=max(runs,key=lambda z:z[1]-z[0])
        duration=5*(j-i)
        d=float((h[j,:2]-h[i,:2])@f*1000)
        feet=h[:,[3,4,6,7]].reshape(-1,2,2)
        foot=float(((feet[j]-feet[i-1])@f).min()*1000)
        impact=float(h[j:j+36,11:13].sum(1).max())
        pre=float(sliding(y[50:i//4])*1000) if i>=204 else 0.
        post=float(sliding(y[j//4:])*1000)
        dxbase=float((y[j//4,:2]-y[i//4,:2])@f*1000)
    valid=bool(strict and len(runs)==1 and slip<=50 and min(d,foot,net)>0)
    return dict(ok=bool(strict),flight=bool(flight),fall=bool(fall),refusal=int(state[990]),
        support=bool(support),limit=limit,balanced=bool(stable(210)),walk=bool(stable(len(y))),
        valid=valid,credit=min(d,foot,net) if valid else 0.,com=d,foot=foot,net=net,side=side,
        duration=int(duration),lift=int(i),land=int(j),runs=len(runs),rise=1000*rise,gap=1000*gap,
        slip=slip,pre=pre,post=post,impact=impact,force=float(h[:,11:13].sum(1).max()),
        speed=float(h[:,16].max()),effort=float(h[:,17].mean()),jump=float(abs(np.diff(y[:,64:78],axis=0)).max()),
        tilt=float(tilt.max()),base_boundary=dxbase,sha=hashlib.sha256(y).hexdigest(),
        substeps=hashlib.sha256(h).hexdigest())

def adjust(q,k):
    # Mirror offsets about the sagittal plane. Preserve existing bounds.
    a=q[64:64+60*14].reshape(60,14)
    for (lo,hi),d in zip([(9,22),(22,30),(30,36),(36,49)],np.array(k[:12]).reshape(4,3),strict=True):
        a[lo:hi,2:5]+=d
        a[lo:hi,11:14]-=d
    if len(k)>12:
        # Earlier reversal of knee torque, plus a small tuck during flight.
        a[31,3]+=k[12];a[31,12]-=k[12]
        a[34:39,3]+=k[13];a[34:39,12]-=k[13]

class Lab:
    def __init__(self):
        self.rt=native.Runtime()
        self.sim=b=Sim(self.rt.physics,engine(),native.shared_library())
        chair(b)
        b.lib.set_lab.argtypes=[ct.c_void_p]*4
        b.lib.set_lab.restype=None
        b.lib.trace_to.argtypes=[ct.c_void_p,ct.c_int]
        b.lib.trace_to.restype=None
        self.ctrl=ct.CDLL(str(native.compile_text("jump", (native.PKG/"controller.c").read_text()+WRAP)))
        p=self.p=self.rt.params.copy()
        q=p[int(p[int(p[5])+6]):]
        assert (q[0],q[1],q[20])==(60.,60.,0.)
        self.q=q[:904]
        self.base=self.q.copy()
    def run(self,seed,kind,knobs=None,trace=False):
        b=self.sim
        contact.restore(b)
        c=b.reset(seed,seed%4)
        b.m.geom_friction[b.m.geom_contype==4,0]=np.random.default_rng([seed,52321]).uniform(.5,1.1) if seed else .8
        x,_=inputs(seed,310,0.,noise=bool(seed))
        cfg=contact.profile("mat" if kind=="mat" else "wood",seed)
        z=np.zeros(14)
        if kind=="zero":
            z[4]=np.deg2rad(1 if (seed//4)%2 else -1)
            z[13]=-z[4]
        if kind=="sag":c.voltage,c.drop=7.2,.22
        if kind=="late":c.lag,c.imu_lag=6,1
        weak=1+(seed//4)%2 if kind=="weak" else 0
        events=np.zeros(len(x))
        log=np.zeros((len(x),4))
        h=np.zeros((len(x)*4,18))
        b.lib.set_lab(*(a.ctypes.data for a in (cfg,events,z,log)))
        b.lib.trace_to(h.ctypes.data,weak)
        self.q[:]=self.base
        if knobs is not None:adjust(self.q,knobs)
        y=b.run(self.ctrl.replay,x,self.p)
        if not np.isfinite(y).all() or not np.isfinite(h).all() or len(y)!=len(x) or np.any(y[:,15].astype(int)&(8|16|2)):
            raise RuntimeError((seed,kind,"engine failure"))
        r=metrics(y,h,b.state)
        r.update(seed=seed,kind=kind,weak=weak,lag=int(c.lag*5),imu=int(c.imu_lag*20))
        return (r,y,h) if trace else r
