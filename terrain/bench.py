"""Offline T01 evaluator. Sensor truth and contact interventions stay in the engine."""
from pathlib import Path
import ctypes as ct
import hashlib
import numpy as np

from sim.native import ENGINE, PKG, compile_text, shared_library
from sim.frozen_env import Sim, inputs, assess_motion, generate
from experiment01 import score, revision
from . import reference, contact

HERE = Path(__file__).parent
# Inject the external material field in the physics translation unit only.
HOOK = """
static const double *surface, *events, *mount;
static double *logbuf;
API void set_lab(const double*t,const double*f,const double*z,double*l){
    surface=t; events=f; mount=z; logbuf=l;
}
"""
PATCH = """
    for(i=0;i<2;i++){
      logbuf[t*4+i]=exposure(m,d,c,surface,i);
      contact_patch(m,d,c,surface,i);
    }
"""
# A transient read failure skips both state update and new write; position
# commands in the pre-existing actuator queue are still delivered.
def source():
    code = ENGINE.read_text(encoding="utf8")
    def change(old, new):
        nonlocal code
        if code.count(old) != 1:
            raise ValueError(old)
        code = code.replace(old, new)
    start = code.index("    for(i=0;i<2;i++){\n      int g=(int)c->feet[i];\n      double x=")
    change(code[start:code.index("    double limit=", start)], PATCH)
    change("API int inspect(", HOOK + contact.source() + "\nAPI int inspect(")
    change("-c->home[i]+c->bias[i]", "-c->home[i]-mount[i]+c->bias[i]")
    change("double u=c->home[i]+c->scale*raw;", "double u=c->home[i]+c->scale*raw+mount[i];")
    change("    if(act(par,state", """    if(t && events[t]){
      memcpy(o+50,o-96+50,42*sizeof(double));
    }else{
    if(act(par,state""")
    change("    memcpy(d->xfrc_applied", "    }\n    logbuf[t*4+3]=state[3800];\n    memcpy(d->xfrc_applied")
    change("      step(m,d);", """      for(j=0;j<14;j++)logbuf[t*4+2]+=d->ctrl[j]*d->ctrl[j]/c->ticks;
      step(m,d);""")
    return code


def commands(seed, task):
    if task in ("left","right","blend","pivot","reverse","back","lateral"):
        return (*generate(seed,task),"omni")
    if task in ("turnL","turnR"):
        sign = 1 if task=="turnL" else -1
        x,_ = inputs(seed,410,0,noise=bool(seed))
        # Synthetic command near the field observation and its mirror.
        segments = [(50,175,(.20,-.04*sign,1.46*sign)),(175,310,(.08,-.02*sign,1.46*sign))]
        for start,end,cmd in segments:
            x[start:end,:3]=cmd
        return x, segments,"omni"
    if task in ("stand","cycle"):
        return (*inputs(seed,task,noise=bool(seed)),task)
    mode = "long" if task.startswith("long") else "short"
    return (*inputs(seed, mode, int(task[-2:])/100,noise=bool(seed)),mode)


def physical(seed,task,kind,stress):
    rng=np.random.default_rng([seed,323003])
    edge=float(rng.uniform(.075,.252)) if seed else .16
    # Shorter distance for curves. No relocation after the rollout begins.
    if task.startswith("turn"): edge*=.26
    if task.startswith("long"): edge=float(rng.uniform(2.5,6.5))
    params=dict(edge=edge)
    mat=kind
    if kind=="split":
        params.update(edge=0., axis="y")
    if kind=="splitR":
        params.update(edge=0., axis="y")
        mat="exit"
    if kind in ("deep","firm"):
        mat="mat"
        params.update(strength=1.3 if kind=="deep" else .65)
    if kind=="shear":
        mat="mat"
        params.update(mu=.83, torsion=.004)
    if kind=="slick":
        mat="wood"
    cfg=contact.profile(mat,seed=seed,**params)
    z=np.zeros(14)
    if stress in ("zero","combo"):
        z[4]=np.deg2rad(1 if (seed//4)%2 else -1)
        z[13]=-z[4]
    return np.ascontiguousarray(cfg,dtype=np.float64),z


def runscore(y,mode,segments,x,aux,events):
    tilt,yaw=score.angles(y)
    if mode=="omni":
        row=assess_motion(y,segments)
    else:
        row=score.assess(y,mode,segments)
        if mode=="long":
            row=revision.dual(dict(row,task=mode))
    n=len(y)
    mask=aux[:n,:2]>.5
    loaded=y[:,7:9]>.2
    support=score.support(y)
    soft=mask & loaded
    hard=~mask & loaded
    dual=np.all(loaded,axis=1) & (mask[:,0]!=mask[:,1])
    idx=np.flatnonzero(tilt>=10)
    onset=int(idx[0]) if idx.size else None
    prior=max(0,(onset if onset is not None else n)-10)
    before=support[prior:prior+10]
    moving=np.any(np.abs(x[:n,:3])>0,axis=1) & (y[:,95]<0)
    tr=(np.diff(y[:,0]+1j*y[:,1])*np.exp(-.5j*(yaw[:-1]+yaw[1:])))
    # Body-frame RMS error over 0.4 s windows; only commanded intervals.
    ts=np.arange(1,n-19,20)
    ts=ts[moving[ts] & moving[ts+19]]
    def err(diff,cmd):
        if not ts.size:return None
        a=np.r_[0.,np.cumsum(diff)]
        b=np.r_[0.,np.cumsum(cmd)*.02]
        ed=(a[ts+19]-a[ts-1])/.4-(b[ts+20]-b[ts])/.4
        return float(np.sqrt(np.mean(ed**2)))
    crossed=soft.any() and hard.any()
    # Entry/exit evidence requires one loaded sample on each side, in order.
    def first(a):
        ix=np.flatnonzero(a)
        return int(ix[0]) if ix.size else None
    sf=first(soft.any(axis=1))
    hf=first(hard.any(axis=1))
    returned=None
    if sf is not None and soft[-1].sum()==0:
        last=int(np.flatnonzero(soft.any(axis=1))[-1])
        ix=np.flatnonzero(hard[last+1:].any(axis=1))
        if ix.size:returned=last+1+int(ix[0])
    active=np.flatnonzero(aux[:n,3]>.0)
    rec=dict(ticks=n,elapsed=n*.02,success=bool(row["success"]),hard=row["hard"],
        errors=row["errors"],fall="fall" in row["hard"],tilt=float(tilt.max()),
        first10=onset,prior_left=int((before>0).sum()),prior_right=int((before<0).sum()),
        leftN=float(y[prior:prior+10,7].mean()),rightN=float(y[prior:prior+10,8].mean()),
        steps=score.switches(support),slip_mm=1000*float(row["slip"]),
        stop_mm=None if row.get("stop") is None else 1000*row["stop"],
        onset=row.get("onset"),yaw=float(np.degrees(yaw[-1])),drift_mm=float(y[-1,1]*1000),
        dx=row.get("dx",row.get("final_x",float(y[-1,0]))),peak_y=float(abs(y[:,1]).max()),
        vx_err=err(tr.real,x[:,0]),vy_err=err(tr.imag,x[:,1]),turn_err=err(np.diff(yaw),x[:,2]),
        power_proxy=float(aux[:n,2].mean()),jump=float(np.max(abs(np.diff(y[:,64:78],axis=0)),initial=0)),
        edge=bool(crossed),straddle=int(dual.sum()),soft_frames=int(soft.any(axis=1).sum()),
        first_soft=sf,first_hard=hf,back_on_hard=returned,
        last_active=int(active[-1]) if active.size else None,
        entry_side=int(support[sf]) if sf is not None else None,
        exit_side=int(support[returned]) if returned is not None else None,
        seconds_before10=(n if onset is None else onset)*.02,
        over_ticks=row["over_ticks"],excess=float(abs(y[:,64:78]-y[:,78:92]).max()),
        drops=int(events[:n].sum()),advanced30=row.get("advanced30"),
        trajectory=hashlib.sha256(y).hexdigest())
    return rec


class Bench:
    def __init__(self,model=None,adaptive=True):
        self.rt=reference.runtime(model)
        self.sim=Sim(self.rt.physics,compile_text("terrain",source(),True),shared_library())
        self.sim.lib.set_lab.argtypes=[ct.c_void_p]*4
        self.sim.lib.set_lab.restype=None
        self.policies=dict(self.rt.policies)
        if adaptive:
            code=(PKG/"controller.c").read_text(encoding="utf8")+"\n"+(HERE/"adaptive.c").read_text(encoding="utf8")
            self.ctrl=ct.CDLL(str(compile_text("terrain_policy",code)))
            self.ctrl.tune.argtypes=[ct.c_void_p]
            self.ctrl.tune.restype=None
            self.policies["adaptive"]=self.ctrl.adaptive
    def run(self,seed,task,kind,stress="base",actor="code",knobs=None,trace=False):
        x,seg,mode=commands(seed,task)
        sim=self.sim
        contact.restore(sim)
        fam=seed%4
        c=sim.reset(seed,fam,reference.profile(actor))
        cfg,z=physical(seed,task,kind,stress)
        if kind=="slick":
            c.ground[:]=np.asarray(c.ground)*.83
        lost=np.zeros(len(x))
        if stress in ("bus","combo"):
            # Sparse one-cycle holds are a sensitivity test, not measured timings.
            rng=np.random.default_rng([seed,321])
            lost[rng.integers(53,len(x)-10,max(1,len(x)//83))]=1.
        elif stress not in ("zero","base"):
            raise ValueError(stress)
        aux=np.zeros((len(x),4))
        sim.lib.set_lab(*(v.ctypes.data for v in (cfg,lost,z,aux)))
        if actor=="adaptive":
            k=np.ascontiguousarray(knobs,dtype=float)
            if k.shape!=(12,) or not np.isfinite(k).all():raise ValueError("knobs")
            self.ctrl.tune(k.ctypes.data)
        y=sim.run(self.policies[actor],x,self.rt.params,stopx=10 if mode=="long" else 0)
        if not np.isfinite(y).all() or np.any(y[:,15].astype(int)&8):
            raise RuntimeError(("solver/actor failure",seed,kind,task,actor))
        # A controller refusal ends the episode before mj_step. The final row
        # has no pose. Keep the full trace hash, score the last real pose and
        # propagate the original invalid bit as a hard failure.
        refused=bool(int(y[-1,15])&16)
        valid=y
        if refused:
            if len(y)<2:raise RuntimeError("invalid initial state")
            valid=y[:-1].copy()
            valid[-1,15]=int(valid[-1,15])|16
        row=runscore(valid,mode,seg,x,aux,lost)
        row.update(refused=refused,trajectory=hashlib.sha256(y).hexdigest())
        row.update(seed=seed,family=fam,kind=kind,task=task,stress=stress,actor=actor,
            lag=int(c.lag*5),imu=int(c.imu_lag*20),surface=cfg.tolist(),
            trigger=int(sim.state[3820]),first_trigger=int(sim.state[3821])-1,alpha_end=float(sim.state[3800]))
        return (row,y,aux[:len(y)]) if trace else row

