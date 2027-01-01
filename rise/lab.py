"""R01. Offline q09 sit toggle replay, no hardware dependencies."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
from pathlib import Path
import ctypes as ct,json,hashlib
import numpy as np
import mujoco as mj
from sim import native
from sim.frozen_env import Sim,LOCAL,inputs
from terrain import contact
from terrain.bench import source
from experiment01.score import angles
HERE=Path(__file__).parent
BASE=[0]*6

def toggle(wait,repeat=True):
    """Scripted, quantized operator requests. Held and rising are distinct."""
    if not isinstance(wait,int) or wait<0:raise ValueError(wait)
    requests={0,150+wait}
    if repeat:requests.add(148 if wait==77 else 44)
    active=False
    rejected=[]
    flags=[]
    for t in range(150+wait+200):
        if t in requests:
            if 0<t<150:rejected.append(t)
            else:active=not active
        flags.append(float(active))
    return flags,rejected

def engine():
    code=source()
    for a,b in [
        ("if(leg<0){if(f[0]>.2)return 4;continue;}","if(leg<0){out[94]+=f[0];continue;}"),
        ("o[94]=obs[48];o[95]=stop;","o[94]=0.;o[95]=0.;"),
        ("if(!(o[2]>=.07 && (1.-2.*(o[4]*o[4]+o[5]*o[5]))>=.7071067811865476))status|=2;",
         "o[95]=d->subtree_com[3];if(!(o[2]>=.003 && o[2]<=.45))status|=2;")]:
        assert code.count(a)==1
        code=code.replace(a,b)
    return native.compile_text("seat",code,True)

def chair(sim):
    # Same floor-body contact augmentation as experiment01/rise_world.py.
    spec=mj.MjSpec.from_file(str(LOCAL/"robot/scene_walk_backlash.xml"))
    for g in spec.geoms:
        if g.name=="floor":g.conaffinity=5
        if g.group==2 and g.contype==0 and g.parent.name not in ("ankle_left","ankle_right"):
            g.contype,g.conaffinity,g.condim,g.priority=4,0,3,1
    old=sim.m
    m=spec.compile()
    for k in "body_mass body_inertia body_iquat body_ipos actuator_gainprm actuator_biasprm actuator_forcelimited actuator_ctrllimited dof_armature dof_damping dof_solref dof_solimp".split():
        getattr(m,k)[:]=getattr(old,k)
    for k in "integrator iterations ls_iterations cone impratio timestep".split():
        setattr(m.opt,k,getattr(old.opt,k))
    m.geom_priority[sim.w.feet]=1
    m.geom_condim[sim.w.feet]=3
    sim.m=sim.w.m=m

class Lab:
    def __init__(self):
        self.rt=native.Runtime()
        self.sim=b=Sim(self.rt.physics,engine(),native.shared_library())
        chair(b)
        b.lib.set_lab.argtypes=[ct.c_void_p]*4
        b.lib.set_lab.restype=None
        self.ctrl=ct.CDLL(str(native.compile_text("getseat",(native.PKG/"controller.c").read_text()+"\n"+(HERE/"rise.c").read_text())))
        self.ctrl.configure.argtypes=[ct.c_void_p]
        self.ctrl.configure.restype=None
        p=self.rt.params
        q=p[int(p[int(p[5])]):]
        assert (q[0],q[20],q[29],q[31])==(200.,1.,164.,32.)

    def run(self,seed,wait=106,prior=False,stress="base",kind="wood",g=BASE):
        b=self.sim
        contact.restore(b)
        c=b.reset(seed,seed%4)
        hulls=np.flatnonzero(b.m.geom_contype==4)
        b.m.geom_friction[hulls,0]=np.random.default_rng([seed,52321]).uniform(.5,1.1) if seed else .8
        prefix=230 if prior else 0
        begin=prefix+150+wait
        x,_=inputs(seed,begin+300,0.,noise=bool(seed))
        if prior:x[50:150,0]=.16
        x[prefix:begin+200,3]=1
        x[begin+200:,3]=2
        flags,rejected=toggle(wait)
        x[prefix:begin+200,0]=flags
        cfg=contact.profile(kind,seed)
        z=np.zeros(14)
        if stress in ("zero","combo"):
            z[4]=np.deg2rad(1 if (seed//4)%2 else -1)
            z[13]=-z[4]
        if stress in ("weak","combo"):
            i=4 if seed%2 else 13
            c.fr[i]*=1.15
        events=np.zeros(len(x))
        if stress in ("drop","combo"):
            events[begin+22]=1
            # Delay the host handoff by one tick after a missed update.
            x[begin+200,3]=1
        log=np.zeros((len(x),4))
        b.lib.set_lab(*(a.ctypes.data for a in (cfg,events,z,log)))
        gains=np.ascontiguousarray(g,dtype=float)
        if gains.shape!=(6,) or not np.isfinite(gains).all():raise ValueError(g)
        self.ctrl.configure(gains.ctypes.data)
        y=b.run(self.ctrl.replay,x,self.rt.params)
        if not np.isfinite(y).all() or len(y)!=len(x) or np.any(y[:,15].astype(int)&(8|16|2)):
            raise RuntimeError((seed,stress,"invalid physics"))
        tilt=angles(y)[0]
        pitch=np.degrees(np.arctan2(2.*(y[:,3]*y[:,5]-y[:,4]*y[:,6]),1.-2.*(y[:,4]**2+y[:,5]**2)))
        seat=float(np.mean(y[prefix+35:prefix+50,2]))
        j=begin-1
        early=j+30
        hard=[]
        if (y[:,15].astype(int)&1).any():hard.append("limit")
        if tilt.max()>45:hard.append("fall")
        if b.state[990]:hard.append("refusal")
        bad=[]
        if float(y[-25:,94].max())>=.2 or not (y[-25:,7:9]>=.2).all() or tilt[-25:].max()>=8 or np.linalg.norm(y[-25:,:2]-y[-26,:2],axis=1).max()>.015:bad.append("balance")
        if seat-y[prefix+125:begin,2].max()<.035 or tilt[prefix+125:begin].max()>=35:bad.append("seat")
        if abs(y[-20:,2].mean()-seat)>.012:bad.append("height")
        if b.state[902]!=1. or int(b.state[992])!=wait:bad.append("incomplete")
        fall=np.flatnonzero(tilt>45.)
        v=dict(seed=seed,wait=wait,prior=prior,stress=stress,kind=kind,lag=c.lag*5,imu=c.imu_lag*20,
            hard=hard,bad=bad,ok=not(hard or bad),hold=int(b.state[992]),reason=int(b.state[9]),
            rejected=int(b.state[990]-begin-1) if b.state[990] else None,
            fall_tick=int(fall[0]-begin) if len(fall) else None,
            fall_pitch=float(pitch[fall[0]]) if len(fall) else None,
            pitch600=float(pitch[early]),x600=1000*(y[early,0]-y[j,0]),com600=1000*(y[early,95]-y[j,95]),
            rise600=1000*(y[early,2]-y[j,2]),seat_mm=1000*(seat-y[j,2]),
            x_wait=1000*(y[j,0]-y[prefix+149,0]),pitch_wait=pitch[j]-pitch[prefix+149],
            load600=y[early,7:9].tolist(),seat_load=y[j,7:9].tolist(),other600=y[early,94],
            tilt=float(tilt.max()),end_tilt=float(tilt[-25:].max()),height=1000*(y[-20:,2].mean()-seat),
            jump=float(np.abs(np.diff(y[:,64:78],axis=0)).max()),active=int(b.state[984]),
            rejected_buttons=rejected,start_hash=hashlib.sha256(y[:begin]).hexdigest(),
            traj=hashlib.sha256(y).hexdigest())
        return v,y

