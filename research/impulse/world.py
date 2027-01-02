"""Two independent evaluation tracks. Full-body contacts do not change walk scores."""
import os
for env in ('OMP_NUM_THREADS','MKL_NUM_THREADS','OPENBLAS_NUM_THREADS'):
    os.environ[env]='1'
from pathlib import Path
import json,hashlib,ctypes as ct
import numpy as np
from sim import native
from terrain import bench,contact,reference
from rise.lab import chair
from experiment01.score import angles,support,switches,sliding
from experiment01.omni import assess_motion
HERE=Path(__file__).resolve().parent
BASE=HERE.parent/'v2/g37/original'
ROOT=HERE.parent
OUT=HERE/'evidence'
LOCK=json.loads((BASE/'lock.json').read_bytes())
MODEL=ROOT.parent/'microduck_heuristic/local/model/policy.onnx'
def sha(data):return hashlib.sha256(data).hexdigest()
def parent():
    data=(BASE/'merged.c').read_bytes()
    if sha(data)!=LOCK['sources']['merged'][0]:raise ValueError('G37+RR01 mismatch')
    return data.decode()
def engine():
    src=bench.source()
    def change(a,b):
        nonlocal src
        if src.count(a)!=1:raise ValueError(a)
        src=src.replace(a,b)
    change('API int rollout(',(HERE/'instrument.c').read_text()+'\nAPI int rollout(')
    change('      step(m,d);','      step(m,d);observe_step(m,d,c,force,t*(int)c->ticks+k);')
    change('if(leg<0){if(f[0]>.2)return 4;continue;}','if(leg<0){out[94]+=f[0];continue;}')
    change('o[94]=obs[48];o[95]=stop;','o[94]=0.;o[95]=0.;')
    change('if((status&~1) || (status&&early) ||','if((status&8) ||')
    # A refusal holds the last delivered setpoint, with no filter update.
    # The policy can still inspect observations and the separate permission bits.
    change('if(act(par,state,obs,o+50)){o[15]=16;return t+1;}',
           '''int refused=act(par,state,obs,o+50);
    if(refused){
      if(!t){o[15]=16;return 1;}
      memcpy(o+50,o-96+50,42*sizeof(double));status|=16;
    }else{''')
    change('    logbuf[t*4+3]=state[3800];','    }\n    logbuf[t*4+3]=state[3800];')
    return src

COMMANDS={'stand':(0.,0.,0.),'walk':(.20,0.,0.),'fast':(.30,0.,0.),'back':(-.16,0.,0.),
          'sideL':(0.,.12,0.),'sideR':(0.,-.12,0.),'turnL':(.13,-.04,1.3),
          'turnR':(.13,.04,-1.3),'stop':(.2,0.,0.)}
# case: machine, task, terrain, onset, direction index, waveform, total impulse (N s)
def commands(case,length=350):
    seed,task,kind,t,d,w,J=case
    x,_=bench.inputs(seed,length,0.,noise=True)
    v=COMMANDS[task]
    end=155 if task=='stop' else 250
    x[50:end,:3]=v
    alpha=(d%8)*np.pi/4
    pitch=(0.,-.43,.43)[d//8]
    axis=np.array([np.cos(alpha)*np.cos(pitch),np.sin(alpha)*np.cos(pitch),np.sin(pitch)])
    intervals={'hit':[(0,5)],'press':[(0,18)],'train':[(0,4),(10,4),(20,4)]}[w]
    for i,n in intervals:x[t+i:t+i+n,7:10]=axis*J/(sum(z[1] for z in intervals)*.02)
    return x,[(50,end,v)],t+sum(intervals[-1])
def surface(seed,task,kind):
    edge=.16
    axis='x'
    if task.startswith('side'):axis='y';edge=.105
    if task=='stand':edge=.025
    if task.startswith('turn'):edge=.055
    if kind in ('enter','exit') and task in ('back','sideR'):
        kind='enter' if kind=='exit' else 'exit'
        edge=-edge
    return contact.profile(kind,seed=seed,axis=axis,edge=edge)
class Lab:
    def __init__(self,network=False,full=True,walk=True,source=None):
        self.rt=reference.runtime(MODEL if network else None)
        self.policies=dict(self.rt.policies)
        src=source if source else parent()
        self.dll=ct.CDLL(str(native.compile_text('impulse',src)))
        self.dll.tune.argtypes=[ct.c_void_p];self.dll.tune.restype=None
        self.gains=np.asarray(LOCK['sources']['merged'][1],float)
        self.dll.tune(self.gains.ctypes.data)
        self.policies['base']=self.dll.adaptive
        if hasattr(self.dll,'candidate'):self.policies['test']=self.dll.candidate
        self.sims={}
        for mode in (['full'] if full else [])+(['walk'] if walk else []):
            code=engine() if mode=='full' else bench.source()
            b=native.Sim(self.rt.physics,native.compile_text('push_'+mode,code,True),native.shared_library())
            if mode=='full':
                chair(b)
                b.lib.observe.argtypes=[ct.c_void_p];b.lib.observe.restype=None
                assert b.m.body(10).name=='jaw_soft'
            b.lib.set_lab.argtypes=[ct.c_void_p]*4;b.lib.set_lab.restype=None
            self.sims[mode]=b
    def simulate(self,case,actor='base',mode='full',length=350,extra=None,alt=False):
        seed,task,kind,t,d,w,J=case
        sim=self.sims[mode]
        x,seg,off=commands(case,length)
        contact.restore(sim)
        c=sim.reset(seed,seed%4,reference.profile(actor),alt=alt)
        cfg=surface(seed,task,kind)
        drop=np.zeros(length);zero=np.zeros(14);aux=np.zeros((length,4))
        if extra:extra(x,c,drop,zero)
        sim.lib.set_lab(*(a.ctypes.data for a in (cfg,drop,zero,aux)))
        traces=None
        if mode=='full':
            traces=np.zeros((length,int(c.ticks),16))
            sim.lib.observe(traces.ctypes.data)
        y=sim.run(self.policies[actor],x,self.rt.params)
        if not np.isfinite(y).all() or np.any(y[:,15].astype(int)&8):raise RuntimeError(('solver',case))
        if mode=='full' and (len(y)!=length or not np.isfinite(traces).all()):raise RuntimeError('bad trace')
        return y,traces,aux,sim.state.copy(),x,seg,off

