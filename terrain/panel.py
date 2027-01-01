"""Additional paired regression panels. Extra stresses exist in the engine only."""
from . import run,bench
from .bench import HERE
import ctypes as ct
import json
import itertools
import argparse
import hashlib

# step up then slow into a turn, returning to forward with no state reset
def joystick(seed, task):
    if not task.startswith("stick"):return original_commands(seed,task)
    s=1 if task=="stickL" else -1
    steps=[(.14,0.,0.),(.30,0.,0.),(.20,-.04*s,1.46*s),(.08,-.02*s,1.46*s),(.20,0.,0.)]
    seg=[(50+125*i,175+125*i,cmd) for i,cmd in enumerate(steps)]
    x,_=bench.inputs(seed,seg[-1][1]+100,0.,noise=True)
    for a,b,cmd in seg:x[a:b,:3]=cmd
    return x,seg,"omni"

original_commands=bench.commands
original_source=bench.source

def source():
    src=original_source()
    mark="static void dynamics("
    key="*v)/p[12];"
    assert src.count(mark)==src.count(key)==1
    return src.replace(mark,"""static int weakened;
API void weak(int side){weakened=side;}
"""+mark).replace(key,key+"""
    /* Raise effective motor resistance for one leg by 1/9. Apply once. */
    if((weakened==1 && i<5)||(weakened==2 && i>=9))d->ctrl[i]*=.90;
""")

class Panel(bench.Bench):
    def __init__(self,rev=None):
        super().__init__(adaptive=rev is None)
        if rev:
            from reverse import lab
            self.rev=rev
            self.dll=lab.install(self,rev)
            self.rev_hash=hashlib.sha256(lab.source(rev).encode()).hexdigest()
        self.sim.lib.weak.argtypes=[ct.c_int]
        self.sim.lib.weak.restype=None
        self.loaded=False
        w=self.sim.w
        reset=w.reset
        def preload(case):
            # World.reset recomputes mj_setConst after the inertial change.
            if self.loaded:
                ratio=1.+.04/w.m.body_mass[1]
                w.m.body_mass[1]*=ratio
                w.m.body_inertia[1]*=ratio
            return reset(case)
        w.reset=preload
    def run(self,seed,task,kind,stress="base",actor="code",knobs=None,trace=False):
        if trace:raise ValueError("panel stores hashes")
        self.loaded=stress in ("mass","all")
        side={"left":1,"right":2,"all":1+((seed//4)%2)}.get(stress,0)
        self.sim.lib.weak(side)
        tag={"left":"base","right":"base","mass":"base","all":"combo"}.get(stress,stress)
        rev=hasattr(self,"rev") and actor=="adaptive"
        if rev:actor=self.rev
        row=super().run(seed,task,kind,tag,actor,knobs)
        row.update(stress=stress,weak=side,total_mass=float(self.sim.m.body_mass.sum()))
        if rev:row["reverse_sha256"]=self.rev_hash
        return row

def init(model,conf,save):
    if model or save:raise ValueError("paired C panel only")
    # Each spawned worker owns one lab and one module namespace.
    bench.commands=joystick
    bench.source=source
    run.variants=conf
    run.folder=None
    run.bench=Panel(next((n[4:] for n in conf if n.startswith("rev_")),None))
    if any(n.startswith('f') for n in conf):
        from .teacher import install
        install(run.bench)

def suite(panel):
    def group(start,n,tasks,kinds="wood",stress="base"):
        return itertools.product(range(start,start+n),tasks.split(),kinds.split(),stress.split())
    if panel=="stresses":
        yield from group(9701000,12,"short14 short30 turnL turnR","wood mat enter exit",
                         "base bus zero combo left right mass all")
        yield from group(9701100,12,"short14 short30 turnL turnR","wood slick mat shear firm deep")
    elif panel in ("forward","reverse"):
        start=9702000 if panel=="forward" else 9703000
        yield from group(start,16,"short14 short20 short30 stickL stickR","wood","base combo all")
        yield from group(start,12,"long16 long20")
        yield from group(start,4,"stand cycle")
        yield from group(start+20,8,"stickL stickR","wood mat enter exit","base all")
        if panel=="forward":
            yield from group(start+40,4,"long16 long20","wood mat enter exit")
    else:raise ValueError(panel)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("batch")
    p.add_argument("panel",choices=["forward","stresses","reverse"])
    p.add_argument("--reverse")
    p.add_argument("--feedback",action="store_true")
    p.add_argument("--bounded",action="store_true")
    p.add_argument("--workers",type=int,default=6)
    a=p.parse_args()
    assert bool(a.reverse)==(a.panel=="reverse")
    if a.bounded:
        assert not a.reverse and not a.feedback
        variants=json.loads((HERE/"t03.json").read_text())
    elif a.feedback:
        assert not a.reverse
        variants=json.loads((HERE/"t02.json").read_text())
    elif a.reverse:
        from reverse.lab import KNOBS
        variants={"code":None,"rev_"+a.reverse:KNOBS[a.reverse]}
    else:
        variants=json.loads((HERE/"candidate.json").read_text())
    run.init=init
    cases=suite(a.panel)
    if a.feedback:cases=((s+10000,t,k,f) for s,t,k,f in cases)
    if a.bounded:cases=((s+20000,t,k,f) for s,t,k,f in cases)
    run.batch(a.batch,cases,variants,a.workers)

