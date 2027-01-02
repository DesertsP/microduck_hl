"""Paired full-contact hand-controller trials. No robot or network I/O."""
import ctypes as ct
import gzip
import json
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from microduck.compat import bind_legacy_lab_paths
from microduck.paths import FUSION_MANUAL_ROOT, FUSION_FROZEN_ROOT, REPO_ROOT, q12_walk_source

bind_legacy_lab_paths()

from research.impulse import world as w
from research.experiment01 import skill_models as sm
from sim.frozen_env import callback, PROFILES
from sim import native
import numpy as np

bind_legacy_lab_paths()

D = FUSION_MANUAL_ROOT
ROOT = REPO_ROOT
F = FUSION_FROZEN_ROOT
Q = q12_walk_source()
ACTORS = ["execution", "q12", "frozen", "manual"]
P = ct.c_void_p
sha = w.sha


def load():
    global lab, mod, frozen, seat, q12, nnseat
    lock = json.loads((F/"lock.json").read_bytes())
    walk, sit = [gzip.decompress((F/(n+".c.gz")).read_bytes()) for n in ("walk","sit")]
    if [sha(walk),sha(sit)] != lock["sources"]:
        raise ValueError("unverified frozen source")
    if sha(Q.read_bytes()) != "23a8f4b16298b00ddeb87424b20d08119972c7d048b4a936a4085309e9491f1c":
        raise ValueError("Q12 mismatch")
    if sha((sm.folder("sitstand")/"policy.onnx").read_bytes()) != lock["sit_teacher"]:
        raise ValueError("seat reference mismatch")
    if sha((w.BASE/"lock.json").read_bytes())!="1c11ed161b8a790d2e77e1bce9de517d98cab14ec8edbf49652fafca37a0d087":
        raise ValueError("G37 gain lock mismatch")
    lab = w.Lab(True,walk=False,source=walk.decode())
    frozen = lab.dll
    mod = ct.CDLL(str(native.compile_text("manual",walk.decode()+"\n"+
        (D/"manual.c").read_text()+"\n"+(D/"bench.c").read_text())))
    mod.tune.argtypes=[P]
    mod.tune.restype=None
    mod.tune(lab.gains.ctypes.data)
    seat = ct.CDLL(str(native.compile_text("manual_seat",sit.decode())))
    q12 = ct.CDLL(str(native.compile_text("manual_q12",Q.read_text())))
    nnseat = callback(sm.model("sitstand"))
    for lib in [mod,frozen,seat,q12]:
        lib.duck_check.argtypes=[P,ct.c_int]
        if lib.duck_check(lab.rt.params.ctypes.data, lab.rt.params.size)!=1:
            raise ValueError("constants rejected")
    mod.setup.argtypes=[ct.c_int]+[P]*7
    mod.setup.restype=None
    mod.gate_only.argtypes=[P,P,ct.c_int]
    lab.policies.update(dict.fromkeys(ACTORS,mod.trial))


def stream(name,hz,seed):
    n = {"cycles":1100,"rise":700,"seat":700,"denied":500,"revoke":500}.get(name,350)
    v = np.zeros((n,3))
    v[50:250,0]=.20
    if name=="cycles":
        v[:]=0
        for i in range(100):v[50+10*i:55+10*i,0]=.2
    if name=="reverse":v[150:250,0]=-.16
    if name=="turn":v[50:250]=(.13,-.04,1.3)
    if name=="stop":v[120:165]=0
    if name=="loss":v[120:175]=0
    if name=="owner":v[120:155]=0
    if name=="rise":
        v[50:440,0]=.2
        v[490:640,0]=.2
    if name=="seat":
        v[:]=0
        v[510:640,0]=.2
    e=np.zeros((n,12))
    e[:,2:4]=1
    e[:,9]=31
    if name=="rise":e[190:,9]=127
    if name=="revoke":e[190:215,9]=127
    if name=="seat":
        e[100,10]=1
        e[100:451,11]=1
        e[100:451,9]=95
    if name=="stop":e[120:125,4]=1
    if name=="owner":e[120:,2]=2
    if name=="loss":e[125:155,3]=0
    rng=np.random.default_rng(seed)
    pending={}
    for seq,ms in enumerate(range(20,n*20+1,1000//hz),1):
        t=(ms-1)//20
        if name=="loss" and 120<=t<155:continue
        delay=int(rng.choice([0,0,0,1,2,3])) if name=="jitter" and t>5 else 0
        if name=="jitter" and t%17==0 and t>5:continue
        pending.setdefault(t+delay,[]).append((ms,seq,v[t]))
    sample=(0,0,np.zeros(3))
    for t in range(n):
        if t in pending:
            sample=max(pending[t],key=lambda x:x[1])
        e[t,:2]=sample[:2]
        e[t,6:9]=sample[2]
    return e,v


def score(name,y,z,log,v):
    flags=y[:,15].astype(int)
    tilt,yaw=w.angles(y)
    low=(z[:,:,9]<.07).any(1)
    tipped=(z[:,:,10]<2**-.5).any(1)
    raw=low|tipped|((flags&2)!=0)
    fall=raw.copy()
    if name=="seat":
        # Intentional low seat only. Never mask tilt or a missing slot.
        exempt=(log[:,6]>0)&(np.arange(len(y))>=150)
        fall[exempt]=tipped[exempt]|(tilt[exempt]>45)
    moving=np.linalg.norm(v,axis=1)>.001
    req=np.linalg.norm(log[:,:3],axis=1)>.001
    valid=(tilt<=18)&~fall
    xy=y[:,0]+1j*y[:,1]
    disp=np.diff(xy)*np.exp(-1j*yaw[:-1])
    cmd=v[:-1,0]+1j*v[:-1,1]
    delta=np.diff(yaw)*np.sign(v[:-1,2]) if name=="turn" else (
        (disp*cmd.conj()).real/np.maximum(1e-8,abs(cmd)))
    demand=abs(v[:-1,2]) if name=="turn" else abs(cmd)
    def gain(start,end):
        good=valid[1:]&valid[:-1]
        return round(float(np.sum((delta*good)[start:end])/
                           max(1e-8,.02*sum(demand[start:end]))),4)
    gains=[gain(0,len(y))]
    if name=="reverse":gains=[gain(50,150),gain(150,250)]
    if name=="rise":gains=[gain(490,640)]
    if name in ("stop","owner","loss"):gains=[gain(50,120),gain(175,250)]
    refuse=log[:,3]!=0
    fault=log[:,3]==2
    stopped=abs(xy[-1]-xy[-41])<.025 and abs(yaw[-1]-yaw[-41])<.15
    handoff=name!="seat" or (sum(log[:,6])==350 and not refuse[100:451].any()
                               and low[150:450].any() and valid[480:500].all())
    passed=not (fall.any() or refuse.any() or (flags&12).any()) and handoff and stopped and min(gains)>=.4
    def first(mask):return int(np.argmax(mask)) if mask.any() else -1
    recovered=first(log[:,8]>0)
    service=bool(fall.any() and valid[-25:].all() and min(gains)>=.4 and stopped and
                 not fault.any() and not refuse[490:].any()) if name=="rise" else None
    return dict(fall=first(fall),raw=first(raw),fault=first(fault),wait=int(sum(log[:,3]==1)),
                service=service, max_tilt=round(float(tilt.max()),3),
                reason=int(log[-1,5]),clip=int(sum(flags&1)),hard=first((flags&12)!=0),
                refused=int(sum(refuse)),gains=gains,stop=bool(stopped),pass_case=bool(passed),
                missed=int(sum(moving&~req)),extra=int(sum(~moving&req)),handoff=bool(handoff),
                recovered=recovered,relapse=bool(recovered>=0 and fall[recovered:].any()),
                rise_started=first((log[:,4]==2)|(log[:,4]==5)),
                after_revoke=int(sum(log[215:,3]==0)) if name=="revoke" else None,
                after_loss=int(sum(req[124:175])) if name=="loss" else None,
                held_after=int(sum(req[recovered:440])) if recovered>=0 and name=="rise" else None,
                end_up=bool(valid[-25:].all()),trajectory=sha(y.tobytes()),control=sha(log.tobytes()))


def run(job):
    name,hz,seed,floor,impulse,direction=job
    e,v=stream(name,hz,seed)
    case=(seed,"walk",floor,120,direction,"hit",impulse)
    rows={}
    for i,actor in enumerate(ACTORS):
        log=np.zeros((len(e),10))
        mod.setup(i,e.ctypes.data,log.ctypes.data,
                  lab.rt.policies["execution"] if i==0 else q12.duck_step,
                  nnseat,q12.duck_action if i==1 else seat.duck_action,
                  seat.brake_transfer,frozen.task_r)
        def inject(x,*args):x[:,:3]=0
        y,z,_,_,x,*_=lab.simulate(case,actor,length=len(e),extra=inject)
        rows[actor]=score(name,y,z,log,v)
    return dict(job=job,inputs=sha(e.tobytes()+x.tobytes()+v.tobytes()),rows=rows)


def jobs():
    for i in range(64):
        seed=124750000+i
        floor=["wood","mat"][i//4%2]
        for hz in (10,20,25,50,100):yield "steady",hz,seed,floor,0,0
        for n in ("jitter","reverse","turn","stop","loss","owner","cycles","seat"):
            yield n,50,seed,floor,0,0
        for name in ("denied","revoke"):
            yield name,50,seed,floor,.80,(i+i//8)%8
        for strength in (.24,.80):
            for hz in (25,50):
                yield ("push" if strength<.5 else "rise"),hz,seed,floor,strength,(i+i//8)%8


def identity():
    import mujoco, onnxruntime
    files = [D/"run.py", D/"manual.c", D/"bench.c", F/"lock.json", w.BASE/"lock.json",
             ROOT/"impulse/world.py", ROOT/"sim/frozen_env.py", ROOT/"sim/physics.json",
             native.PKG/"constants.bin", ROOT/"terrain/contact.py"]
    return dict(controller_ms=20, physics_ms=5, lease_ms=100, actors=ACTORS,
                profiles={a:PROFILES[w.reference.profile(a)]._asdict() for a in ACTORS},
                files={str(f.relative_to(ROOT).as_posix()):sha(f.read_bytes()) for f in files},
                engine=sha(w.engine().encode()), q12=sha(Q.read_bytes()),
                walk=sha(w.MODEL.read_bytes()),sit=sha((sm.folder("sitstand")/"policy.onnx").read_bytes()),
                contracts={n:sha((sm.folder(n)/"deployment-contract.json").read_bytes())
                           for n in ("walk","sitstand")},
                mujoco=mujoco.__version__,onnxruntime=onnxruntime.__version__,numpy=np.__version__,
                jobs_hash=sha(json.dumps(list(jobs())).encode()))


if __name__=="__main__":
    load()
    spec=identity()
    (D/"manifest.json").write_text(json.dumps(spec,indent=2)+"\n")
    with ProcessPoolExecutor(6,initializer=load) as pool:
        rows=list(pool.map(run,jobs(),chunksize=3))
    if identity()!=spec:
        raise RuntimeError("sources changed during evaluation")
    (D/"results.json").write_text(json.dumps(rows,indent=1)+"\n")
    print(len(rows),"paired jobs")
