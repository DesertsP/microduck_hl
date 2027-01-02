from pathlib import Path
import json,hashlib,gzip,time,sys,subprocess
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
from v2.regress import harness as h
from sim import native
from rise import lab
import numpy as np
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
FIT=dict(kp=.925,fr=.8,res=.95,hf=.8,ha=.8,sole=1.25,lag=3)
A={"stock":[0]*6,"shift":[.15,-.07,-.05,.04,.06,24],
    "late":[.15,-.07,-.05,.04,.06,52],"brake":[.12,-.06,-.04,.055,.12,50],
    "ankle":[.0,.0,.09,.04,.08,44],"ankleN":[.0,.0,-.09,.04,.08,44],
    "hip":[.20,0.,0.,.045,.08,44],"early":[.18,-.09,-.06,.035,.08,20]}
# The first gain is a coefficient, not an enable flag.
def bridge(code):
    text=h.bridge_source()
    if "NPHASE" in code:
        text=text.replace("if(!status && t>=100)status=assist","if(!status && t>=0 && s[901]>0)status=assist")
    start=text.index("static int assist(")
    return text[:start]+code+"\n"+text[text.index("API int replay(",start):]
def setup(code,parent="original"):
    base=ROOT/'v2/g37'/parent
    src=(base/'merged.c').read_text()
    sha,k=json.loads((base/'lock.json').read_bytes())['sources']['merged']
    assert hashlib.sha256(src.encode()).hexdigest()==sha
    wrap=bridge(code)
    with patch.object(h,"bridge_source",lambda:wrap):
        obj=h.Harness(src,k)
    return obj

def apply(b,c,alpha):
    if alpha in ("q12","near","grid"):
        c.kp*=.925
        c.fr[5:9]=np.array(c.fr[5:9])*.8
        b.m.dof_armature[6::2]*=.9
        b.m.dof_armature[16:24:2]*=.8
        c.p[12]*=.9 if alpha=="q12" else 1.2
        c.lag=2 if alpha=="near" else 3
        if alpha!="q12":c.imu_lag=1
        return
    def mul(name):return 1+alpha*(FIT[name]-1)
    c.kp*=mul("kp")
    f=np.array(c.fr)*mul('fr')
    f[5:9]*=mul('hf')
    c.fr[:]=f
    b.m.dof_armature[16:24:2]*=mul("ha")
    c.p[12]*=mul('res')
    b.m.geom_solref[list(b.w.feet),0]*=mul('sole')
    c.compliance[:]=np.array(c.compliance)*mul('sole')
    c.lag=max(1,c.lag-round(alpha))
def init(code,cfg,parent="original"):
    global bench,params,settings
    bench=setup(code,parent)
    params=cfg
    settings={"full":"NPHASE" in code}
    b=bench.seat.sim
    reset=b.reset
    def calibrated(*a,**kw):
        c=reset(*a,**kw)
        apply(b,c,settings["alpha"])
        if settings["low"]:c.voltage=7.05
        return c
    b.reset=calibrated

def work(key):
    seed,wait,prior,stress,kind,alpha,low=key
    settings.update(alpha=alpha,low=low)
    results={}
    for name,k in params.items():
        if alpha in ("near","grid"):
            lab_contact=lab.contact
            original_profile=lab_contact.profile
            def prof(*args):
                bench.seat.sim.m.geom_friction[bench.seat.sim.m.geom_contype==4,0]=.7 if alpha=="near" else .5
                return original_profile(*args)
        else:
            lab_contact=lab.contact
            prof=lab_contact.profile
        with patch.object(lab,"BASE",k),patch.object(lab_contact,"profile",prof):
            a,y=bench.run(("rise",seed,wait,prior,stress,kind),"candidate")
        b=bench.seat.sim
        j=150+wait+230*prior
        q=y[j+60,3:7]
        # Positive pitch forward. Only the evaluator reads these quantities.
        a["prepare_hash"]=hashlib.sha256(y[:50+230*prior]).hexdigest()
        a.update(on=int(b.state[985])-1,active=int(b.state[984]),pitch1200=float(np.degrees(np.arctan2(
              2*(q[0]*q[2]-q[1]*q[3]),1-2*(q[1]**2+q[2]**2)))),
              com1200=1000*float(y[j+60,95]-y[j-1,95]),load1200=y[j+60,7:9].tolist())
        if name!="stock":
            if not settings.get("full") or not k[0]:
                assert a["start_hash"]==results["stock"]["start_hash"]
            assert a["prepare_hash"]==results["stock"]["prepare_hash"]
            if not a["active"]:assert a["trajectory"]==results["stock"]["trajectory"]
        results[name]=a
    return key,results

def design(start,n):
    for i in range(n):
        for a in (0,1):
            for w,prior,stress,kind,low in [(16,False,"base","wood",False),(16,True,"base","wood",False),
                 (16,True,"combo","wood",True),(109,True,"combo","wood",False),(16,False,"base","mat",False),
                 (77,False,"weak","wood",False),(16,True,"zero","mat",False)]:
                yield (start+i,w,prior,stress,kind,a,low)
        yield (start+i,40,True,"drop","wood",.35,True)
        yield (start+i,150,False,"zero","wood",1.2,False)

def launch(label,keys,cfg,code,workers=10,parent="original"):
    folder=HERE/label
    folder.mkdir(exist_ok=False)
    keys=list(keys)
    assert len(keys)==len(set(keys))
    (folder/"assist.c").write_text(code,encoding="utf8",newline="\n")
    d=dict(walk_parent=parent,start=time.time(),keys=keys,params=cfg,fit=FIT,driver=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        parent=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),bridge=hashlib.sha256(bridge(code).encode()).hexdigest())
    (folder/"plan.json").write_bytes(json.dumps(d).encode())
    setup(code,parent)
    hsh=hashlib.sha256()
    with ProcessPoolExecutor(workers,initializer=init,initargs=(code,cfg,parent)) as pool,gzip.open(folder/"stats.gz","xb",compresslevel=4) as f:
        for i,r in enumerate(pool.map(work,keys),1):
            data=json.dumps(r,separators=(",",":")).encode()+b"\n"
            f.write(data);hsh.update(data)
            if i%128==0:print(label,i,len(keys),int(time.time()-d["start"]),flush=True)
    (folder/"done.json").write_bytes(json.dumps(dict(sha=hsh.hexdigest(),episodes=i*len(cfg))).encode())
if __name__=="__main__":
    launch("screen",design(9910000,64),A,(HERE/"balance.c").read_text())
