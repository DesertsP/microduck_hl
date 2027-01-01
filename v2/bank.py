"""Read-through causal replay on development cases only.

Run q09 physics once. Record exactly the 61 public input channels for each
actual controller call. No calls for simulated missed bus frames. A policy
can skip a repeated development rollout only if every float action was equal
and it returned no fault. A divergence is always re-simulated from the start.
Never used for the finalist's complete held-out runs.
"""
from . import trial as t
from . import check
import argparse, json, ctypes as ct, numpy as np, multiprocessing as mp
import subprocess, time
from pathlib import Path
from collections import Counter,defaultdict
from terrain import bench, panel, gate

ORIG=t.work
ORIG_METRICS=t.metrics
def capture(y,mode,segments,x,aux,events):
    r=ORIG_METRICS(y,mode,segments,x,aux,events)
    # The recorded final row of a refusal has no pose. Always re-run a refusal.
    n=len(y)
    v=np.zeros((n,75),dtype="<f4")
    v[:,:34]=y[:,16:50]
    v[1:,34:48]=y[:-1,50:64]
    v[:,48:55]=x[:n,:7]
    v[y[:,95]>=0,48:55]=0
    v[:,61:75]=y[:,50:64]
    calls=v[events[:n]==0.]
    global raw
    raw=calls.tobytes()
    r["obs_sha"]=t.sha(raw)
    r["calls"]=len(calls)
    return r

def start(extended):
    t.metrics=capture
    t.initialize(None,{"code":None},None,extended)

def item(job):
    r=ORIG(job)[0]
    return r,raw

def cache(name,which,base,size,workers,generate=t.cases):
    jobs=list(generate(which,base,size))
    if any(not 9640000<=s<9670000 for s,*_ in jobs):
        raise ValueError("development only")
    path=t.OUT/name
    path.mkdir(exist_ok=False)
    design=dict(batch=name,stage="development",start=time.time(),cases=jobs,variants={"code":None},
                version=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
                source={q.name:t.sha(q.read_bytes()) for q in [Path(__file__),Path(t.__file__)]},
                controller=None,reference=False,extended=which!="main",workers=workers,
                args=(["v2.bank",name,which,base,size,workers] if generate is t.cases
                      else ["v2.loads",name,base,size,workers]))
    if generate is not t.cases:
        design["source"]["loads.py"]=t.sha(Path(generate.__code__.co_filename).read_bytes())
    t.put(path/"design.json",design)
    count=Counter()
    offset=0
    with (path/"obs.bin").open("xb") as f,(path/"stats.jsonl").open("xb") as g:
        with mp.get_context("spawn").Pool(workers,start,(design["extended"],)) as pool:
            for j,(r,b) in enumerate(pool.imap(item,jobs,chunksize=1 if design["extended"] else 3)):
                r["offset"]=offset
                offset+=r["calls"]
                count.update({"code/n":1,"code/pass":int(r["success"]),"code/fall":int(r["fall"])})
                f.write(b)
                g.write(t.encode(r)+b"\n")
                if j%32==0:g.flush()
    t.put(path/"complete.json",dict(elapsed_s=time.time()-design["start"],totals=count,
          sha256=t.sha((path/"stats.jsonl").read_bytes()),design_sha256=t.sha((path/"design.json").read_bytes()),calls=offset))
    print(name,count,offset,flush=True)

PROBE="""
/* Pull only the same float32 channels that acted in the baseline.
   Return a divergence time or -1 if the full requested history matches. */
API int replay(const double *p,const float*x,int n){
    double h[4096]={0},o[61],u[14];
    for(int i=0;i<n;i++){
        for(int j=0;j<61;j++)o[j]=x[i*75+j];
        if(adaptive(p,h,o,u))return i;
        for(int j=0;j<14;j++)if((float)u[j]!=x[i*75+61+j])return i;
        if(h[3820]>0.)return i;
    }
    return -1;
}
"""

def inspect(src,params,banks,extended):
    global dll,p,x,variants
    dll=ct.CDLL(str(t.compile_text("v2check",src+PROBE)))
    dll.replay.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int]
    dll.replay.restype=ct.c_int
    dll.tune.argtypes=[ct.c_void_p]
    dll.tune.restype=None
    variants={k:np.array(v,dtype="d") for k,v in params.items()}
    t.initialize(src,params,None,extended)
    p=t.sim.rt.params
    x=[np.memmap(t.OUT/b/"obs.bin",dtype="<f4",mode="r").reshape(-1,75) for b in banks]

def compare(job):
    j,key,start,n,refusal,digest=job
    buf=x[j][start:start+n]
    if len(buf)!=n or t.sha(buf.tobytes())!=digest:
        raise ValueError(("history mismatch",key))
    found=[]
    for name,k in variants.items():
        dll.tune(k.ctypes.data)
        tick=dll.replay(p.ctypes.data,buf.ctypes.data,n)
        if tick<0 and not refusal:continue
        t.material=key[2]
        row=t.sim.run(*key,actor="adaptive",knobs=k)
        row["actor"]=name
        row["replay_at"]=tick
        row["calls"]=n
        found.append(row)
    return found

def evaluate(name,src,params,banks,workers):
    jobs=[]
    base={}
    design={}
    digests={}
    for i,bank in enumerate(banks):
        d,g,e=check.read(t.OUT/bank)
        if i and design["extended"]!=d["extended"]:raise ValueError("no mixing two engines")
        design=d
        digests[bank]=e["sha256"]
        for key,group in g.items():
            if key in base or not 9640000<=key[0]<9670000:raise ValueError("not development or overlapping")
            r=base[key]=group["code"]
            jobs.append((i,key,r["offset"],r["calls"],r["refused"],r["obs_sha"]))
    if not params or not jobs:raise ValueError("empty")
    if not all(len(v)==12 and np.isfinite(v).all() for v in params.values()):raise ValueError("knobs")
    t.compile_text("v2check",src+PROBE)
    folder=t.OUT/name
    folder.mkdir(exist_ok=False)
    (folder/"source.c").write_bytes(src.encode())
    d=dict(batch=name,start=time.time(),stage="development_replay",banks=digests,
           driver=t.sha(Path(__file__).read_bytes()),controller=t.sha(src.encode()),
           version=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
           cases=len(base),workers=workers,variants=params,extended=design["extended"])
    t.put(folder/"design.json",d)
    report={tag:defaultdict(Counter) for tag in params}
    n=0
    with (folder/"stats.jsonl").open("xb") as f,mp.get_context("spawn").Pool(
        workers,inspect,(src,params,banks,d["extended"])) as pool:
        for i,group in enumerate(pool.imap(compare,jobs,chunksize=1 if d["extended"] else 4)):
            for row in group:
                k=tuple(row[k] for k in check.KEY)
                m=check.pair(base[k],row)
                for label in ("all",k[2],k[1]):
                    report[row["actor"]][label].update(m)
                f.write(t.encode(row)+b"\n")
                n+=1
            if i%64==0:f.flush()
    end=dict(n=n,changes=report,elapsed_s=time.time()-d["start"],sha256=t.sha((folder/"stats.jsonl").read_bytes()),
             design_sha256=t.sha((folder/"design.json").read_bytes()))
    t.put(folder/"complete.json",end)
    for tag,c in report.items():
        print(tag,len(base),*[c["all"][j] for j in ("n","rescued","new_fall","new_hard","protected","gained","lost")],
              c["mat"]["rescued"],flush=True)

def main():
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("suite",choices=["main","stresses","forward","compare"])
    p.add_argument("--start",type=int)
    p.add_argument("--count",type=int,default=32)
    p.add_argument("--workers",type=int,default=6)
    p.add_argument("--banks",nargs="+")
    p.add_argument("--source",type=Path)
    p.add_argument("--variants",type=Path)
    a=p.parse_args()
    if a.suite=="compare":
        evaluate(a.name,a.source.read_text("utf8"),json.loads(a.variants.read_bytes()),a.banks,a.workers)
    else:
        cache(a.name,a.suite,a.start,a.count,a.workers)

if __name__=="__main__":
    main()
