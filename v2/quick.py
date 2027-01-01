"""Development-only forecast screen. Uses the original q09 calls from v2.bank.
Unlike the final comparison, this can bypass all trajectories with no activation.
Verify the first changed call on every actual rollout, including with lost frames.
"""
from . import bank,elastic,trial as t,check
from .trial import *
from collections import defaultdict
from terrain import gate

FAST="""
API void signals(const float*x,int n,double*r){
    double a[592]={0},o[61],u[14];
    for(int i=0;i<n;i++,x+=75,r+=6){
        for(int j=0;j<61;j++)o[j]=x[j];
        for(int j=0;j<14;j++)u[j]=x[61+j];
        read_signature(a,o);
        r[0]=prediction(a,o,u);
        for(int j=0;j<3;j++)r[1+j]=a[29+j];
        r[4]=a[39]; r[5]=a[61];
    }
}
API int intercept(const float*x,int n,const double*r){
    double a[296]={0},o[61];
    for(int i=0;i<n;i++,x+=75,r+=6){
        for(int j=0;j<61;j++)o[j]=x[j];
        for(int j=0;j<3;j++)a[29+j]=r[1+j];
        a[39]=r[4]; a[61]=r[5];
        if(update(a,o,r[0]))return i;
    }
    return -1;
}
"""

def init(src,params,banks,ext,cache,signature):
    global dll,raw,variants,values,existing
    dll=ct.CDLL(str(compile_text("qscan",src+FAST)))
    for func in (dll.signals,dll.intercept):
        func.argtypes=[ct.c_void_p,ct.c_int,ct.c_void_p]
    dll.signals.restype=None
    dll.tune.argtypes=[ct.c_void_p]
    dll.tune.restype=None
    variants={k:np.array(v,dtype='d') for k,v in params.items()}
    t.initialize(src,params,None,ext)
    raw=[np.memmap(OUT/b/"obs.bin",dtype="<f4",mode="r").reshape(-1,75) for b in banks]
    values=[np.memmap(f,dtype="<d",mode="r" if ready else "r+").reshape(-1,6) for f,ready in cache]
    existing=[ready for f,ready in cache]

def simulate(item):
    bank,key,i,n,declined,digest=item
    z=raw[bank][i:i+n]
    if len(z)!=n or sha(z.tobytes())!=digest:raise ValueError(("history",key))
    p=values[bank][i:i+n]
    if not existing[bank]:dll.signals(z.ctypes.data,n,p.ctypes.data)
    results=[]
    tick={}
    for actor,k in variants.items():
        # Only these knobs affect first activation, including future stop probes.
        w=tuple(k[j] for j in (0,1,3,5,9,10,11))
        if w not in tick:
            dll.tune(k.ctypes.data)
            tick[w]=dll.intercept(z.ctypes.data,n,p.ctypes.data)
        j=tick[w]
        if j<0 and not declined:continue
        t.material=key[2]
        r=t.sim.run(*key,actor='adaptive',knobs=k)
        if r['first_trigger']!=j and not r['refused']:
            raise ValueError(('first intervention',r['first_trigger'],j,key))
        r.update(actor=actor,replay_at=j,calls=n,voltage=float(t.sim.sim.c.voltage),
                 vel_lag=int(t.sim.sim.c.vel_lag),drop_coeff=float(t.sim.sim.c.drop),
                 support_at=float(p[j,4]) if j>=0 else None)
        results.append(r)
    return results

def cache_file(src,b):
    ref=sha((src[:src.index('static int eligible')]+FAST).encode()+(OUT/b/'complete.json').read_bytes())
    return OUT/('q-'+b+'-'+ref[:16]+'.bin')

def run(batch,src,params,banks,workers):
    jobs=[]
    base={}
    digests={}
    metadata=[]
    cache=[]
    ext=None
    path=OUT/batch
    path.mkdir(exist_ok=False)
    start=time.time()
    for j,b in enumerate(banks):
        d,g,e=check.read(OUT/b)
        if ext is not None and ext!=d['extended']:raise ValueError('different engines')
        ext=d['extended']
        digests[b]=e["sha256"]
        for key,group in g.items():
            if key in base or not 9640000<=key[0]<9670000:raise ValueError("development only")
            r=base[key]=group["code"]
            jobs.append((j,key,r["offset"],r["calls"],r["refused"],r["obs_sha"]))
        f=cache_file(src,b)
        ready=f.is_file()
        temp=f.with_suffix("."+str(os.getpid())+".tmp")
        if ready and f.stat().st_size!=48*e['calls']:raise ValueError("partial")
        if not ready:
            with temp.open('xb') as out:out.truncate(48*e["calls"])
        cache.append((f if ready else temp,ready))
        metadata.append((temp,f))
    if not all(len(v)==12 and np.isfinite(v).all() for v in params.values()):raise ValueError('knobs')
    compile_text("qscan",src+FAST)
    (path/'source.c').write_bytes(src.encode())
    d=dict(batch=batch,start=start,stage="development_replay",banks=digests,
           driver=sha(Path(__file__).read_bytes()),controller=sha(src.encode()),
           version=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
           cases=len(base),workers=workers,variants=params,extended=ext,engine='v2.quick')
    put(path/"design.json",d)
    report={tag:defaultdict(Counter) for tag in params}
    n=0
    np.random.default_rng(69131).shuffle(jobs)
    with (path/"stats.jsonl").open("xb") as f,mp.get_context("spawn").Pool(
        workers,init,(src,params,banks,ext,cache,None)) as pool:
        for i,group in enumerate(pool.imap(simulate,jobs,chunksize=1 if ext else 6)):
            for row in group:
                k=tuple(row[j] for j in check.KEY)
                m=check.pair(base[k],row)
                for label in ("all",k[2],k[1]):
                    report[row["actor"]][label].update(m)
                f.write(encode(row)+b"\n")
                n+=1
            if i%64==0:f.flush()
    for temp,dest in metadata:
        if temp.is_file() and not dest.exists():temp.rename(dest)
    end=dict(n=n,changes=report,elapsed_s=time.time()-start,sha256=sha((path/"stats.jsonl").read_bytes()),
             design_sha256=sha((path/"design.json").read_bytes()))
    put(path/"complete.json",end)
    for tag,c in report.items():
        print(tag,len(base),*[c["all"][j] for j in ("n","rescued","new_fall","new_hard","protected","gained","lost")],
              c["mat"]["rescued"],flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument("batch")
    p.add_argument("--banks",nargs='+',required=True)
    p.add_argument("--variants",type=Path)
    p.add_argument("--workers",type=int,default=6)
    a=p.parse_args()
    run(a.batch,elastic.source(),json.loads(a.variants.read_bytes()) if a.variants else elastic.grid(),a.banks,a.workers)
