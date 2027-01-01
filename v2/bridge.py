"""F01. Evaluate only the first interventions in development sweeps.
Full all-case closed-loop checks are run independently using v2.trial.
"""
from .trial import *
from .scan import data
from .check import pair
from collections import defaultdict

def old(name):
    return subprocess.check_output(["git","show","3b564b5:v2/b/"+name]).decode()

def source():
    b=old("balance.c")
    return "\n".join((BASE,old("support.h"),old("gain.h"),
                       b[b.index("static void stance_b"):b.index("API int adaptive")],
                       (ROOT/"v2/forecast.c").read_text("utf8"),
                       (ROOT/"v2/f1.h").read_text("utf8"),
                       (ROOT/"v2/bridge.c").read_text("utf8")))

PROBE="""
API void score_all(const float*x,int n,double*p){
    double a[296]={0},v[66];
    for(int i=0;i<n;i++){
        for(int j=0;j<66;j++)v[j]=x[66*i+j];
        p[i*4]=prediction(a,v,v+51);
        for(int j=0;j<3;j++)p[i*4+1+j]=a[29+j];
    }
}
API int first_write(const float*x,int n,const double*p){
    double a[296]={0},v[51];
    for(int i=0;i<n;i++){
        for(int j=0;j<51;j++)v[j]=x[66*i+j];
        for(int j=0;j<3;j++)a[29+j]=p[4*i+j+1];
        if(update(a,v,p[4*i]))return i;
    }
    return -1;
}
"""
def screen(src,variants,rs,x,dir):
    lib=ct.CDLL(str(compile_text("xprobe",src+PROBE)))
    lib.score_all.argtypes=lib.first_write.argtypes=[ct.c_void_p,ct.c_int,ct.c_void_p]
    lib.score_all.restype=None
    lib.tune.argtypes=[ct.c_void_p]
    lib.tune.restype=None
    hits=[]
    store=OUT/("timing-"+sha((src[:src.index("static int eligible")]+PROBE+str(len(x))).encode())[:16]+".bin")
    # An interrupted cache is never installed.
    ready=store.is_file() and store.stat().st_size==32*len(x)
    tmp=store.with_suffix("."+str(os.getpid())+".tmp")
    scores=np.memmap(store if ready else tmp,mode="r" if ready else "w+",dtype="d",shape=(len(x),4))
    if not ready:
        for r in rs:
            i=r["offset"]
            lib.score_all(x[i:].ctypes.data,r["ticks"],scores[i:].ctypes.data)
        scores.flush()
        del scores
        if not store.exists():
            tmp.rename(store)
        scores=np.memmap(store,mode="r",dtype="d",shape=(len(x),4))
    coords=[(x[r["offset"]:].ctypes.data,r["ticks"],scores[r["offset"]:].ctypes.data) for r in rs]
    cache={}
    for name,k in variants.items():
        # Additional gate coefficients may change the first intervention.
        key=tuple(k[i] for i in (0,1,3,5,9,10,11))
        if key not in cache:
            gains=np.array(k,dtype="d")
            lib.tune(gains.ctypes.data)
            cache[key]=[(i,t) for i,z in enumerate(coords) if (t:=lib.first_write(*z))>=0]
        hits.extend((i,name,t) for i,t in cache[key])
    return hits

def start(src,variants):
    global agent,cfg
    cfg=variants
    agent=bench.Bench(adaptive=False)
    install(agent,src)

def step(item):
    key,name,t=item
    r=agent.run(*key,actor="adaptive",knobs=cfg[name])
    if r["first_trigger"]!=t and not (r["refused"] and r["ticks"]==t+1):
        raise ValueError((key,t,r["first_trigger"]))
    r["actor"]=name
    return r

def summarize(infile,rows):
    info=defaultdict(lambda:defaultdict(Counter))
    for b in infile:
        r=json.loads(b)
        a=rows[tuple(r[k] for k in gate.KEY)]
        for group in ("all",a["kind"],a["task"]):
            info[r["actor"]][group].update(pair(a,r))
    return info

def show(info):
    for name,m in info.items():
        fields="n rescued full_rescue new_fall new_hard protected gained lost".split()
        print(name,*[m["all"][j] for j in fields],"|",*[m["mat"][j] for j in fields],flush=True)

def run(name,cfg,src,workers=5,subset="train",args=None):
    rs,x=data()
    t0=time.time()
    root=OUT/name
    root.mkdir(exist_ok=False)
    hits=screen(src,cfg,rs,x,root)
    def accept(r):
        return {"train":r["batch"]=="v2train","check":r["seed"]>=9640192,
                "wide":r["batch"]=="v2wide","all":True}[subset]
    def key(r):
        return tuple(r[k] for k in gate.KEY)
    jobs=[(key(rs[i]),n,t) for i,n,t in hits if accept(rs[i])]
    base={key(r):r for r in rs if accept(r)}
    jseed=np.random.default_rng(918109)
    jseed.shuffle(jobs)
    if len(set(jobs))!=len(jobs):
        raise ValueError("duplicate")
    design=dict(batch=name,stage="dev_interventions",version=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
                start=t0,controller=sha(src.encode()),probe=sha(PROBE.encode()),driver=sha(Path(__file__).read_bytes()),
                variants=cfg,subset=subset,workers=workers,cases=len(base),jobs=jobs,args=args,
                baseline=sha((OUT/"scan/design.json").read_bytes()))
    if not jobs:
        raise ValueError("no hits")
    put(root/"design.json",design)
    (root/"source.c").write_bytes(src.encode())
    print("screen",name,len(jobs),len(base),round(time.time()-t0,2),flush=True)
    with (root/"stats.jsonl").open("xb") as f,mp.get_context("spawn").Pool(workers,start,(src,cfg)) as pool:
        for j,r in enumerate(pool.imap(step,jobs,chunksize=2)):
            f.write(encode(r)+b"\n")
            if j%32==0:f.flush()
    with (root/"stats.jsonl").open("rb") as f:
        info=summarize(f,base)
    put(root/"complete.json",dict(sha256=sha((root/"stats.jsonl").read_bytes()),changes=info,n=len(jobs),
                                  elapsed_s=time.time()-t0,design_sha256=sha((root/"design.json").read_bytes())))
    show(info)

def sweep():
    return {f"f{i}{j}":[th,.03,slow,0.,1.,.65,30,10,.45,1.,0.,0.]
            for i,th in enumerate((.098,.118,.138,.16)) for j,slow in enumerate((0.,.36))}

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("batch")
    p.add_argument("--workers",type=int,default=5)
    p.add_argument("--subset",default="train")
    p.add_argument("--variants",type=Path)
    a=p.parse_args()
    cfg=json.loads(a.variants.read_bytes()) if a.variants else sweep()
    run(a.batch,cfg,source(),a.workers,a.subset,sys.argv[1:])
