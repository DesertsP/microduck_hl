"""Offline H01, at most two workers. Never overwrite a batch."""
from .lab import Lab,HERE,np,hashlib
import json,gzip,time,subprocess,sys
from pathlib import Path
import multiprocessing as mp
def init():
    global b
    b=Lab()
def rollout(job):
    (seed,kind),(name,g)=job
    return dict(b.run(seed,kind,g),actor=name)
def run(tag,cases,variants):
    dest=HERE/"evidence"/tag
    dest.mkdir(parents=True,exist_ok=False)
    design=dict(unix=time.time(),cases=cases,variants=variants,commit=subprocess.check_output(
        ["git","rev-parse","HEAD"],text=True).strip(),sources={p.name:hashlib.sha256(p.read_bytes()).hexdigest()
        for p in HERE.iterdir() if p.suffix in (".py",".c")})
    (dest/"design.json").write_text(json.dumps(design,indent=1)+"\n")
    seq=[(c,v) for c in cases for v in variants.items()]
    with mp.get_context("spawn").Pool(2,init) as pool:
        with gzip.open(dest/"stats.jsonl.gz","xt",encoding="ascii") as f:
            for r in pool.imap(rollout,seq,chunksize=4):
                f.write(json.dumps(r,allow_nan=False)+"\n")
    end=dict(n=len(seq),elapsed=time.time()-design["unix"],
        sha256=hashlib.sha256((dest/"stats.jsonl.gz").read_bytes()).hexdigest())
    (dest/"complete.json").write_text(json.dumps(end,indent=1)+"\n")
    report(tag)
def read(tag):
    d=HERE/"evidence"/tag
    info=json.loads((d/"complete.json").read_text())
    assert info["sha256"]==hashlib.sha256((d/"stats.jsonl.gz").read_bytes()).hexdigest()
    plan=json.loads((d/"design.json").read_text())
    data=[json.loads(l) for l in gzip.open(d/"stats.jsonl.gz","rt")]
    assert len(data)==info["n"]
    assert [(r["seed"],r["kind"],r["actor"]) for r in data]==[(i,k,a) for i,k in plan["cases"] for a in plan["variants"]]
    return data,plan["variants"]
def report(tag):
    data,v=read(tag)
    for a in v:
        rows=[r for r in data if r["actor"]==a]
        print(a,len(rows),*(sum(r[k] for r in rows) for k in ('fall','ok','valid')),
              *(round(np.mean([r[k] for r in rows]),2) for k in ("credit","com","gap","force","effort")),
              sum(r['credit']>=15 for r in rows))
def cases(start,n,kinds):
    return [(9950000+start+i,k) for i in range(n) for k in kinds.split()]
def screening():
    v=dict(q09=None)
    for i in range(12):
        for sign in [-1,1]:
            z=np.zeros(12);z[i]=sign*.075
            v[f"{i}_{sign}"]=z.tolist()
    return v
def second():
    v=dict(q09=None)
    rng=np.random.default_rng(619)
    for i in range(38):
        a=np.array([0,0,0,0,.03,0,0,-.042,.015,-.03,.015,-.02,0.,0.])
        a+=rng.uniform(-1,1,len(a))*[.055,.02,.018,.065,.07,.022,.1,.09,.08,.09,.075,.05,0,0]
        a[12:]=rng.choice([0.,.1,.22,.36]),rng.choice([0.,.05,.14])
        v[f"b{i}"]=np.round(a,4).tolist()
    return v
def refine():
    v=dict(q09=None)
    k=0
    for pre in [0.,.12,.24]:
        for after in [.06,.16,.26]:
            for combo in [False,True]:
                a=np.zeros(14)
                if combo:a[[4,7,9]]=[.045,-.055,-.035]
                a[-2:]=pre,after
                v[f'c{k}']=a.tolist()
                k+=1
    for key in ["b34","b13","b11"]:
        a=np.array(second()[key])
        a[:3]=0
        a[3:12]*=.5
        v[key+"h"]=a.tolist()
    return v
def cautious():
    # Concentrate on landing. Do not change existing pre-compression.
    v=dict(q09=None)
    for i in range(24):
        r=np.random.default_rng([911,i])
        a=np.zeros(14)
        a[4]=r.choice([.03,.06,.09])
        a[7]=r.choice([-.075,-.035,0])
        a[9:12]=r.uniform(-1.,1.,3)*[.06,.04,.03]
        a[13]=r.choice([0,.04,.08])
        v[f'd{i}']=np.round(a,4).tolist()
    return v
if __name__=="__main__":
    name=sys.argv[1]
    if name=="screen":run(name,cases(0,16,"wood")+cases(0,4,"mat"),screening())
    elif name=="joint":run(name,cases(0,16,"wood")+cases(0,4,"mat"),second())
    elif name=="refine":run(name,cases(100,24,"wood")+cases(100,8,"mat"),refine())
    elif name=="landing":run(name,cases(100,24,"wood")+cases(100,8,"mat"),cautious())
    elif name=="hold":run(name,cases(1000,48,"wood mat late weak sag zero"),{"q09":None,"d12":cautious()["d12"]})
    else:report(name)

