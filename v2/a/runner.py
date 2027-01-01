"""Independent branch A development. Results are append-only and never held-out."""
from .develop import *
import os, ctypes as ct, multiprocessing as mp, subprocess, time, sys, shutil, gzip
from terrain.bench import Bench, compile_text, PKG, HERE
from collections import Counter,defaultdict

def init(source, save=False, kwargs=None):
    global bench, storage
    storage=save
    bench=Bench(adaptive=False)
    if source:
        dll=bench.ctrl=ct.CDLL(str(compile_text("v2a",source)))
        dll.tune.argtypes=[ct.c_void_p]
        dll.tune.restype=None
        bench.policies["adaptive"]=dll.adaptive

def run_case(item):
    name,k,c=item
    actor="code" if k is None else "adaptive"
    if storage:
        row,y,aux=bench.run(*c,actor,k,trace=True)
        np.savez_compressed(storage / ('-'.join(map(str,c))+'-'+name+'.npz'),y=y,aux=aux)
    else: row=bench.run(*c,actor,k)
    row['actor']=name
    row['new_source']=True
    return row

def sha(data):return hashlib.sha256(data).hexdigest()
def seal(path, names=("stats.jsonl","design.json")):
    return {fn:sha((path/fn).read_bytes()) for fn in names}

def run(name,variants,cases,source="",save=False,workers=None,runner=run_case,initializer=init,extra=None):
    if workers is None:workers=int(os.environ.get("V2A_WORKERS","4"))
    cases=list(cases)
    assert len(set(cases))==len(cases)>0 and 0<workers<=5
    assert all(9610000<=c[0]<9610096 or 9620000<=c[0]<9630000 for c in cases)
    where=OUT/name
    where.mkdir(parents=True,exist_ok=False)
    storage=False
    if save:
        storage=where/"traces";storage.mkdir()
    start=time.time()
    design=dict(name=name,start=start,version=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
             command=sys.argv,source=sha(source.encode()),variants=variants,cases=cases,workers=workers,extra=extra)
    # Include exact sources of this revision even if the branch changed during a batch.
    snap=where/'source';snap.mkdir()
    design['files']={}
    for p in sorted(Path(__file__).parent.iterdir()):
        if p.suffix in ('.c','.h','.py','.json'):
            shutil.copyfile(p,snap/p.name)
            design['files'][p.name]=sha((snap/p.name).read_bytes())
    if source:
        with gzip.open(where/'controller.c.gz','wt',encoding='utf8',newline='') as f:f.write(source)
    (where/"design.json").write_text(json.dumps(design,indent=1))
    count=Counter()
    with (where/'stats.jsonl').open('x') as f, mp.get_context("spawn").Pool(
            workers,initializer,(source,storage,extra)) as pool:
        seq=((n,k,c) for n,k in variants.items() for c in cases)
        for row in pool.imap(runner,seq,chunksize=3):
            n=row['actor'];count[n]+=1
            f.write(json.dumps(row,separators=(',',':'),allow_nan=False)+'\n')
            if count[n]%16==0 or count[n]==len(cases):f.flush()
            if count[n]==len(cases):print(name,n,round(time.time()-start,2),flush=True)
    end=dict(elapsed=time.time()-start,n=count,hash=seal(where))
    (where/'complete.json').write_text(json.dumps(end,indent=1))
    return end

def read(name):
    with (OUT/name/'stats.jsonl').open() as f:
        yield from (json.loads(s) for s in f if s.endswith('\n'))

def data(name):
    d=defaultdict(dict)
    for r in read(name):d[r["actor"]][key(r)]=r
    return d

def compare(a,b):
    out=Counter()
    for k,y in b.items():
        x=a[k];out['n']+=1
        for what,val in [('active',y['trigger']>0),('changed',x['trajectory']!=y['trajectory']),
            ('fall',y['fall']),('before',x['fall']),('saved',x['fall'] and not y['fall']),
            ('new',y['fall'] and not x['fall']),('hard',bool(set(y['hard'])-set(x['hard']))),
            ('slide','slide' in y['hard'] and 'slide' not in x['hard']),
            ('complete',y['success'] and not x['success']),('lose',x['success'] and not y['success']),
            ('wood',x['kind']=='wood' and x['success'] and y['trajectory']!=x['trajectory']),
            ('mat',x['kind']=='mat' and x['fall'] and not y['fall'])]:
            if val:out[what]+=1
    return out

def summarize(name, ref=None):
    names=data(name)
    a=names.get("code") or (data(ref)["code"] if ref else {key(r):r for r in rows()})
    ks="n active before saved mat new hard slide complete lose wood".split()
    print(name,*ks)
    for n,b in names.items():
        if n!="code":
            cmp=compare(a,b)
            print(n,*[cmp[k] for k in ks])
if __name__=="__main__":summarize(*sys.argv[1:])
