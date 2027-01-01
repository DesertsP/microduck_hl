"""Explicit paired development grids. 4 processes at most."""
from .lab import Lab,BASE,HERE,np,json,Path,hashlib
import sys,multiprocessing as mp,gzip,time,subprocess
from collections import Counter
OUT=Path("runs/rise")
def init():
    global lab
    lab=Lab()

def paired(job):
    conf,variants=job
    rows=[]
    for name,g in variants.items():
        r,y=lab.run(*conf,g=g)
        if rows:assert rows[0]["start_hash"]==r["start_hash"]
        r["actor"]=name
        rows.append(r)
    return rows

def trial(name,cases,variants,workers=4):
    path=OUT/name
    path.mkdir(exist_ok=False,parents=True)
    manifest=dict(variants=variants,cases=cases,git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
       sources={str(p.relative_to(HERE.parent)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [HERE/"rise.c",HERE/"lab.py",HERE/"run.py",HERE.parent/"terrain/bench.py",HERE.parent/"terrain/contact.py"]},start=time.time())
    if name=="r02":
        manifest["sources"].update({p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [HERE/"r02.c",HERE/"r02.py"]})
    manifest["workers"]=workers
    (path/"design.json").write_text(json.dumps(manifest))
    summary={a:Counter() for a in variants}
    with (path/'stats.jsonl').open('x',encoding='utf8') as f, mp.get_context('spawn').Pool(workers,init) as pool:
        for rows in pool.imap(paired,[(c,variants) for c in cases],chunksize=2):
            for r in rows:
                f.write(json.dumps(r,separators=(',',':'),allow_nan=False)+'\n')
                summary[r['actor']].update(dict(n=1,ok=int(r['ok']),fall=int('fall' in r['hard']),refuse=int('refusal' in r['hard'])))
            f.flush()
    end=dict(summary=summary,seconds=time.time()-manifest['start'],sha256=hashlib.sha256((path/'stats.jsonl').read_bytes()).hexdigest())
    (path/"complete.json").write_text(json.dumps(end))
    print(end)

def panel(seed):
    yield [seed,0,False,"base","wood"]
    yield [seed,77,False,"base","wood"]
    yield [seed,109,True,"base","wood"]
    yield [seed,250,False,"combo","wood"]
    yield [seed,109,False,"base","mat"]

if __name__=="__main__":
    name=sys.argv[1]
    if name=="dev":
        trial(name,[c for i in range(9800000,9800064) for c in panel(i)],dict(q09=BASE))
    if name=="search":
        d=[json.loads(line) for line in (OUT/'dev/stats.jsonl').read_text().splitlines()]
        cases=[[r[k] for k in ('seed','wait','prior','stress','kind')] for j,r in enumerate(d)
            if not r['ok'] or r['pitch600']<.55 or j%13==0]
        variants=dict(q09=BASE)
        for axis in range(3):
            for sign in [-1,1]:
                g=[0.,0.,0.,16,1.,.065]
                g[axis]=.055*sign
                variants[f'a{axis}{sign}']=g
        variants.update(bend=[-.025,.042,-.025,15,1,.05],lean=[-.06,.0,-.04,13,1,.075])
        trial(name,cases,variants)
    if name=="early":
        d=[json.loads(line) for line in (OUT/'dev/stats.jsonl').read_text().splitlines()]
        cases=[[r[k] for k in ('seed','wait','prior','stress','kind')] for j,r in enumerate(d)
            if not r['ok'] or (r['x600']<44 and j%2==0) or j%21==0]
        variants=dict(q09=BASE)
        for onset in [0,8]:
            for axis in range(3):
                for sign in [-1,1]:
                    g=[0.,0.,0.,onset,-1.,.038]
                    g[axis]=.072*sign
                    variants[f'b{onset}{axis}{sign}']=g
        trial(name,cases,variants)
    if name=="cross":
        cases=[c for i in range(9800200,9800264) for c in panel(i)]
        trial(name,cases,dict(q09=BASE,k36=[0,.036,0,0,-1,.038],k72=[0,.072,0,0,-1,.038],
                k54=[0,.054,0,0,-1,.038]))
    if name=="check":
        cases=[]
        for i in range(9805000,9805096):
            cases.extend(panel(i))
            cases.extend([[i,109,False,stress,"wood"] for stress in ("base","weak","zero","drop","combo")])
            cases.append([i,109,False,"base","split"])
        trial(name,cases,json.loads((HERE/"candidate.json").read_text()))

