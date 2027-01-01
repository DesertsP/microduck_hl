"""Causal route B development sweeps. Unchanged rows reuse q09 only when a
bit-exact, unforced screening function excludes any first write. Always validate
finalists on fresh full independent simulator runs. Saves exact C input and knobs.
"""
import argparse, ctypes as ct, json, hashlib, time, multiprocessing as mp, sys, gzip, subprocess
from collections import Counter
from pathlib import Path
import numpy as np
from .prepare import load, OUT
from .probe import key
from .policy import source, HERE
from terrain.bench import Bench
from sim.native import compile_text

def digest(x):return hashlib.sha256(x).hexdigest()
def load_dll(code):
    d=ct.CDLL(str(compile_text('b_sweep',code)))
    d.tune.argtypes=[ct.c_void_p]
    d.tune.restype=None
    d.screen_b.argtypes=[ct.c_void_p,ct.c_int]
    d.screen_b.restype=ct.c_int
    return d
def active(d,o,kb):
    k=np.ascontiguousarray(kb,dtype=float)
    assert k.shape==(12,) and np.isfinite(k).all()
    d.tune(k.ctypes.data)
    return d.screen_b(o.ctypes.data,len(o))
def scan(rr,O,code,variants,full=False):
    d=load_dll(code)
    grid=hasattr(d,'grid_b')
    if grid:
        d.grid_b.argtypes=[ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_int,ct.c_void_p]
        d.grid_b.restype=None
        k=np.ascontiguousarray(list(variants.values()),dtype=float)
        assert k.shape==(len(variants),12) and np.isfinite(k).all()
        when=np.empty(len(k),dtype=np.int32)
    for ix,r in enumerate(rr):
        o=np.require(O[ix,:r['ticks']],dtype=float,requirements='C')
        if grid:
            d.grid_b(o.ctypes.data,len(o),k.ctypes.data,len(k),when.ctypes.data)
            gate=list(zip(variants,when.tolist()))
        else:gate=[(tag,active(d,o,m)) for tag,m in variants.items()]
        if not full:gate=[(tag,at) for tag,at in gate if at>=0]
        if gate:yield r,gate

def init(code,variants):
    global bench,knobs
    knobs=variants
    bench=Bench(adaptive=False)
    bench.ctrl=load_dll(code)
    bench.policies['adaptive']=bench.ctrl.adaptive

def job(item):
    base,variants=item
    out=[]
    for tag,at in variants:
        row=bench.run(*key(base),actor='adaptive',knobs=knobs[tag])
        if at!=row['first_trigger']:
            raise AssertionError((key(base),tag,'mismatch',at,row['first_trigger']))
        if at<0 and row['trajectory']!=base['trajectory']:raise AssertionError('identity')
        row['actor']=tag
        out.append(row)
    return out
def changes(src,row):
    return Counter(changed=int(src['trajectory']!=row['trajectory']),saved=int(src['fall'] and not row['fall']),
        new=int(not src['fall'] and row['fall']),bad=int(bool(set(row['hard'])-set(src['hard']))),
        slide=int('slide' in set(row['hard'])-set(src['hard'])),
        gain=int(not src['success'] and row['success']),loss=int(src['success'] and not row['success']),
        wdiff=int(src['kind']=='wood' and src['success'] and src['trajectory']!=row['trajectory']),
        full=int(src['fall'] and row['success']),active=int(row['trigger']>0))
def evaluate(rows,bases,actors):
    src={key(r):r for r in bases}
    info={tag:{} for tag in actors}
    for r in rows:
        base=src[key(r)];c=changes(base,r)
        for label in ('all',r['kind']):
            info[r['actor']].setdefault(label,Counter()).update(c)
    return info
def show(info):
    print('name    act saved new hard slide wdiff +pass -pass full | mat:saved,new,hard,+pass,-pass,full')
    for tag,summ in info.items():
        f=summ.get('all',Counter());m=summ.get('mat',Counter())
        print('%-8s'%tag,*(f[j] for j in ['active','saved','new','bad','slide','wdiff','gain','loss','full']),
              '|',*(m[j] for j in ['saved','new','bad','gain','loss','full']),flush=True)
def run(label,variants,code,bases='baseline',workers=5,full=False,match='',skip=None):
    assert 1<=workers<=5
    path=OUT/label
    rr,O,_=load(bases)
    if match:
        keep=[ix for ix,r in enumerate(rr) if (r['kind'] in match.split(',') or match=='fall' and r['fall'] or match=='peak' and r['first10']!=None)]
        rr=[rr[ix] for ix in keep]
        O=O[keep]
    start=time.time()
    path.mkdir(parents=True,exist_ok=False)
    design=dict(launched_at=start,workers=workers,full=full,baseline=bases,baseline_hash=json.loads((OUT/bases/'manifest.json').read_text())['sha256'],
            match=match,head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
            source=digest(code.encode()),script=digest(Path(__file__).read_bytes()),variants=variants)
    (path/'design.json').write_text(json.dumps(design,indent=1))
    (path/'program.c.gz').write_bytes(gzip.compress(code.encode(),mtime=0))
    rows=[]
    with mp.get_context('spawn').Pool(workers,init,(code,variants)) as pool,(path/'stats.jsonl').open('x') as f:
        it=scan(rr,O,code,variants,full)
        for group in pool.imap_unordered(job,it,chunksize=1):
            for r in group:
                f.write(json.dumps(r,separators=(',',':'),allow_nan=False)+'\n')
                rows.append(r)
        f.flush()
    rows.sort(key=lambda r:(key(r),r['actor']))
    info=evaluate(rows,rr,variants)
    end=dict(seconds=time.time()-start,n=len(rows),total_cases=len(rr),source=design['source'],totals=info,sha256=digest((path/'stats.jsonl').read_bytes()))
    (path/'complete.json').write_text(json.dumps(end,indent=1))
    print(label,end['n'],end['seconds'])
    show(info)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('name')
    p.add_argument('--config',type=Path,default=HERE/'variants.json')
    p.add_argument('--base',default='baseline')
    p.add_argument('--workers',type=int,default=5)
    p.add_argument('--full',action='store_true')
    p.add_argument('--match',default='')
    p.add_argument('--archived',type=Path)
    args=p.parse_args()
    if args.archived:
        cfg=json.loads((args.archived/'design.json').read_text())
        program=args.archived/'program.c.gz'
        if not program.exists():program=args.archived.parent/'programs'/(cfg['source'][:16]+'.c.gz')
        src=gzip.decompress(program.read_bytes()).decode()
        assert digest(src.encode())==cfg['source']
        variants=cfg['variants']
    else:
        variants=json.loads(args.config.read_text())
        src=source()
    run(args.name,variants,src,args.base,args.workers,args.full,args.match)
