"""Screen a shared development pressure bank with exactly the recorded calls.
Missed-bus frames are absent. All disagreements, triggers and policy refusals
are re-simulated. Always retain original simulator scores and additional flags.
"""
from .screen import *
from v2 import trial as t, check
def bankcache(label):
    if label not in ('bank_pressure','bank_novel','bank_endurance','bank_motor'):
        raise ValueError('expected development pressure bank')
    root=t.OUT/label
    d,g,e=check.read(root)
    assert min(k[0] for k in g)>=9640000 and max(k[0] for k in g)<9670000
    return root,d,g,e
def signals(root,g):
    mm=np.memmap(root/'obs.bin',dtype='<f4',mode='r').reshape(-1,75)
    for k,v in g.items():
        r=v['code']; off=r['offset']; n=r['calls']
        x=mm[off:off+n]
        if len(x)!=n or digest(x.tobytes())!=r['obs_sha']:raise ValueError(k)
        yield r,np.ascontiguousarray(x[:,:51],dtype=float)
def examine(root,g,src,cfg,full):
    dll=load_dll(src)
    dll.grid_b.argtypes=[ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_int,ct.c_void_p]
    dll.grid_b.restype=None
    k=np.ascontiguousarray(list(cfg.values()),dtype=float)
    assert k.shape==(len(cfg),12) and np.isfinite(k).all()
    times=np.empty(len(cfg),dtype=np.int32)
    for r,o in signals(root,g):
        dll.grid_b(o.ctypes.data,len(o),k.ctypes.data,len(k),times.ctypes.data)
        hits=list(zip(cfg,times.tolist()))
        if not full and not r['refused']:hits=[item for item in hits if item[1]>=0]
        if hits:yield r,hits
def worker(src,cfg,extended):
    t.initialize(src,cfg,None,extended)
def act(item):
    base,variants=item
    rows=[]
    t.material=base['kind']
    for tag,at in variants:
        r=t.sim.run(*key(base),actor='adaptive',knobs=t.conf[tag])
        if not base['refused']:
            if r['first_trigger']!=at:
                raise AssertionError((key(base),r['first_trigger'],at))
            if at<0 and r['trajectory']!=base['trajectory']:raise AssertionError((key(base),'identity'))
        r['actor']=tag
        rows.append(r)
    return rows
def run_bank(name,bank,src,cfg,workers,full):
    root,d,g,e=bankcache(bank)
    assert 1<=workers<=5
    path=OUT/name
    path.mkdir(exist_ok=False)
    design=dict(launched_at=time.time(),baseline=bank,baseline_hash=e['sha256'],workers=workers,full=full,
                head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
                driver=t.sha(Path(t.__file__).read_bytes()),source=digest(src.encode()),
                script=digest(Path(__file__).read_bytes()),variants=cfg,match='',pressure=True,extended=d['extended'])
    (path/'design.json').write_text(json.dumps(design,indent=1))
    (path/'program.c.gz').write_bytes(gzip.compress(src.encode(),mtime=0))
    t.compile_text('v2ctrl',src)
    rows=[]
    with mp.get_context('spawn').Pool(workers,worker,(src,cfg,d['extended'])) as pool,(path/'stats.jsonl').open('x') as f:
        for group in pool.imap_unordered(act,examine(root,g,src,cfg,full),chunksize=1):
            for r in group:
                f.write(json.dumps(r,separators=(',',':'),allow_nan=False)+'\n')
                rows.append(r)
    rows.sort(key=lambda r:(key(r),r['actor']))
    info=evaluate(rows,[v['code'] for v in g.values()],cfg)
    end=dict(seconds=time.time()-design['launched_at'],n=len(rows),total_cases=len(g),source=design['source'],
             totals=info,sha256=digest((path/'stats.jsonl').read_bytes()))
    (path/'complete.json').write_text(json.dumps(end,indent=1))
    print(name,len(rows),end['seconds']);show(info)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('name')
    p.add_argument('--base',default='bank_pressure')
    p.add_argument('--config',type=Path,default=HERE/'variants.json')
    p.add_argument('--archived',type=Path)
    p.add_argument('--workers',type=int,default=5)
    p.add_argument('--full',action='store_true')
    a=p.parse_args()
    if a.archived:
        design=json.loads((a.archived/'design.json').read_bytes())
        f=a.archived/'program.c.gz'
        if not f.exists(): f=a.archived.parent/'programs'/(design['source'][:16]+'.c.gz')
        src=gzip.decompress(f.read_bytes()).decode()
        assert design['source']==digest(src.encode())
        cfg=design['variants']
    else:src=source();cfg=json.loads(a.config.read_bytes())
    run_bank(a.name,a.base,src,cfg,a.workers,a.full)
