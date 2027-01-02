"""Paired screening. A separate final program evaluates the standalone export."""
from . import bench as H
from .bench import *
from concurrent.futures import ProcessPoolExecutor
def assemble(module):
    if not module:return None
    if module.startswith('reflex'):return (DIR/module).read_text()
    return (DIR/'affine.h').read_text()+'\n'+(DIR/module).read_text()
def install(options,profile='original',module=None):
    if not options:
        J.setup(profile,None)
        return
    H.setup(profile,body=assemble(module))
    H.params(options)
def evaluate(item):
    k,names=item
    if names==NAMES:return D.one(item)
    D.P.push=(150+k[1]+k[7],k[8]) if len(k)>7 else None
    return k,{n:H.execute(k[:7],n) for n in names}
def totals(rows):
    for name in rows[0][1]:
        u=[g[name] for k,g in rows]
        r=[g['student']for k,g in rows]
        print(name,len(u),sum(a['fall']for a in u),sum(a['done']for a in u),
              sum(b['fall']and not a['fall']for a,b in zip(u,r)),sum(a['fall'] and not b['fall']for a,b in zip(u,r)),
              sum(a['refused']for a in u),sum('limit'in a['hard']for a in u),flush=True)
def plan(tag,keys,opts,profile='original',ref=None,module=None):
    d=OUT/tag;d.mkdir(parents=True,exist_ok=False)
    script={f:fingerprint(DIR/f) for f in ['bench.py','screen.py','transfer.c']}
    info=dict(model=MODEL,scale=1,hz=50,filter=[.5,.7],walk='q12 for q12/onnx, joint for joint/teacher_joint/student, explicit transfer for new arms',
       keys=keys,options=opts,source=sha(H.code()),base=sha(PARENT()),profile=profile,ref=ref,
       git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),script=script)
    if module:
        info.update(module=module,source=sha(H.code(body=assemble(module))),table=None if module.startswith('reflex') else fingerprint(DIR/'affine.h'))
    (d/'plan.json').write_text(json.dumps(info))
    (d/'transfer.c').write_bytes((DIR/(module or 'transfer.c')).read_bytes())
    return d
def run(tag,keys,opts,n,profile='original',ref=None,module=None):
    keys=list(map(tuple,keys))
    assert len(set(keys))==len(keys)
    names=NAMES+list(opts)
    if ref:
        before=json.loads((OUT/ref/'plan.json').read_bytes())
        assert before['base']==sha(PARENT()) and before['profile']==profile and before['model']==MODEL
        prior={tuple(k):g for k,g in read(ref,OUT)}
        assert all(k in prior for k in keys)
        names=list(opts)
    d=plan(tag,keys,opts,profile,ref,module)
    if n<=1:install(opts,profile,module)
    start=time.time()
    with gzip.open(d/'stats.gz','xt',compresslevel=2) as f:
        jobs=[(k,names) for k in keys]
        if n>1:pool=ProcessPoolExecutor(n,initializer=install,initargs=(opts,profile,module))
        for i,(k,g) in enumerate(pool.map(evaluate,jobs,chunksize=2) if n>1 else map(evaluate,jobs),1):
            if ref:g={**{x:prior[k][x] for x in NAMES},**g}
            assert g['q12']['prefix']==g['onnx']['prefix']
            assert len({g[x]['prefix'] for x in g if x not in ('q12','onnx')})==1
            assert len({(v['lag'],v['imu'])for v in g.values()})==1
            f.write(json.dumps([k,g],allow_nan=False,separators=(',',':'))+'\n')
            if i==1 or not i%64:
                f.flush()
                print(tag,i,len(keys),round(time.time()-start),flush=True)
        if n>1:pool.shutdown()
    assert i==len(keys)
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'),seconds=time.time()-start)))
    totals(read(tag,OUT))
def front(start,n):
    return [k for k in C.disturbances(start,n) if k[-1]>0]
if __name__=='__main__':
    tag,start,n,workers=sys.argv[1:]
    run(tag,front(int(start),int(n)),{},int(workers))
