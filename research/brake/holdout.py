"""Frozen-only evaluation or separate provisional validation. Never pool panels."""
from .screen import *
from q13 import motion as M
from . import bench as H
def resolve(lock):
    info=json.loads((lock/'lock.json').read_bytes())
    body=(lock/'extension.c').read_text()
    assert sha(body)==info['body'] and sha(H.code(info['params'],body))==info['source']
    return info,body
def setup_locked(lock,profile):
    info,body=resolve(lock)
    H.setup(profile,info['params'],body)
def grids(n):
    return dict(original=list(design(14900000,n)),fir=list(design(14920000,n//2)),push=list(C.disturbances(14940000,n)))
def summary(k,actors):
    assert actors['q12']['prefix']==actors['onnx']['prefix']
    assert len({actors[n]['prefix']for n in actors if n not in ('q12','onnx')})==1
    assert len({(v['lag'],v['imu']) for v in actors.values()})==1
    return k,actors
def action(item):
    k,names=item
    D.P.push=(150+k[1]+k[7],k[8]) if len(k)>7 else None
    _,g=M.measure(k[:7],names,audit=True)
    return summary(k,g)
def stamp(tag,keys,lock,profile):
    info,_=resolve(lock)
    return dict(model=MODEL,base=sha(PARENT()),source=info['source'],lock=fingerprint(lock/'lock.json'),
      scale=1,hz=50,filter=[.5,.7],names=NAMES+['locked'],keys=keys,profile=profile,
      driver=fingerprint(__file__),bench=fingerprint(H.__file__),git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
      handoff='q12 for q12/onnx, fixed joint for teacher_joint/joint/student, explicit transfer and locked callback for locked')
def run_one(tag,workers,keys,lock,group):
    profile='fir' if group=='fir' else 'original'
    d=OUT/tag;d.mkdir(exist_ok=False)
    meta=stamp(tag,keys,lock,profile)
    (d/'plan.json').write_text(json.dumps(meta))
    t0=time.time()
    with ProcessPoolExecutor(workers,initializer=setup_locked,initargs=(lock,profile))as pool,gzip.open(d/'stats.gz','xt',compresslevel=3)as f:
        for j,(k,g) in enumerate(pool.map(action,((k,meta['names']) for k in keys),chunksize=3),1):
            assert k==keys[j-1] and list(g)==meta['names']
            f.write(json.dumps([k,g],allow_nan=False,separators=(',',':'))+'\n')
            if j==1 or j%300==0:print(tag,j,len(keys),round(time.time()-t0),flush=True)
    assert j==len(keys)
    (d/'end.json').write_text(json.dumps(dict(n=j,sha=fingerprint(d/'stats.gz'),seconds=time.time()-t0)))
def run(workers,groups):
    lock=DIR/'freeze'
    info,_=resolve(lock)
    for group,keys in grids(info['n']).items():
        if group in groups:run_one('final_'+group,workers,keys,lock,group)
if __name__=='__main__':run(int(sys.argv[1]),sys.argv[2:] or ['original','fir','push'])
