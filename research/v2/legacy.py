"""Re-use the original 480-machine development histories with v2.quick.
The initial panel has no bus loss, deadline-triggered commands or custom
observations. Only channels 0..50 and current q09 raw enter the accelerator.
The physics step always uses the full ABI from scratch.
"""
import json,time,argparse,subprocess
from pathlib import Path
from collections import defaultdict,Counter
import numpy as np,multiprocessing as mp
from . import scan,trial as t,check,quick,record

def materialize():
    rows,x=scan.data()
    prefix=t.OUT/"old_inputs"
    prefix.mkdir(exist_ok=False)
    idx=[]
    with (prefix/'obs.bin').open('xb') as f:
        for row in rows:
            assert not row['drops'] and row['task'] in t.TASKS and row['stress']=='base'
            z=scan.sliced(row,x)
            v=np.zeros((len(z),75),dtype='<f4')
            v[:,:51]=z[:,:51]
            v[:,61:]=z[:,51:65]
            idx.append(t.sha(v.tobytes()))
            v.tofile(f)
    t.put(prefix/'catalog.json',dict(hash=t.sha((t.OUT/'scan/design.json').read_bytes()),traces=idx,n=len(x)))

def run(name,src,cfg,workers):
    rows,x=scan.data()
    catalog=json.loads((t.OUT/'old_inputs/catalog.json').read_bytes())
    if catalog['hash']!=t.sha((t.OUT/'scan/design.json').read_bytes()):raise ValueError('input digest')
    base={}
    jobs=[]
    # The packed file contains scored frames only. A terminal refusal adds
    # a sentinel row to the original trace but never to the scored length.
    cursor=0
    for row,obs_hash in zip(rows,catalog['traces'],strict=True):
        key=tuple(row[k] for k in check.KEY)
        assert key not in base and (9610000<=key[0]<9610096 or 9640000<=key[0]<9640384)
        base[key]=row
        jobs.append((0,key,cursor,row['ticks'],row['refused'],obs_hash))
        cursor+=row['ticks']
    assert (t.OUT/'old_inputs/obs.bin').stat().st_size==cursor*75*4
    banks={}
    for b in scan.SOURCES:
        d,g,e=check.read(record.directory(b))
        banks[b]=e['sha256']
        for key,r in g.items():assert base[key]['trajectory']==r['code']['trajectory']
    t.compile_text("qscan",src+quick.FAST)
    key=t.sha((src[:src.index('static int eligible')]+quick.FAST+catalog['hash']).encode())
    cache=t.OUT/('q-initial-'+key[:18]+'.bin')
    ready=cache.exists()
    tmp=cache.with_suffix('.'+name+'.tmp')
    if not ready:
        with tmp.open('xb') as f:f.truncate(48*cursor)
    elif cache.stat().st_size!=48*cursor:raise ValueError('cache')
    path=t.OUT/name
    path.mkdir(exist_ok=False)
    start=time.time()
    (path/'source.c').write_bytes(src.encode())
    t.put(path/'design.json',dict(batch=name,start=start,stage='development_replay',banks=banks,
       driver=t.sha(Path(__file__).read_bytes()),legacy_catalog=t.sha((t.OUT/'old_inputs/catalog.json').read_bytes()),
       controller=t.sha(src.encode()),version=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
       cases=len(base),workers=workers,variants=cfg,extended=False,engine='v2.legacy'))
    report={tag:defaultdict(Counter) for tag in cfg}
    np.random.default_rng(9711).shuffle(jobs)
    n=0
    with (path/'stats.jsonl').open('xb') as f,mp.get_context('spawn').Pool(workers,quick.init,
         (src,cfg,['old_inputs'],False,[(cache if ready else tmp,ready)],None)) as pool:
        for i,group in enumerate(pool.imap(quick.simulate,jobs,chunksize=6)):
            for r in group:
                k=tuple(r[j] for j in check.KEY)
                m=check.pair(base[k],r)
                for label in ('all',k[2],k[1]):report[r['actor']][label].update(m)
                f.write(t.encode(r)+b'\n')
                n+=1
            if i%64==0:f.flush()
    if not ready and not cache.exists():tmp.rename(cache)
    t.put(path/'complete.json',dict(n=n,changes=report,elapsed_s=time.time()-start,
          sha256=t.sha((path/'stats.jsonl').read_bytes()),design_sha256=t.sha((path/'design.json').read_bytes())))
    print(name,n,time.time()-start)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('batch')
    p.add_argument('--from-batch')
    p.add_argument('--names',nargs='+')
    p.add_argument('--workers',type=int,default=3)
    a=p.parse_args()
    if a.batch=='prepare':materialize()
    else:
        root=t.OUT/a.from_batch
        cfg=json.loads((root/'design.json').read_bytes())
        assert cfg['stage']=='development_replay'
        run(a.batch,(root/'source.c').read_text('utf8'),{n:cfg['variants'][n] for n in a.names},a.workers)
