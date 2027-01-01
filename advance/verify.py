"""Replay a fixed machine sample with independent workers and compare full records."""
from .gate import *
from .mission import setup, recover, second, cancel
from . import lifecycle
from collections import Counter
def records(path):
    end=json.loads((path/'end.json').read_bytes())
    assert sha((path/'pairs.jsonl.gz').read_bytes())==end['sha256']
    with gzip.open(path/'pairs.jsonl.gz') as f:
        yield from map(json.loads,f)
def replay(workers):
    src=locked()
    actors=['base','test','execution']
    n=0
    totals={}
    for mode in ('full','walk'):
        # Every twelfth simulated machine including every waveform and impulse.
        # Offset varies every block of 12 to cycle ground, movement and direction.
        tasks=[]
        expected=[]
        for shard in range(6):
            p=RESULT/(mode+str(shard))
            for c,r in records(p):
                block,i=divmod(c[0]-92000000,12)
                if i!=block%12:continue
                tasks.append((tuple(c),actors,[mode]))
                expected.append([c,r])
        assert len(tasks)==3240
        with ProcessPoolExecutor(workers,initializer=measurement.init_world,initargs=(src,actors,[mode])) as pool:
            for (c,r),answer in zip(pool.map(measurement.evaluate,tasks,chunksize=4),expected,strict=True):
                if json.loads(dump([c,r]))!=answer:raise ValueError((mode,c))
                n+=3
                if n%1800==0:print(mode,n,now(),flush=True)
        totals[mode]=dict(cases=len(tasks),episodes=len(tasks)*3,matched=len(tasks)*3)
    with ProcessPoolExecutor(workers,initializer=setup,initargs=(src,)) as pool:
        for tag,fn in [('recover',recover),('fault',recover),('again',second),('stop',cancel)]:
            p=RESULT/'service'/tag
            meta=json.loads((p/'design.json').read_bytes())
            assert meta['source']==sha(src.encode())
            pairs=list(records(p))
            assert len(pairs)==len(meta['jobs'])
            jobs=meta['jobs'][::11]
            for row,answer in zip(pool.map(fn,jobs,chunksize=2),pairs[::11],strict=True):
                if json.loads(dump(row))!=answer:raise ValueError((tag,row[0]))
            totals[tag]=dict(jobs=len(jobs),matched=len(jobs))
    assert checks(src)==json.loads((FROZEN/'lock.json').read_bytes())['checks']
    print(totals,flush=True)
    (DIR/'results/replay.json').write_text(dump(dict(source=sha(src.encode()),totals=totals)))
def verify(archive):
    src=locked()
    paths=list(RESULT.rglob('pairs.jsonl.gz'))
    assert len(paths)==17
    for p in paths:
        end=json.loads((p.parent/'end.json').read_bytes())
        assert sha(p.read_bytes())==end['sha256'],p
    report=lifecycle.lifecycle(RESULT/'service')
    for item in report['stop']:assert item['replay']==0
    legacy=load(RESULT/'legacy')
    assert all(r[0]==c for r,c in zip(legacy,json.loads((RESULT/'legacy/design.json').read_bytes())['cases'],strict=True))
    if archive:
        path=DIR/'results/hashes.json'
        idx={p.relative_to(DIR).as_posix():sha(p.read_bytes()) for d in [FROZEN,RESULT] for p in sorted(d.rglob('*')) if p.is_file()}
        if path.is_file():assert idx==json.loads(path.read_bytes())
        else:path.write_text(json.dumps(idx,indent=2))
    print('archive OK',len(paths),sha(src.encode()))
if __name__=='__main__':
    verify(True)
    if len(sys.argv)>1:replay(int(sys.argv[1]))
