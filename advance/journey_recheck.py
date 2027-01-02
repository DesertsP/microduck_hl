"""Re-run the 24 s study with reversed condition and actor order in fresh workers."""
from .journey_stats import matched
from .journey import *
from impulse.finalsuite import now
def reorder(job):
    return job,[trial(job,a) for a in KEYS[::-1]][::-1]
def audit(n):
    src=locked()
    path=OUT_J/'trials'
    jobs=list(schedule())[::-1]
    rows=matched(path,jobs[::-1])[::-1]
    start=now()
    print(start,'starting',len(jobs),flush=True)
    with ProcessPoolExecutor(n,initializer=setup_world,initargs=(src,)) as pool:
        for ix,(original,rerun) in enumerate(zip(rows,pool.map(reorder,jobs,chunksize=4),strict=True),1):
            if original!=json.loads(dump(rerun)):raise RuntimeError(original[0])
            if ix%210==0:print(now(),ix,flush=True)
    report=dict(start=start,end=now(),workers=n,matched_episodes=3*len(rows),
        controller=sha(src.encode()),rl=HASH,order=KEYS[::-1],
        archive=sha((path/'pairs.jsonl.gz').read_bytes()))
    (OUT_J/'recheck.json').write_text(json.dumps(report,indent=2))
    print('complete',report,flush=True)
if __name__=='__main__':audit(int(sys.argv[1]))
