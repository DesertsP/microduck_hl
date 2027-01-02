"""One research variant, picked on developer data and tested on disjoint individuals.
All batches are post-disclosure developer evidence only.
"""
from . import rescue_next as ext
from . import rescue as lab
from .. import omni,frozen
from .rescue_fit import start,end
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from collections import Counter,defaultdict
import json,sys,time

HERE=Path("experiment01/review")
LOCK=HERE/"rescue_choice.json"
POLICIES=("code","export","execution")

def checks(seed,actors,held):
    if held:
        for d in (0,6):
            yield seed,"cycle",0.,None,"nominal",d,int(d==6),0,actors
        for v in (.16,.2):
            yield seed,"long",v,None,"nominal",0,0,0,actors
        for v in (.12,.16,.20):
            yield seed,"short",v,None,"nominal",0,0,0,actors
        for cmd in (*omni.SINGLE,*omni.MULTI):
            yield seed,"omni-"+cmd,0.,None,"nominal",0,0,0,actors
    for world in ("nominal","mixedFault"):
        yield seed,"stick",0.,None,world,0,0,0,actors
    yield from lab.phase(seed,actors)


def run(key,jobs,variants):
    src,lib=ext.build()
    held=key=="rescueCheck"
    if held:
        assert not variants
        lock=json.loads(LOCK.read_bytes())
        assert lock["source"]==frozen.digest(src)
        assert lock["hold"]==frozen.digest(Path(__file__))
        actors=[*POLICIES,lock["mode"]]
        first,n,block=729000,192,16
    else:
        assert key=="rescuePanel" and not LOCK.exists()
        actors=["code",*variants]
        first,n,block=724000,64,32
    assert len(set(actors))==len(actors)
    folder=start(key,"review.rescue_hold "+" ".join(sys.argv[1:]))
    cutoff=json.loads(Path("experiment01/clock.json").read_bytes())["end_epoch"]-525
    info=dict(post_disclosure=True,source=frozen.digest(src),first=first,max_n=n,block=block,
              cutoff=cutoff,actors=actors,example=list(checks(first,actors,held)))
    (folder/"design.json").write_text(json.dumps(info))
    counts=defaultdict(Counter)
    with ProcessPoolExecutor(jobs,initializer=lab.init,initargs=(str(lib),)) as pool,(folder/"stats.jsonl").open("x") as f:
        for i in range(first,first+n,block):
            if time.time()>cutoff:break
            tasks=[m for seed in range(i,i+block) for m in checks(seed,actors,held)]
            for task,rows in zip(tasks,pool.map(lab.one,tasks),strict=True):
                for r in rows:
                    r["forced30"]=r["task"]=="cycle" and task[5]==6
                    # Both cycle conditions occur in a fixed order for each seed.
                    c=counts[("delay" if r["forced30"] else r["task"])+"/"+r["world"]+"/"+r["policy"]]
                    c.update(dict(n=1,passed=r["success"],fall=r["fall"],hard=bool(r["hard"])))
                    c.update(r["errors"])
                    f.write(json.dumps(r,allow_nan=False)+"\n")
            f.flush()
            lab.deadline()
            print(i+block-first,n,flush=True)
    (folder/"summary.json").write_text(json.dumps(counts,indent=1))
    end(key)

if __name__=="__main__":
    assert __debug__
    run(sys.argv[1],int(sys.argv[2]),list(map(int,sys.argv[3:])))
