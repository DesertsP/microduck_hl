"""Only public practice worlds. Check sensitivity of complete action and recovery slots
to expression handling versus the earlier, already archived package output."""
from pathlib import Path
import json,sys,time
from collections import Counter,defaultdict
from concurrent.futures import ProcessPoolExecutor
from . import suite,frozen


def compare(case):
    return suite.evaluate(case)[0]


def main(key,package,jobs):
    orig=Path("runs/preflight01")
    plan=json.loads((orig/"design.json").read_bytes())
    import hashlib
    assert plan["commitment"]==hashlib.sha256(hashlib.sha256(b"practice/preflight01").digest()).hexdigest()
    cases=[dict(r,archive=False,policies=["code"]) for r in plan["cases"] if r['task'] in ("skill","recovery")]
    old={r["schedule"]:r for r in map(json.loads,(orig/"stats.jsonl").open("rb")) if r["policy"]=="code"}
    out=Path("runs")/key
    out.mkdir(exist_ok=False)
    (out/"design.json").write_text(json.dumps(dict(package=frozen.digest(Path(package)/"manifest.json"),cases=cases)))
    start=time.monotonic()
    summary=defaultdict(Counter)
    with ProcessPoolExecutor(jobs,initializer=suite.start,initargs=(package,out)) as pool,(out/"stats.jsonl").open("x") as f:
        for j,r in enumerate(pool.map(compare,cases)):
            p=old[r["schedule"]]
            assert r["seed"]==p["seed"] and r["group"]==p["group"]
            a=summary[r["group"]]
            z="confirmed" if r["task"]=="recovery" else "success"
            r.update(identical=r["trajectory"]==p["trajectory"],before=p[z])
            a.update(dict(n=1,before=int(p[z]),after=int(r[z]),different=int(not r["identical"]),
                          lost=int(p[z] and not r[z]),won=int(not p[z] and r[z])))
            f.write(json.dumps(r)+"\n")
            if j%128==0:
                f.flush()
                print(j,len(cases),round(time.monotonic()-start),flush=True)
    (out/"summary.json").write_text(json.dumps(summary,indent=2))


if __name__=="__main__":
    main(sys.argv[1],sys.argv[2],int(sys.argv[3]))
