"""Follow-up dose points on the same 128 machines. No new formal rows."""
from . import exposure as ex
from .. import transfer_check as entry
from .. import recorded, frozen
from pathlib import Path
import sys,json
from collections import Counter,defaultdict


def init(key):
    ex.initialize(key)
    entry.s,entry.control,entry.p=ex.s,ex.ctrl,ex.constants
    entry.grid=lambda:{"aligned":{}}


def test(task):
    i,angle,delay=task
    if delay==50:
        return ex.one((i,"short",f"pitch{angle:+}",[0,angle,0]))
    # Only the installation matrix changes. Preserve the pre-registered
    # entry diagnostics including the original 205-frame stability window.
    configure=entry.drives.configure
    def setup(*args):
        h=configure(*args)
        entry.s.c.rotation[:]=ex.rotation(ex.np.deg2rad([0,angle,0])).ravel()
        return h
    try:
        entry.drives.configure=setup
        rows=entry.trial((i,"aligned"))
    finally:
        entry.drives.configure=configure
    for r in rows:
        r["world"]=f"pitch{angle:+}"
    return rows


def run(key,jobs):
    lock=json.loads(Path("experiment01/FROZEN.json").read_bytes())
    assert Path("experiment01/DISCLOSED.json").is_file()
    path=Path("runs")/key
    path.mkdir(exist_ok=False)
    work=[(i,a,t) for i in range(706000,706128) for t in (50,205)
          for a in range(-6,7) if t==205 or abs(a) in (2,4,5)]
    (path/"design.json").write_text(json.dumps(dict(post_disclosure=True,id=lock["id"],cases=work)))
    stats=defaultdict(Counter)
    with ex.ProcessPoolExecutor(jobs,initializer=init,initargs=(lock["id"],)) as pool,(path/"stats.jsonl").open("x") as f:
        for j,batch in enumerate(pool.map(test,work)):
            for r in batch:
                n=r.get("total",r["ticks"])
                t=work[j][2]
                r["fall_window"]=("wait" if n<=t else "motion" if n<=t+200 else "stop") if "fall" in r["hard"] else None
                c=stats["/".join(r[k] for k in ("task","world","policy"))]
                c.update(dict(n=1,ok=r["success"],hard=bool(r["hard"])))
                c.update(r["hard"]+r["errors"])
                if r["fall_window"]:
                    c["fall_"+r["fall_window"]]+=1
                f.write(json.dumps(r,allow_nan=False)+"\n")
            if j%64==0:
                ex.deadline()
                f.flush()
                print(j,len(work),flush=True)
    (path/"summary.json").write_text(json.dumps(stats,indent=1))


if __name__=="__main__":
    key,jobs=sys.argv[1:]
    assert key=="pitchFinal" and __debug__
    receipt=Path("experiment01/receipts")/key
    def save(suffix,**kw):
        with receipt.with_suffix("."+suffix+".json").open("x") as f:
            json.dump(dict(time=recorded.now(),**kw),f,indent=1)
    save("start",command="review.pitch "+" ".join(sys.argv[1:]),
         branch=recorded.git("branch","--show-current"),commit=recorded.git("rev-parse","HEAD"),
         source_sha256=frozen.digest(Path(__file__)),
         uncommitted=recorded.git("status","--porcelain","--","experiment01/review/pitch.py"))
    status="exception"
    try:
        run(key,int(jobs))
        status="complete"
    finally:
        save("end",status=status)
