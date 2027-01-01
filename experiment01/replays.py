"""Validate original recorded trajectories without recomputing any physics or scores."""
import hashlib,json,sys,csv
from pathlib import Path
import numpy as np
from .frozen import digest


def index(batch):
    source=Path("runs") / batch
    folder=source/"diagnostics"
    assert (source/"summary.json").is_file()
    paths={p.stem:p for p in folder.glob("*.npz")}
    entries=[]
    for line in (source/"stats.jsonl").open("rb"):
        r=json.loads(line)
        k=r["schedule"]
        if k not in paths or r["policy"]!="code":
            continue
        p=paths.pop(k)
        with np.load(p,allow_pickle=False) as a:
            y=a["y"]
            assert y.shape==(r["ticks"],96)
            assert hashlib.sha256(y).hexdigest()==r["trajectory"]
            for h,i in (("request_sha",64),("protected_sha",78)):
                assert hashlib.sha256(y[:,i:i+14].tobytes()).hexdigest()==r[h]
            if "input" in a:
                assert a["input"].shape==(len(y),44)
        missed=not r.get("confirmed",r["success"])
        entries.append(dict(id=k,group=r["group"],problem=missed,family=r["family"],
            seed=r["seed"],ticks=len(y),hard=" ".join(r.get("hard",[])),
            errors=" ".join(r.get("errors",[])),phase=r.get("phase",""),
            reason=r.get("reason",""),path=p.as_posix(),sha256=digest(p)))
    assert not paths and entries
    out=Path("experiment01/evidence")/(batch+"_replays.csv")
    with out.open("x",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(entries[0]))
        w.writeheader()
        w.writerows(entries)
    print(len(entries),out)


def show(batch,k):
    with (Path("experiment01/evidence")/(batch+"_replays.csv")).open(encoding="utf-8-sig") as f:
        row=next(r for r in csv.DictReader(f) if r["id"]==k)
    p=Path(row["path"])
    assert p==Path("runs",batch,"diagnostics",k+".npz") and digest(p)==row["sha256"]
    with np.load(p,allow_pickle=False) as d:
        y=d["y"]
        assert y.shape==(int(row["ticks"]),96)
        out=csv.writer(sys.stdout,lineterminator="\n")
        out.writerow(["frame","s","x_m","y_m","z_m","tilt_deg","load0","load1","flags",
                      "gyro_x","gyro_y","gyro_z",*[f"request{j}" for j in range(14)],*[f"target{j}" for j in range(14)]])
        for i,a in enumerate(y):
            th=np.degrees(np.arccos(np.clip(1-2*a[4]**2-2*a[5]**2,-1,1)))
            out.writerow([i,(i+1)*.02,*a[:3],th,*a[7:9],int(a[15]),*a[16:19],*a[64:92]])


if __name__=="__main__":
    if not __debug__:
        raise RuntimeError("enable assertions")
    if len(sys.argv)==2:
        index(sys.argv[1])
    else:
        show(*sys.argv[1:])
