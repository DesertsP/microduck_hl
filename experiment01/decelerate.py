"""Reuse the inertial placement regulator on a stop after the first straight segment.
Test on named failure worlds and unseen shift times, then on uninterrupted start/stop."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json, sys, time
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from collections import defaultdict, Counter
import numpy as np
from . import direction, vector, transfer, score, revision
from .simulator import inputs, deadline


def inject(code):
    token = "        }else result=straight(p+(int)p[0],s+160,o,u);"
    assert code.count(token) == 1
    return code.replace(
        token,
        """
        }else{
            result=straight(p+(int)p[0],s+160,o,u);
            if(!result && p[2]<-.5){
                int mode=(int)(-p[2]);
                if(!rest){
                    s[715]=1.;s[716]=0.;
                }else if(s[715] && ++s[716]<=65.){
                    double t=s[716],a[14],b[128]={0};
                    b[5]=1.;b[105]=t-1.;b[106]=1.;
                    if(guarded_turn(p+(int)p[1],b,o,a))return lockout(s,20);
                    double angle=fabs(o[3]+.043*o[1]);
                    double risk=bound((angle-.032)*28.,0.,1.);
                    double weight=1.;
                    if(mode==2)weight=.45;
                    if(mode==3)weight=.78;
                    if(mode==4)weight=risk;
                    if(mode==5)weight=.36+.64*risk;
                    if(mode==6)weight=bound((t-4.)/6.,0.,1.);
                    if(mode==7)weight=bound((t-10.)/8.,0.,1.);
                    if(mode==8)weight=bound((23.-t)/9.,0.,1.);
                    if(mode==9)weight=bound((13.-t)/7.,0.,1.);
                    if(mode==10)weight=.24;
                    if(mode==11)weight=.80*bound((t-4.)/6.,0.,1.);
                    if(t>50.)weight*=(65.-t)/15.;
                    for(int k=0;k<14;k++)u[k]+=weight*(a[k]-u[k]);
                    result=allocate(u);
                }
            }
        }""",
    )


def init(group):
    global actors, sim
    transfer.init("11-1:5")
    sim = transfer.sim
    fn = direction.library(inject(vector.source()), "braking").control
    actors = {}
    for name in group.split(","):
        if "/" in name:
            label, opts = name.split("/")
            opt = [int(k) for k in opts.split("-")]
        else:
            label = name
            opt = range(12)
        for mode in opt:
            p = vector.choose(label)
            p[2] = -mode
            actors[label + "/" + str(mode)] = fn, p


def evaluate(arg):
    i, world, v, task = arg
    x, st = inputs(i, task, v)
    rows = []
    for key, (f, p) in actors.items():
        transfer.setup(sim, i, transfer.worlds[world], world, x)
        y = sim.run(f, x, p, stopx=10 if task == "long" else 0)
        r = score.assess(y, task, st)
        r.update(
            seed=i,
            task=task,
            world=world,
            policy=key,
            vx=v,
            lag=int(sim.c.lag),
            imu=int(sim.c.imu_lag),
            safety=int(sim.state[0]),
            jump=float(abs(np.diff(y[:, 64:78], axis=0)).max(initial=0)),
        )
        if task == "short" and len(y) > 250:
            r.update(
                phase=int(score.support(y)[249]),
                brake_peak=float(score.angles(y[250:])[0].max()),
                dx_stop=float(y[-1, 0] - y[249, 0]),
                dy_stop=float(y[-1, 1] - y[249, 1]),
            )
        rows.append(revision.dual(r))
    return rows


def plan(kind, first, n):
    if kind == "screen":
        for i in (124021, 124094, 124125):
            yield i, "nominal", 0.16, "long"
            for v in (0.12, 0.16, 0.20):
                yield i, "nominal", v, "short"
        for i, w, v in [
            (624001, "mixLoad", 0.16),
            (624016, "randomAll", 0.12),
            (624031, "ankleMount-1", 0.16),
            (624058, "ankleMount-1", 0.20),
            (624136, "mixLoad", 0.12),
            (624144, "mixLoad", 0.16),
        ]:
            yield i, w, v, "short"
        choices = [
            "nominal",
            "mixLoad",
            "ankleMount-1",
            "ankleMount+1",
            "jitter",
            "RLegHot20",
            "lowSagFloor",
            "mixedFault",
            "randomAll",
            "LLegHot20",
        ]
        for i in range(first, first + n):
            w = choices[(i + i // 4) % len(choices)]
            for v in (0.12, 0.16, 0.20):
                yield i, w, v, "short"
    elif kind == "cycles":
        for i in range(first, first + n):
            yield i, "nominal", 0.0, "cycle"
    elif kind == "mixed":
        for i in range(first, first + n):
            for w in [
                "nominal",
                "ankleMount-1",
                "mixedFault",
                "mixLoad",
                "joint_mix",
                "jitter",
            ]:
                for v in (0.16, 0.2):
                    yield i, w, v, "short"
    else:
        raise ValueError(kind)


def run(out, group, kind, first, n, jobs):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    tasks = list(plan(kind, first, n))
    (root / "design.json").write_text(json.dumps(tasks))
    stats = defaultdict(Counter)
    t = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, b in enumerate(pool.map(evaluate, tasks)):
            for r in b:
                f.write(json.dumps(r) + "\n")
                for w in ("all", r["world"]):
                    a = stats[r["policy"] + "/" + w]
                    a["n"] += 1
                    a["pass"] += int(r["success"])
                    a["hard"] += int(bool(r["hard"]))
                    a.update(r["hard"] + r["errors"])
            if j % 32 == 0:
                deadline()
                print(j, len(tasks), round(time.monotonic() - t, 1), flush=True)
                f.flush()
    (root / "summary.json").write_text(json.dumps(stats, indent=1))


if __name__ == "__main__":
    run(*sys.argv[1:4], *map(int, sys.argv[4:]))
