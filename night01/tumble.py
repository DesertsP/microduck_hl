"""Pitch and rate feedback during the last part of a forward roll.
The 50-tick roll and pre/post handoff are unchanged. No privileged contact input.
"""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import direction, reach, skill_table, skills
from .evolve import Search
from .simulator import deadline


def source():
    code = reach.source()
    token = "    return bounded_motion(p,o,u);"
    assert code.count(token) == 1
    return code.replace(
        token,
        """
    /* Use gyro and gravity to adjust the final tuck and placement.
       The nominal final arc is -1.9 to -0.32 rad at 50Hz. */
    if(p[28]>0. && t>=33 && t<50){
        const double*v=p+(int)p[28];
        double x=(t-32.)/18.;
        double angle=-1.90+2.10*x-.52*x*x;
        double a=atan2(o[3],-o[5])-angle;
        double b=o[1]-(5.83-2.89*x);
        a=clip1(a,.40);b=clip1(b,3.0);
        double f=x*3.;
        int k=(int)f;
        if(k>2)k=2;
        f-=k;
        for(int j=0;j<5;j++){
            double prev=k?v[5*(k-1)+j]:0.;
            double bias=prev+f*(v[5*k+j]-prev);
            double correction=v[15+j]*a+v[20+j]*b;
            double z=bias+clip1(correction,.23)*x;
            u[j+2]+=z;
            if(j<3)u[11+j]-=z;
        }
    }
"""
        + token,
    )


def build():
    return direction.library(
        source()
        + """
API int action(const double*p,double*s,const double*o,double*u){
    int t=(int)s[100]++-50;
    return skill_tick(p,s,t,o,u);
}""",
        "tumble",
    ).action


def base(idx):
    return skill_table.gains("roulade", idx, 0.47, 1, 0.75, 15)


def make(p, v):
    a = np.r_[p, v]
    a[28] = len(p)
    a[6] = v[25]
    return a


def init(idx):
    global sim, fn, start
    sim = reach.Arena()
    fn = build()
    start = base(idx)


def evaluate(task):
    i, w, vs = task
    out = []
    for v in vs:
        _y, d = skills.evaluate(sim, fn, make(start, v), "roulade", i, w)
        if "effect" not in d:
            out.append([500, 0, 1, 180, 0, 0])
            continue
        tr = sim.trace
        pitch = np.degrees(np.unwrap(np.arctan2(-tr[:, 23], tr[:, 24])))
        err = abs(pitch[110:] - 360)
        miss = abs(pitch[106] - 360)
        z = tr[105:120, 26]
        loss = (
            0.16 * min(100, miss)
            + 0.14 * min(100, err.mean())
            + 0.07 * min(90, err.max())
            + 1.1 * abs(z).mean()
        )
        loss += (
            10 * len(d["errors"])
            + 32 * len(d["hard"])
            - 10 * d["success"]
            + 0.15 * d["foot_force"]
            + 0.18 * d["body_force"]
            + 0.07 * d["joint_speed"]
        )
        out.append(
            [
                loss,
                int(d["success"]),
                int(bool(d["hard"])),
                min(180, miss),
                d["foot_force"],
                d["body_force"],
            ]
        )
    return out


def run(name, idx, jobs, gens, seed):
    root = Path("runs") / name
    root.mkdir(exist_ok=False)
    center = np.r_[np.zeros(25), 15.0]
    width = np.r_[
        np.outer([0.45, 0.90, 1.25], [0.117, 0.17, 0.105, 0.16, 0.18]).ravel(),
        [0.24, 0.32, 0.26, 0.44, 0.4, 0.035, 0.04, 0.032, 0.045, 0.046, 4.0],
    ]
    lim = np.column_stack([center - 3.6 * width, center + 3.6 * width])
    lim[-1] = [5, 30]
    pop = Search(center, width, lim, seed)
    t = time.monotonic()
    total = 0
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(idx,)) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            n = 4 if g < 22 else 8 if g < 49 else 12 if g < 73 else 16
            vs = pop.propose(36)
            ids = list(range(586000 + 20 * g, 586000 + 20 * g + n))
            tasks = [(i, "nominal", b) for i in ids for b in np.split(vs, 9)]
            a = np.array(list(pool.map(evaluate, tasks))).reshape(n, 36, -1)
            loss = a[:, :, 0].mean(0) + 0.09 * a[:, :, 0].max(0)
            pop.update(loss)
            k = loss.argmin()
            total += 36 * n
            row = {
                "gen": g,
                "evals": total,
                "skill": "roulade",
                "idx": idx,
                "best": vs[k].tolist(),
                "loss": float(loss[k]),
                "seeds": ids,
                "metrics": a[:, k].mean(0).tolist(),
                "wins": int(a[:, :, 1].sum()),
                "seconds": time.monotonic() - t,
            }
            f.write(json.dumps(row) + "\n")
            f.flush()
            if g % 5 == 0:
                print(
                    g,
                    total,
                    row["wins"],
                    np.round(row["metrics"], 2),
                    round(row["seconds"], 1),
                    flush=True,
                )


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:]))
