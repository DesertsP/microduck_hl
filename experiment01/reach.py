"""Track a controlled bow using a static foot-geometry model, with attitude feedback."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import direction, skill_table, skills
from . import kinematics as ik
from .arena import Arena
from .evolve import Search
from .score import angles
from .simulator import deadline


def source():
    code = skill_table.source()
    needle = "    postural_trim(p,o,a);"
    assert code.count(needle) == 1
    return code.replace(
        needle,
        """
    if(p[23]>.5){
        double v[61];
        for(int i=0;i<61;i++)v[i]=o[i];
        double q=(t+1.-p[25])/p[26];
        double r=(p[27]-t+p[25])/p[26];
        if(q>r)q=r;
        if(q>1.)q=1.;if(q<0.)q=0.;
        v[3]-=p[24]*q;
        postural_trim(p,v,a);
    }else postural_trim(p,o,a);
""",
    )


def build():
    return direction.library(
        source()
        + """
API int action(const double*p,double*s,const double*o,double*u){
    int t=(int)s[100]++-50;
    return skill_tick(p,s,t,o,u);
}""",
        "bow",
    ).action


def initial():
    g = ik.FootPose()
    p = skills.base("ground_pick", 14)
    p[8:18] = [-0.14, 0.065, 0.05, 0, 1.10, 0.11, 0.4, -0.05, -0.30, -0.12]
    p[18] = 0.09
    p[23:28] = 1, 0.27, 2.0, 50.0, 120.0
    z = p[64:].reshape(-1, 14)
    for j in range(1, 15):
        q = max(0, min(1, j / 5, (12 - j) / 5))
        z[j - 1] = g.pose(0.011 * q, 0.27 * q, -1.69 * q, 0.007 * q, -0.22 * q)
    return p


def parameters(start, v):
    p = start.copy()
    p[8:18] += v[:10]
    p[24:26] += v[10:12]
    z = p[64:].reshape(-1, 14)
    for j in range(1, 15):
        w = max(0, min(1, j / 5, (12 - j) / 5))
        z[j - 1, :7] += w * v[12:19] + 4 * w * (1 - w) * v[19:26]
        z[j - 1, 9:] = -z[j - 1, :5]
    return p


def init():
    global sim, fn
    sim = Arena()
    fn = build()


def measure(args):
    i, world, ps = args
    out = []
    for p in ps:
        y, r = skills.evaluate(sim, fn, p, "ground_pick", i, world)
        if "effect" not in r:
            out.append([900, 0, 1, 180, 0, 0])
            continue
        h = sim.trace[:, 8]
        x = sim.trace[:, 6] - y[:, 0]
        ok = (h < 0.045) & (x > 0.055)
        reach = skills.streak(ok)
        z = float(np.min(h[50:190]))
        peak = r["tilt"]
        a = angles(y)[0]
        loss = (
            800 * abs(z - 0.029)
            + 0.45 * peak
            + 15 * len(r["hard"])
            + 5 * len(r["errors"])
            + 0.35 * a[-25:].max()
            + 0.13 * a[165:200].mean()
        )
        loss += (
            0.17 * max(r["body_force"] - 2, 0)
            + 0.11 * max(0, 20 - reach)
            + 110 * r["slip"]
            + 500 * r["effect"]["miss"]
            + 3 * r["rms"]
        )
        loss -= 30 * r["success"]
        out.append([loss, int(r["success"]), int(bool(r["hard"])), peak, z, reach])
    return out


def run(name, jobs, gens, seed):
    root = Path("runs") / name
    root.mkdir(exist_ok=False)
    p = initial()
    (root / "design.json").write_text(json.dumps(p.tolist()))
    width = np.array(
        [
            0.24,
            0.025,
            0.21,
            0.02,
            0.36,
            0.027,
            0.16,
            0.021,
            0.30,
            0.04,
            0.035,
            1.5,
            0.025,
            0.033,
            0.08,
            0.074,
            0.061,
            0.064,
            0.11,
            0.022,
            0.026,
            0.05,
            0.05,
            0.05,
            0.07,
            0.12,
        ]
    )
    solver = Search(
        np.zeros(len(width)), width, np.column_stack([-3 * width, 3 * width]), seed
    )
    start = time.monotonic()
    total = 0
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            m = 2 if g < 15 else 5 if g < 34 else 8 if g < 56 else 12
            z = solver.propose(36)
            ps = np.array([parameters(p, v) for v in z])
            ids = list(range(551000 + 16 * g, 551000 + 16 * g + m))
            worlds = ["nominal"] * m
            if g > 40:
                for j in range(2, m, 3):
                    worlds[j] = [
                        "lowSagFloor",
                        "ankleMount+1",
                        "ankleMount-1",
                        "LLegWeak",
                        "RLegWeak",
                        "jitter",
                        "warm10",
                    ][(j + g) % 7]
            tasks = [
                (i, w, b)
                for i, w in zip(ids, worlds, strict=True)
                for b in np.split(ps, 12)
            ]
            a = np.array(list(pool.map(measure, tasks))).reshape(m, 36, -1)
            total += 36 * m
            loss = a[:, :, 0].mean(0) + 0.13 * a[:, :, 0].max(0)
            solver.update(loss)
            k = loss.argmin()
            row = {
                "gen": g,
                "skill": "ground_pick",
                "best": ps[k].tolist(),
                "loss": float(loss[k]),
                "metrics": a[:, k].mean(0).tolist(),
                "wins": int(a[:, :, 1].sum()),
                "evals": total,
                "seconds": time.monotonic() - start,
                "seeds": ids,
                "worlds": worlds,
            }
            f.write(json.dumps(row) + "\n")
            f.flush()
            if g % 5 == 0:
                print(g, total, np.round(row["metrics"], 3), row["wins"], flush=True)


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:]))
