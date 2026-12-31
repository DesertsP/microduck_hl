"""Factorial kick entry/exit tests. Never reset the robot or raw target history."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json, sys, time
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
import mujoco as mj
from . import direction, skill_models, skills, score
from .arena import Arena
from .simulator import deadline


def inject(text):
    trigger = "p[30]>0. && t>=p[30] && t<p[0]"
    weight = "        w*=p[25];"
    assert text.count(trigger) == text.count(weight) == 1
    return text.replace(trigger, "p[30]>0. && t>=p[30] && t<p[0]+p[2]").replace(
        weight,
        weight
        + """
        if(t>=p[0]){
            double a=(p[0]+p[2]-t)/p[7];
            if(a>1.)a=1.;
            w*=a*a*(3.-2.*a);
        }""",
    )


def params(p, key):
    if key == 0:
        return
    p[2], p[7], w, tau = [
        (0, 1, 0, 0),
        (12, 8, 0, 0),
        (30, 16, 0, 0),
        (60, 24, 0, 0),
        (90, 40, 0, 0),
        (55, 27, 1, 0.009),
        (36, 20, 0.68, 0.008),
        (90, 24, 1, 0.013),
        (18, 16, 0.6, 0.012),
        (50, 30, 0.8, 0.016),
    ][key]
    if w:
        p[25] = w
        p[24] = tau


BRIDGE = """
API int series(const double*p,double*s,const double*o,double*u){
    int t=(int)s[4095];
    int a=(int)p[3],prior=a/10,slot=a-prior*10;
    int status=0;
    if(t<prior-350)status=duck_step(p,s,o,u,31);
    else {
        int k=t<prior?1:slot;
        if(t==prior || t==prior-350){
            if(s[0]!=NORMAL || o[5]>-.97 || (t==prior && prior>=350 && !duck_finished(s)))return 1;
            if(o[0]*o[0]+o[1]*o[1]+o[2]*o[2]>.49)return 1;
            duck_reset(s);
        }
        status=duck_action(p,s,o,u,223,k);
    }
    s[4095]=t+1;
    return status;
}
"""


def init(folder, variants):
    global sim, f, packet, keys
    sim = Arena()
    root = Path(folder)
    packet = np.fromfile(root / "constants.bin", dtype="<f8")
    f = direction.library(
        inject((root / "controller.c").read_text()) + BRIDGE, "kexit"
    ).series
    keys = list(map(int, variants.split(",")))
    for a in [0, 350, 650]:
        skill_models.DURATION["pre" + str(a)] = a + 25


def trial(arg):
    i, prior, ball, side, world = arg
    rows = []
    slot = 5 if side == "kick_left" else 6
    entry = int(packet[int(packet[5]) + slot - 1])
    base = packet[entry : entry + 32].copy()
    # Encode the exact lead-in separately: two lead-ins end at a half-second index.
    packet[3] = prior * 10 + slot
    for key in keys:
        packet[entry : entry + 32] = base
        params(packet[entry : entry + 32], key)
        x, h = sim.prepare(i, "pre" + str(prior), world)
        if prior == 650:
            x[50:200, 0] = 0.16
        if prior:
            x[prior - 300 : prior - 200, 0] = 1.0
        if ball:
            dx, dy = np.random.default_rng([i, 3218]).uniform(-0.01, 0.01, 2)
            sim.d.qpos[35:38] = [
                (0.36 if prior == 650 else 0.082) + dx,
                (0.043 + dy) * (1 if slot == 5 else -1),
                0.035,
            ]
            mj.mj_forward(sim.m, sim.d)
        y = sim.run(f, x, packet)
        m = len(y)
        bad = int(np.bitwise_or.reduce(y[:, 15].astype(int)))
        if int(y[-1, 15]) & 16:
            m -= 1
        tr = sim.trace[:m]
        th = score.angles(y[:m])[0]
        t = prior + 50
        fall = np.flatnonzero(th > 45.0)
        hard = []
        if bad & 1:
            hard.append("limit")
        if bad & 14:
            hard.append("solver")
        if bad & 16:
            hard.append("inhibit")
        if len(fall):
            hard.append("fall")
        if tr[prior:, 14].max(initial=0) > 0.2:
            hard.append("support")
        errors = []
        if m != prior + 175:
            errors.append("truncated")
        if (
            m < prior + 175
            or th[-25:].max() >= 8
            or y[m - 25 : m, 7:9].min() < 0.2
            or np.linalg.norm(y[m - 25 : m, :2] - y[m - 26, :2], axis=1).max() > 0.015
        ):
            errors.append("balance")
        speed = np.linalg.norm(tr[:, 3:5], axis=1)
        j = int(speed.argmax())
        angle = float(np.degrees(np.arctan2(tr[j, 4], tr[j, 3])))
        hits = np.flatnonzero(tr[:, 9 + slot - 5] > 0.002)
        effective = bool(
            len(hits)
            and t <= hits[0] <= j
            and speed[j] >= 0.3
            and abs(angle) <= 30
            and tr[-1, 0] - tr[0, 0] >= 0.12
        )
        rows.append(
            dict(
                seed=i,
                label=str(key),
                world=world,
                prior=prior,
                side=side,
                ball=ball,
                hard=hard,
                errors=errors,
                success=not (hard or errors),
                ticks=m,
                effective=effective,
                first_hit=int(hits[0]) if len(hits) else None,
                speed=float(speed[j]),
                angle=angle,
                peak=float(th.max()),
                fall=int(fall[0]) if len(fall) else None,
                jump=float(np.abs(np.diff(y[:m, 64:78], axis=0)).max(initial=0)),
                transfer=float(th[t + 25 :].max(initial=0)),
                at=float(th[t]) if m > t else None,
            )
        )
    packet[entry : entry + 32] = base
    return rows


def run(out, folder, variants, first, n, jobs, levels):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    z = defaultdict(Counter)
    t = time.monotonic()
    cases = [
        (i, prior, b, "kick_left" if (i + i // 4) % 2 else "kick_right", "nominal")
        for i in range(first, first + n)
        for prior in map(int, levels.split(","))
        for b in (False, True)
    ]
    with (
        ProcessPoolExecutor(
            jobs, initializer=init, initargs=(folder, variants)
        ) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, b in enumerate(pool.map(trial, cases)):
            for r in b:
                f.write(json.dumps(r) + "\n")
                a = z[f"{r['prior']}/{int(r['ball'])}/{r['label']}"]
                a["n"] += 1
                a["pass"] += int(r["success"])
                a["effect"] += int(r["effective"])
                a.update(r["hard"] + r["errors"])
            if j % 32 == 0:
                deadline()
                print(j, len(cases), round(time.monotonic() - t, 1), flush=True)
                f.flush()
    (root / "summary.json").write_text(json.dumps(z, indent=1))


if __name__ == "__main__":
    run(*sys.argv[1:4], *map(int, sys.argv[4:7]), sys.argv[7])
