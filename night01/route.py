"""Offline target-level router. Compare handover while retaining raw, filter,
motor delay, supply, noise and rigid-body states across both switches.
This is not an execution of robotd or a replacement for the locked test."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import ctypes as ct
import json, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
from . import extra_panels, skills, skill_panel, skill_models
from .arena import Arena
from .simulator import Controller, callback, deadline

NAMES = ("sitstand", "kick_left", "kick_right", "ground_pick", "roulade")


def init(group):
    global sim, actors, walk, plans
    sim = Arena()
    walk = callback(skill_models.model("walk"))
    f = skills.build()
    actors = {
        n: (skills.reference(n, f), callback(skill_models.model(n)), skills.base(n))
        for n in NAMES
    }
    plans = group.split(",")


def events(y, name, j):
    th = skills.angles(y)[0]
    phases = [
        ("before", 0, 50),
        ("skill", 50, j),
        ("switch", j, j + 1),
        ("after", j + 1, len(y)),
    ]
    delta = np.abs(y[:, 64:78] - y[:, 78:92])
    e = {}
    for k in range(14):
        d = delta[:, k]
        b = d > 1e-7
        if b.any():
            e[str(k)] = [
                float(d.max()),
                int(b.sum()),
                int(b.argmax()),
                skills.streak(b),
            ]
    r = {
        "j": j,
        "violations": e,
        "phase_peak": {k: float(th[l:h].max(initial=0)) for k, l, h in phases},
    }
    for deg in (10, 30, 45):
        idx = np.flatnonzero(th > deg)
        t = int(idx[0]) if len(idx) else None
        r["t" + str(deg)] = t
        r["p" + str(deg)] = next(
            (k for k, l, h in phases if t is not None and l <= t < h), None
        )
    for k, i in (("in", 50), ("out", j)):
        if len(y) > i:
            r[k] = {
                "omega": y[i, 16:19].tolist(),
                "prior_raw": y[i - 1, 50:64].tolist(),
                "step": float(np.max(abs(y[i, 64:78] - y[i - 1, 64:78]))),
                "tilt": float(th[i]),
            }
    return r


def one(arg):
    seed, name, world = arg
    hold, ref, p = actors[name]
    rows = []
    for variant in plans:
        if variant in ("long", "raw", "adapt_raw") and name != "sitstand":
            continue
        x, h = sim.prepare(seed, name, world)
        n = skills.DURATION[name]
        c = sim.c
        t = 0
        adapt = variant in ("adapt", "adapt_raw")
        voltage = 7.4 / min(9.5, max(6.0, c.voltage)) if adapt else 1.0
        j = 50 + n
        if name == "sitstand" and variant not in ("hold", "long"):
            j -= 50

        @Controller
        def routed(ptr, s, o, u):
            nonlocal t
            active = 50 <= t < j
            t += 1
            c.scale = voltage
            if active and (name != "sitstand" or variant in ("adapt_raw", "raw")):
                c.head = c.legs = 1.0
            else:
                c.head, c.legs = 0.5, 0.7
            return (ref if active else walk)(ptr, s, o, u)

        y = sim.run(hold if variant == "hold" else routed, x, p)
        r = extra_panels.more(sim, name, y, skills.metrics(sim, name, y, h))
        r.update(events(y, name, j))
        r.update(
            seed=seed,
            skill=name,
            label=variant,
            world=world,
            profile="route",
            scale=voltage,
        )
        rows.append(r)
    return rows


def run(out, group, first, n, jobs):
    base = Path("runs") / out
    base.mkdir(exist_ok=False)
    cases = [(i, name, "nominal") for i in range(first, first + n) for name in NAMES]
    rows = []
    t = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (base / "stats.jsonl").open("x") as f,
    ):
        for j, batch in enumerate(pool.map(one, cases)):
            for r in batch:
                f.write(json.dumps(r) + "\n")
            rows.extend(batch)
            if j % 64 == 0:
                deadline()
                f.flush()
                print(j, len(cases), round(time.monotonic() - t, 1), flush=True)
    (base / "summary.json").write_text(
        json.dumps(skill_panel.summarize(rows), indent=1)
    )


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:]))
