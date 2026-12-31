"""Simulate the caller's no-write convention with the last target retained."""

import json
from pathlib import Path

import numpy as np

from . import direction, rise_search, roll_search
from .simulator import HERE


def source():
    body = (HERE / "rise.c").read_text().split("__declspec")[0]
    return (
        body.replace('#include "hold.h"', "")
        + "\n"
        + (HERE / "roll.h").read_text()
        + "\n"
        + (HERE / "guardian.h").read_text()
    )


def constants(front, left, back):
    p = np.zeros(272)
    for i, key in enumerate([front, left, back]):
        name, g = key.split("_")
        r = json.loads(
            (Path("runs") / name / "history.jsonl").read_text().splitlines()[int(g)]
        )
        assert r["side"] == ("front", "left", "back")[i]
        if i < 2:
            a = roll_search.pack(r["best"], r["period"])
            assert len(a) <= 76
            p[i * 76 : i * 76 + len(a)] = a
        else:
            p[152:] = rise_search.pack(r["best"], r["period"], wait=0)
    return p


def build():
    prelude = (
        (HERE / "hold.h")
        .read_text()
        .replace('#include "quiet.h"', (HERE / "quiet.h").read_text())
    )
    return direction.library(
        prelude
        + "\n"
        + source()
        + """
__declspec(dllexport) int control(const double*p,double*s,const double*o,double*u){
    int t=(int)s[300]++;
    int flags=(int)p[272+t];
    int status=detect(s,o,flags);
    if(!status){
        if(s[0]==NORMAL)hold(p+168,s+350,o,u);
        else status=get_up(p,s,o,u);
    }
    if(status)for(int i=0;i<14;i++)u[i]=o[34+i];
    s[512+t]=s[0];
    s[1024+t]=status;
    return 0;
}""",
        "guard",
    ).control


def run(sim, fn, p, seed, side, world="nominal", settled=True, flags=None):
    x, h = sim.pose(seed, side, n=500, world=world, settled=settled)
    if flags is None:
        flags = np.full(len(x), 127.0)
    assert len(flags) == 500
    y = sim.run(fn, x, np.r_[p, flags])
    return assess(y, h, sim.state)


def assess(y, h, s):
    tilt, _ = rise_search.angles(y)
    states = s[512 : 512 + len(y)]
    status = s[1024 : 1024 + len(y)]
    support = ((y[:, 7:9] >= 0.2).all(1)) & (y[:, 94] < 0.2)
    drift = float(
        np.linalg.norm(y[-50:, :2] - y[max(0, len(y) - 51), :2], axis=1).max()
    )
    mask = int(np.bitwise_or.reduce(y[:, 15].astype(int)))
    first = {
        str(int(k)): int(np.flatnonzero(states == k)[0]) for k in np.unique(states)
    }
    win = bool(
        len(y) == 500
        and not mask
        and tilt[-50:].max() < 8
        and support[-50:].all()
        and drift < 0.015
    )
    return {
        "success": win,
        "phase": int(s[0]),
        "reason": int(s[9]),
        "started": int(s[2]),
        "phase_ticks": first,
        "held": int((status > 0).sum()),
        "mask": mask,
        "n": len(y),
        "end_tilt": float(tilt[-50:].max()),
        "drift": drift,
        "double": float(support[-50:].mean()),
        "peak_speed": float(y[:, 95].max()),
        "body_force": float(y[:, 94].max()),
        "foot_force": float(y[:, 7:9].max()),
        "rms": float(np.sqrt(h[: len(y), 18:].mean(0)).max()),
        "jump": float(np.abs(np.diff(y[:, 64:78], axis=0)).max(initial=0)),
    }
