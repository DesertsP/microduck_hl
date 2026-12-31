"""Build a sensor-conditioned skill, preserving the same benchmark transition."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys
from pathlib import Path

import numpy as np

from . import direction, moves, skill_panel, skills
from .simulator import HERE


def source():
    source = skills.source()
    needle = "static int skill_tick("
    assert source.count(needle) == 1
    source = source.replace(needle, (HERE / "episodic.h").read_text() + "\n" + needle)
    return source.replace(
        "if(t>=0 && t<(int)p[0])primitive(p,s,t,o,u);",
        "if(t>=0 && t<(int)p[0] && p[20]>0.)region_motion(p,s,t,o,u);\n    else if(t>=0 && t<(int)p[0])primitive(p,s,t,o,u);",
    )


def build():
    return direction.library(
        source()
        + """
API int action(const double*p,double*s,const double*o,double*u){
    int t=(int)s[100]++-50;
    return skill_tick(p,s,t,o,u);
}""",
        "skilltable",
    ).action


def gains(name, i, cap=0.27, scale=1.0, carry=0.0, blend=18):
    p = skills.base(name, 0)
    a = np.load(Path("runs") / ("gains01" + name) / f"m{i}.npz")
    g = a["gains"]
    p[20] = {"sitstand": 1.0, "ground_pick": 2.0}.get(name, 3.0)
    p[21:23] = scale, carry
    p[3] = cap
    p[6] = blend
    return np.r_[
        p, len(g), np.zeros(95), a["scales"], g[:, :52].ravel(), g[:, 52:].ravel()
    ]


def panel(group):
    if group == "tables":
        out = {}
        for name in ["sitstand", "ground_pick", "roulade", "kick_left", "kick_right"]:
            out[name] = {}
            for i in range(4):
                for j, (cap, scale, carry, blend) in enumerate(
                    [
                        (0.21, 1, 0, 18),
                        (0.36, 1, 0, 18),
                        (0.47, 1, 0.75, 15),
                        (0.24, 0.92, 0, 10),
                        (0.34, 1, 0.4, 7),
                        (0.38, 1.06, 0, 22),
                    ]
                ):
                    out[name][f"{i}-{j}"] = gains(name, i, cap, scale, carry, blend)
        return out
    return moves.panel(group)


def init(group):
    skill_panel.sim = skill_panel.Arena()
    f = build()
    skill_panel.actors = {
        name: {key: (f, p) for key, p in z.items()} for name, z in panel(group).items()
    }


if __name__ == "__main__":
    skill_panel.init = init
    skill_panel.run(*sys.argv[1:3], *map(int, sys.argv[3:]))
