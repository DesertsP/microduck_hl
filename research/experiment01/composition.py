"""Compare transient command conditioning without changing any requested motion."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys
from . import joystick, vector, direction, risk_grid


def source():
    base = vector.source()
    k = "        v[48]=vx;v[49]=vy;v[50]=w;"
    assert base.count(k) == 1
    return base.replace(
        k,
        """
        /* Track lateral reversals and short diagonal manoeuvres. Hold a
           bounded boost after change of sign, remove it as stance changes. */
        if(vy*x[20]<-.0016)x[18]=p[54];
        if(vy*vy>.0016)x[20]=vy;
        if(x[18]>0.){
            vy*=1.+p[53]*x[18]/p[54];
            x[18]-=1.;
        }
        if(vx<-.04 && ay>.04 && ax+ay<.31)vy*=1.+p[52];
        /* At high positive speeds, limit the residual momentum before
           entering a turn, within the combined-demand envelope. */
        if(vx>.05 && ax+ay>.32 && aw>.55){
            vx*=p[55];vy*=p[56];w*=p[57];
        }
"""
        + k,
    ).replace(
        "    if(move && p[46]>0.)",
        "    if(!move){x[18]=0.;x[20]=0.;}\n    if(move && p[46]>0.)",
    )


def choose(label):
    key, variant = label.split("+")
    p = vector.choose(key)
    k = int(p[1])
    j = int(variant)
    p[k + 52 : k + 58] = [
        (0, 0, 0, 1, 1, 1),
        (0.15, 0.16, 20, 1, 1, 1),
        (0.24, 0.27, 30, 1, 1, 1),
        (0.20, 0.18, 26, 0.91, 1, 0.84),
        (0.18, 0.24, 32, 0.86, 0.94, 0.94),
        (0.10, 0.18, 28, 0.86, 1.04, 0.78),
        (0.22, 0.15, 30, 0.93, 0.95, 0.75),
        (0.14, 0.17, 26, 0.83, 0.97, 1.04),
    ][j]
    if j in (3, 5, 6):
        p[k + 21] = 0.085
    if j in (2, 4, 6, 7):
        p[k + 15] = 0.4
    return p


def designs(group):
    labels = group.split(",")
    if group == "boost":
        labels = [k + "+" + str(j) for k in ("11-1:3", "8-0:3") for j in range(8)]
    f = direction.library(source(), "compose").control
    return {k: (f, choose(k)) for k in labels}


def setup(group):
    joystick.sim = joystick.Bench()
    joystick.actor = designs(group)
    joystick.worlds = joystick.cases()


def grid(group):
    risk_grid.sim = risk_grid.Bench()
    risk_grid.policies = designs(group)


if __name__ == "__main__":
    if sys.argv[6] in ("grid", "free", "local"):
        risk_grid.init = grid
        risk_grid.run(*sys.argv[1:3], *map(int, sys.argv[3:6]), *sys.argv[6:])
    else:
        joystick.init = setup
        joystick.run(*sys.argv[1:3], *map(int, sys.argv[3:6]), *sys.argv[6:])
