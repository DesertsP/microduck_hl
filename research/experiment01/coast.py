"""Compare braking sensitivity to first observations and corrected feedback region sets."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys
from pathlib import Path
import numpy as np
from . import decelerate as decel, composition, direction, transfer


def source(src):
    src = decel.inject(src)
    k = "                    if(t>50.)"
    assert src.count(k) == 1
    return src.replace(
        k,
        """
                    if(mode>=12){
                        if(t==1.){
                            double phase=fabs(o[9]+o[18]);
                            double motion=fabs(o[23]+o[32]);
                            s[720]=bound(phase*2.8,0.,1.);
                            s[721]=bound(motion*.13,0.,1.);
                            s[722]=bound(fabs(o[1])*.63,0.,1.);
                            s[723]=bound(fabs(o[3]+.045*o[1])*16.,0.,1.);
                            s[724]=bound(fabs(o[4]-.045*o[0])*15.,0.,1.);
                            s[725]=0.;
                        }
                        double f=s[720];
                        if(mode==13)f=1.-s[720];
                        if(mode==14)f=s[721];
                        if(mode==15)f=1.-s[721];
                        if(mode==16)f=s[722];
                        if(mode==17)f=s[723];
                        if(mode==18)f=s[724];
                        if(mode==19)f=.5*(s[721]+s[720]);
                        if(mode==20)f=.5*(s[722]+s[723]);
                        if(mode==21)f=.05;
                        if(mode==22)f=.16;
                        if(mode==23)f=.32;
                        if(risk>s[725])s[725]=risk;
                        if(f<s[725])f=s[725];
                        weight=.08+.92*f;
                    }
"""
        + k,
    )


def gains(key):
    a = np.load(Path("runs/localstop01") / (key + ".npz"))
    g = a["idle"]
    return np.r_[
        0.0, len(g), np.zeros(94), a["scales"], g[:, :52].ravel(), g[:, 52:].ravel()
    ]


def choose(label, mode, choice):
    p = composition.choose(label)
    p[2] = -int(mode)
    if choice != "orig":
        k = int(p[1])
        off = k + int(p[k + 42])
        p = np.r_[p[:off], gains(choice)]
    return p


def init(group):
    transfer.init("11-1:5")
    decel.sim = transfer.sim
    decel.actors = {}
    f = direction.library(source(composition.source()), "coast").control
    modes = [0, 1, 2, 3, 10, *range(12, 24)]
    maps = ["orig"]
    if group == "local":
        maps += ["joint" + str(j) for j in range(4)] + [
            "stop" + str(j) for j in range(4)
        ]
        modes = [1, 10, 17]
    for a in maps:
        for m in modes:
            decel.actors[a + "_" + str(m)] = (f, choose("11-1:3+3", m, a))


if __name__ == "__main__":
    decel.init = init
    decel.run(*sys.argv[1:4], *map(int, sys.argv[4:]))
