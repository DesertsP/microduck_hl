"""Engage a shared inertial balance controller before the episodic handoff.
Active only in the last part of the requested motion, never extends its duration."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys

import numpy as np

from . import direction, extra_panels, place, rescue_tune, seating
from . import skill_panel as panel


def source():
    a = seating.source()
    hook = "    return bounded_motion(p,o,u);"
    assert a.count(hook) == 1
    return a.replace(
        hook,
        """
    if(p[29]==0. && p[30]>0. && t>=p[30] && t<p[0]){
        double x[52],v[14];
        for(int j=0;j<48;j++)x[j]=o[j];
        x[3]+=clip1(o[1]*p[24],.05);
        x[4]-=clip1(o[0]*p[24],.05);
        x[5]+=1.;
        x[48]=x[49]=x[50]=0.;
        x[51]=1.;
        linear(p+(int)p[31],0,x,v);
        double w=(t+1.-p[30])/p[26];
        if(w>1.)w=1.;
        w*=p[25];
        for(int j=0;j<14;j++){
            double d=v[j]-u[j];
            double next=clip1(d,p[27]);
            u[j]+=w*next;
        }
    }
"""
        + hook,
    )


def build():
    return direction.library(
        source()
        + """
API int action(const double*p,double*s,const double*o,double*u){
    int t=(int)s[100]++-50;
    return skill_tick(p,s,t,o,u);
}""",
        "catch",
    ).action


def episode(name, label):
    if name.startswith("kick") and label.startswith("place"):
        d, g = label.split("_")
        return place.params(name, place.hist(d, int(g)))
    if name == "sitstand":
        return seating.params(label)
    return extra_panels.resolve(name, label)


def params(name, label):
    key, *ext = label.split(":")
    p = episode(name, key)
    if not ext:
        return p
    i, j = map(int, ext)
    q = direction.params(i, brake=0)
    c = rescue_tune.extra(q, i, 1)
    left, blend, weight, cap, tau = [
        (16, 8, 1, 0.65, 0.012),
        (14, 6, 1, 0.65, 0),
        (11, 6, 0.9, 0.65, 0.012),
        (8, 4, 1, 0.65, 0.012),
        (14, 6, 0.65, 0.46, 0.008),
        (10, 4, 0.68, 0.44, 0.008),
        (13, 5, 1, 0.34, 0.012),
        (17, 6, 1, 0.45, 0.003),
    ][j]
    if name == "roulade":
        left = round(left * 0.6)
    p[24:28] = tau, weight, blend, cap
    p[30:32] = p[0] - left, len(p)
    return np.r_[p, c]


def init(group):
    panel.sim = panel.Arena()
    f = build()
    panel.actors = {}
    for name in ("kick_left", "kick_right", "roulade"):
        key = "somer01_51" if name == "roulade" else "place01_80"
        labels = [key] + [f"{key}:{i}:{j}" for i in (8, 11) for j in range(8)]
        panel.actors[name] = {k: (f, params(name, k)) for k in labels}


if __name__ == "__main__":
    panel.init = init
    panel.trial = extra_panels.trial
    panel.run(*sys.argv[1:3], *map(int, sys.argv[3:]))
