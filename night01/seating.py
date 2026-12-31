"""Control the stand-up transfer from a genuinely supported seated posture.
Development panel also tests early return to the same quiet stance before release.
"""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys

from . import direction
from . import extra_panels as extra
from . import skill_panel as panel


def source():
    a = extra.tumble.source()
    hook = "    return bounded_motion(p,o,u);"
    assert a.count(hook) == 1
    return a.replace(
        hook,
        """
    if(p[29]>0. && t>=0 && t<(int)p[0]){
        if(t<100 && p[30]>0.){
            for(int j=0;j<14;j++){
                double d=u[j]-o[34+j];
                double reset=clip1(d,p[30]);
                u[j]=o[34+j]+reset;
            }
        }
        if(t>=(int)p[29]){
            double b[14];
            double *s0=s+184;
            if(s0[4]<1.)s0[4]=40.;
            hold(p+32,s0,o,b);
            double g=(t+1.-p[29])/p[31];
            if(g>1.)g=1.;
            g=g*g*(3.-2.*g);
            for(int j=0;j<14;j++)u[j]+=g*(b[j]-u[j]);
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
        "seating",
    ).action


def params(key):
    if not key.startswith("step"):
        return extra.resolve("sitstand", key)
    a, b, c = map(int, key[4:].split("_"))
    p = extra.resolve("sitstand", ["load0-2", "load3-2", "tab2-2"][a])
    p[29:32] = (
        [119.0, 128.0, 141.0, 164.0][b],
        [0.0, 0.21, 0.14][c],
        [23.0, 30.0, 34.0, 32.0][b],
    )
    return p


def init(group):
    panel.sim = panel.Arena()
    f = build()
    keys = ["load0-2", "load3-2", "tab2-2"]
    keys += [f"step{a}_{b}_{c}" for a in range(3) for b in range(4) for c in range(3)]
    panel.actors = {"sitstand": {k: (f, params(k)) for k in keys}}


if __name__ == "__main__":
    panel.init = init
    panel.trial = extra.trial
    panel.run(*sys.argv[1:3], *map(int, sys.argv[3:]))
