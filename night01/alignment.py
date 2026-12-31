"""Low-rate upright-start hypotheses. Test genuine initial tilt as a counterexample.
Protect on the original observations. Do not use a simulator offset in the policy."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys
import numpy as np
import mujoco as mj
from . import vector, transfer as t, direction


def inject(src):
    token = "        int steering=fabs(o[49])"
    assert src.count(token) == 1
    return src.replace(
        "s[591]>=100. && p[2]>.5", "s[591]>=100. && p[2]>.5 && p[2]<2."
    ).replace(
        token,
        """
        double adj[61];
        double*e=s+680;
        if(p[2]>=10.){
            if(!e[0]){
                e[0]=1.;
                double omega=o[0]*o[0]+o[1]*o[1]+o[2]*o[2];
                double home=0.;
                for(int i=0;i<14;i++)home+=o[6+i]*o[6+i];
                double mag=sqrt(o[3]*o[3]+o[4]*o[4]);
                if(omega<.0324 && home<.032 && o[5]<-.95 && mag<.165){
                    double deadzone=p[2]==11.?0.:p[2]==12.?.019:.033;
                    double gain=p[2]==13.?.72:1.;
                    if(mag>deadzone){
                        double w=gain*(mag-deadzone)/mag;
                        e[1]=clip1(w*o[3],.083);e[2]=clip1(w*o[4],.083);
                    }
                }
            }
            if(e[1] || e[2]){
                for(int i=0;i<61;i++)adj[i]=o[i];
                adj[3]-=e[1];adj[4]-=e[2];
                adj[5]-=e[1]*adj[3]+e[2]*adj[4]+.5*(e[1]*e[1]+e[2]*e[2]);
                o=adj;
            }
        }
"""
        + token,
    )


def init(group):
    original_init("8-0:5")
    t.worlds.update({name: {} for name in ("tilt", "tilt3", "tiltIMU")})
    t.actors = {}
    f = direction.library(inject(vector.source()), "align").control
    for k in group.split(","):
        for j in (0, 11, 12, 13, 14):
            p = vector.choose(k)
            p[2] = j
            t.actors[k + "@" + str(j)] = (f, p)
    t.setup = setup


original_init = t.init
original = t.setup


def setup(s, i, spec, k, x):
    h = original(s, i, spec, "imu6" if k == "tiltIMU" else k, x)
    if k.startswith("tilt"):
        yaw = np.random.default_rng([i, 17809]).uniform(0, 2 * np.pi)
        a = np.deg2rad(3 if k == "tilt3" else 6) * 0.5
        s.d.qpos[3:7] = [
            np.cos(a),
            np.cos(yaw) * np.sin(a),
            np.sin(yaw) * np.sin(a),
            0.0,
        ]
        mj.mj_forward(s.m, s.d)
    return h


if __name__ == "__main__":
    t.SCENES["orient"] = "nominal imu6 tilt3 tilt tiltIMU mixLoad ankleMount-1"
    t.init = init
    t.run(*sys.argv[1:4], *map(int, sys.argv[4:]))
