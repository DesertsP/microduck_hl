"""Coupled speed envelope for transitions from fast straight to steer.
Never changes the command in the scoring trace, nor pure straight control."""

import sys

from . import direction, joystick, motion_tune, rescue_tune


def source():
    a = rescue_tune.source()
    key = "    int status=steer(p,s,v,u);"
    assert a.count(key) == 1
    return a.replace(
        key,
        """
    if(move && p[46]>0.){
        double vx=v[48],vy=v[49],w=v[50];
        double ax=fabs(vx),ay=fabs(vy),aw=fabs(w);
        /* Maintain small reverse starts within the operating range. */
        if(vx<-.035 && ax<.145 && ay<.04){
            double f=1.-ax/.145;
            vx-=p[49]*f;
        }
        if(ay>.035 && ay<.16)vy*=1.+p[50]*(.16-ay)/.12;
        /* Reserve leg stroke for each component of a combined command.
           Avoid simultaneous saturation of the forward, lateral and yaw axes. */
        double m=sqrt(vx*vx+vy*vy);
        double a=m>p[46]?p[46]/m:1.;
        if(ax>.045 && ay>.045 && aw>.34){
            double load=ax+ay+.075*aw;
            if(load>p[47]){
                double r=p[47]/load;
                if(r<a)a=r;
            }
        }
        if(a<1.){
            x[17]+=1.;
            double correction=1.-a;
            if(vx>0.)vx*=1.-correction*p[48];
            else vx*=a;
            vy*=1.-correction*(2.-p[48]);
            w*=1.-correction*p[51];
        }
        v[48]=vx;v[49]=vy;v[50]=w;
    }
"""
        + key,
    )


def build():
    return direction.library(source(), "vector").control


def choose(key):
    a, j = key.split(":")
    p = motion_tune.choose(a)
    k = int(p[1])
    cfg = [
        (0, 0, 0, 0, 0, 0, 0.072),
        (0.232, 0.37, 1.0, 0.0, 0.0, 0.65, 0.072),
        (0.213, 0.36, 1.48, 0.0, 0.0, 0.82, 0.072),
        (0.239, 0.39, 1.50, 0.060, 0.17, 0.75, 0.060),
        (0.228, 0.36, 1.3, 0.075, 0.20, 0.45, 0.09),
        (0.210, 0.35, 1.4, 0.065, 0.14, 0.90, 0.042),
        (0.232, 0.39, 1.22, 0.060, 0.14, 1.1, 0.10),
        (0.218, 0.355, 1.42, 0.05, 0.2, 0.7, 0.066),
    ][int(j)]
    p[k + 46 : k + 52] = cfg[:6]
    if int(j):
        p[k + 21] = cfg[6]
    return p


def designs(group):
    labels = group.split(",")
    if group == "envelope":
        labels = [f"{i}:{j}" for i in ["8-0", "11-1"] for j in range(8)]
    f = build()
    return {k: (f, choose(k)) for k in labels}


def init(group):
    joystick.sim = joystick.Bench()
    joystick.actor = designs(group)
    joystick.worlds = joystick.cases()


if __name__ == "__main__":
    joystick.init = init
    joystick.run(*sys.argv[1:3], *map(int, sys.argv[3:6]), *sys.argv[6:])
