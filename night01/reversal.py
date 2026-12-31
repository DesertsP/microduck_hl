"""Finite transient shaping for coupled turns. No changes to timing or desired motion.
Screen on abrupt reversal, nearby delay worlds, mirrors and unseen machines."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
from pathlib import Path
import sys
from . import direction,frozen,regress,transfer

def inject(code):
    token="        v[48]=vx;v[49]=vy;v[50]=w;"
    assert code.count(token)==1
    return code.replace(token,"""
        /* Steering metadata p[58:64]. x[21:24] stores transient counters,
           relative to s+104. Braking helper state fits in 128 doubles. */
        if(p[58]>0.){
            if(x[0]<=1.)x[21]=0.;
            if(s[20]>.5 && vx<-.045 && s[23]>.055 && x[21]<=0.)x[21]=p[58];
            if(x[21]>0.){
                double f=bound(x[21]/p[58],0.,1.);
                f*=1.-p[62]+p[62]*risk;
                vx*=1.-p[59]*f;
                vy*=1.-p[60]*f;
                w*=1.-p[61]*f;
                x[21]-=1.;
            }
            /* Optional low slew at the start of large angular reversals. */
            if(p[63]>0. && s[20]>.5 && fabs(w-s[25])>.15){
                w=s[25]+clip1(w-s[25],p[63]);
            }
        }
"""+token)


def settings():
    return [
        (0,0,0,0,0,0),
        (26,.48,.20,.15,0,0),
        (33,.68,.12,.12,0,0),
        (44,.55,.35,.25,0,0),
        (50,.55,.10,.65,0,0),
        (28,.10,.55,.60,0,0),
        (35,.40,.10,-.10,0,0),
        (55,.72,.08,.26,.65,0),
        (35,.78,.24,.45,.25,0),
        (40,.64,.18,.34,0,.145),
        (30,.40,.10,.32,.3,.084),
        (50,.45,.28,.62,.28,.115),
        (30,0,0,0,0,.104),
        (36,.62,.35,.10,0,.06),
    ]


def init(packages):
    root,ids=packages.split(":")
    transfer.init("11-1:5")
    regress.s=transfer.sim
    lib,data=frozen.open_package(Path(root))
    f=direction.library(inject((Path(root)/"controller.c").read_text()),"reverse").control
    k=int(data[1])
    assert not data[k+58:k+64].any()
    regress.actors={}
    for i in range(len(settings())) if ids=="all" else list(map(int,ids.split(","))):
        a=data.copy()
        a[k+58:k+64]=settings()[i]
        regress.actors[str(i)]=(f,a)


def suite(which,first,n):
    if which=="focus":
        for i in (674075,674099,674105,674118,674167,674239,674285,674291):
            for w in ("nominal","jitter","mixedFault","LAnkleLag10","RAnkleLag10"):
                for flip in (True,False):
                    yield i,"blend",w,0,flip,"local"
    for i in range(first,first+n):
        for flip in (True,False):
            yield i,"blend","nominal",0,flip,"general"
            yield i,"blend",("mixLoad","ankleMount-1","mixedFault","jitter","lowSagFloor","LLegHot20","joint_mix")[(i+int(flip))%7],0,flip,"extreme"
        if which=="wide" or i%4==1:
            for d in ("broad","rapid","reverse","axes"):
                yield i,d,"nominal",0,False,"continuous"
                if which=="wide":
                    yield i,d,("mixLoad","jitter","ankleMount+1","joint_mix","mixedFault")[(i+len(d))%5],0,False,"compound"

if __name__=="__main__":
    regress.init=init
    regress.suite=suite
    regress.run(*sys.argv[1:4],*map(int,sys.argv[4:]))
