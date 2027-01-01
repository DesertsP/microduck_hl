"""P33 and Q33 test inertia history and command transitions on development cases.
The controller has no input encoding terrain, simulator time, seeds or outcomes.
"""
from . import competition as c
from .a_wave import versions as original
from .ab_history import guard
import argparse

MEMORY="""    /* After a large sway, avoid initiating a competing transfer during
       the same unstable passage. A quiet double-support proxy rearms it. */
    double incl=o[3]*o[3]+o[4]*o[4];
    double rates=o[0]*o[0]+o[1]*o[1]+o[2]*o[2];
    int restful=incl<.0036 && rates<.09 && fabs(o[48])<.02 &&
                fabs(o[49])<.02 && fabs(o[50])<.06;
    a[108]=restful?a[108]+1.:0.;
    a[107]=a[108]>=25.?0.:fmax(incl,.997*a[107]);
    double estimate=assess_b(o,a);
    int wake=fire_b(o,estimate,k,a);
    /* For a new transfer only, retain room for speed and heading control.
       Continue an ongoing response unchanged even if the tilt grows. */
    if(wake && a[22]<=0.){
        double turn=k[3]*(.18-4.*s[160]-.18*s[161]);
        if(a[107]>.135*.135 || (!s[590] && (fabs(turn)>.56 || fabs(s[168])>.075)))
            wake=0;
    }
    if(wake)a[22]=218.+fabs(k[7]);"""

CONFIRM="""    /* Use matching changes in the gyro and gravity vector to avoid
       starting a new forward correction after the pitch has reversed. */
    double dp=o[3]-a[109];
    a[109]+=.34*dp;
    a[110]+=.4*(o[1]-a[110]);
    if(wake && a[22]<=0. && o[48]>.05 &&
       (dp>=0. || a[110]>=0. || o[1]>=0.))wake=0;
    if(wake)a[22]=218.+fabs(k[7]);"""


def build(name):
    assert name in ("P33","Q33")
    s,k=guard.build("G33")
    body=s[42258:]
    if any(f"a[{i}]" in body for i in range(107,111)):
        raise ValueError("conflicting state")
    mark="    if(wake_b(o,a))a[22]=218.+fabs(k[7]);"
    code=MEMORY
    if name=="Q33":
        code=guard.replace(code,"    if(wake)a[22]=218.+fabs(k[7]);",CONFIRM)
    src=guard.replace(s,mark,code)
    return src,k


def versions(names):
    others=[k for k in names if k not in ("P33","Q33")]
    chosen=original(others) if others else {}
    return {k:build(k) if k in ("P33","Q33") else chosen[k] for k in names}


c.POOL.update({k:("settle",k) for k in ("P33","Q33")})
c.versions=versions


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("batch")
    p.add_argument("suite",choices=["main","stresses","forward","second","edge","sentinel"])
    p.add_argument("actors",nargs="+",choices=list(c.POOL))
    p.add_argument("--workers",type=int,default=4)
    a=p.parse_args()
    c.assemble(a.suite,a.actors,a.workers,a.batch)
