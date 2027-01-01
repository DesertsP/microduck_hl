"""A47. Brake-only recovery in a non-turning controlled stop.
Make one admission decision per stop and reject violent off-axis entries.
"""
from . import rebound
from .entry import *

def lock(beta,blob=None):
    s=rebound.program(beta,blob)
    old=s.index("        if(moving && tr[3]>k[1]")
    nxt=s.index("        if(braking &&",old)
    s=s[:old]+s[nxt:]
    old=s.index("    if(tr[3]<.02 && fabs(o[3])<.07)a[246]=0.;")
    nxt=s.index("    if(danger){",old)
    s=s[:old]+"""
    if(!braking)a[246]=0.;
    if(danger==2 && fabs(o[2])>2.)danger=0;
    if(danger && !a[28]){
        if(tr[6]>k[2] || -omega>k[4] || fabs(o[4])>k[5] || tr[7]>.32)a[246]=1.;
        if(a[246])danger=0;
    }
""" +s[nxt:]
    s=s.replace("double adjust=k[2]*rate+k[4]*spread;","double adjust=0.;")
    s=s.replace("if((!forward && !braking) || (forward && fabs(o[50])>=.32))a[28]=0.;","if(!braking)a[28]=0.;")
    return s

def versions():
    return {f'v{j:02}':[10.,.062,tilt,.18,speed,.066,.10,.35,.135,.72,.8,.055]
        for j,(tilt,speed) in enumerate(itertools.product((.11,.119,.126), (1.85,2.05)))}

def qualified(refs,b,v):
    x=rebound.selected(refs,b,v)
    return {k:r for k,r in x.items() if not k[1].startswith("turn")}

if __name__=="__main__":
    b=fixed();b[1]=rebound.target()
    refs=sys.argv[2:] or REFS;v=versions()
    routine(sys.argv[1],refs,v,b,lock(b),cases=qualified(refs,b,v))

