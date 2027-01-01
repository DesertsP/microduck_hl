"""A06. Early forward walking/braking intervention with bounded decline."""
from .records import *
from . import local,policy
import itertools

def subset(name):
    r,o=all_records(name)
    z=signals(o)
    q=signals(o,0.,10)
    idx=(z<-.08).any(1)|((q>.07)&(o[:,:,48]==0)).any(1)
    cases=[key(x) for i,x in enumerate(r) if idx[i] or x["fall"]]
    return cases

def variants1():
    return {f'm{i:02}':[th,pos,1.,lim,lim,.25,dur,neg,.122,.9,.95,0]
            for i,(th,lim,dur,(pos,neg)) in enumerate(itertools.product(
                (.09,.1),(.14,.18),(26,90),((1.,1.),(.08,1.),(.08,.105))))}

if __name__=="__main__":
    group=sys.argv[2]
    cases=subset(group)
    print("Subset",len(cases),flush=True)
    name=sys.argv[1]
    run(name,variants1(),cases,local.source(OUT/"a03"/"local2.npz",(policy.DIR/"gate.c").read_text()))
    summarize(name,None if group=="train" else group)

