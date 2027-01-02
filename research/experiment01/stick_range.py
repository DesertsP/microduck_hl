"""Single old command vector, then synthetic operator sequences. No hardware access.
Only the first two components in 'point' are observations from the field evidence."""
import sys,json
from . import regress,joystick
from .simulator import inputs


def trace(seed,d):
    sign=1 if d.endswith("L") else -1
    seq=[(.29765625,sign*.0609375,0.)]
    if d.startswith("change"):
        seq.extend([(0.,-sign*.14,0.), (0.,0.,1.45*sign),(-.18,.10*sign,-.75*sign),(.18,0.,0.)])
    n=125 if len(seq)>1 else 200
    x,_=inputs(seed,205+len(seq)*n+100,0.)
    seg=[]
    for j,c in enumerate(seq):
        t=205+j*n
        x[t:t+n,:3]=c
        seg.append((t,t+n,c))
    return x,seg


def suite(kind,first,n):
    assert kind=="range"
    for i in range(first,first+n):
        stress=("substep","mixedFault","mixLoad","joint_mix","jitter","ankleMount-1","ankleMount+1","lowSagFloor")[(i+i//4)%8]
        for d in ("pointL","pointR","changeL","changeR"):
            yield i,d,"nominal",0,False,"continuous"
            yield i,d,stress,0,False,"compound"


original = regress.init

def init(packages):
    joystick.trace = trace
    original(packages)


if __name__=="__main__":
    regress.init = init
    regress.suite=suite
    regress.run(*sys.argv[1:4],*map(int,sys.argv[4:]))
