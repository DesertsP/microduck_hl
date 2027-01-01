"""A07. Perturb the action, hold detection fixed. Forward command history only."""
from .records import *
from . import local,policy
import itertools

def subset(name,th=.09,post=1.,brake=1.):
    r,o=all_records(name)
    z=signals(o);v=o[:,:,48]
    idx=((z<-th+.0003)&(v>.025)&(abs(o[:,:,50])<.32)).any(1)
    if post<.9 or brake<.9:
        q=signals(o,0.,10)
        idx|=(((q>post-.0003)|(z<-brake+.0003))&(v==0)).any(1)
    return [key(x) for i,x in enumerate(r) if idx[i]]

def variants():
    return {f'g{i:02}':[th,depth,1.,lim,lim,.18,400,1.,.23,.9,heading,1.]
            for i,(th,lim,depth,heading) in enumerate(itertools.product(
                (.095,.105),(.14,.18),(-.3,.02),(0.,.4,.85)))}

def source(path=OUT/"a03"/"local2.npz",gate="route.c"):
    return local.source(path,(policy.DIR/gate).read_text()).replace('(o[i]-meanA[i])','(desired[i]-meanA[i])')

if __name__=="__main__":
    group=sys.argv[2]
    cases=subset(group,.095)
    print("Subset",len(cases),flush=True)
    name=sys.argv[1]
    run(name,variants(),cases,source())
    summarize(name,None if group=="train" else group)

