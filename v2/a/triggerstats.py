"""Offline onset diagnostics only. Does not assign scores to unrun candidates."""
from .crossing import *
from .rebound import candidates

def points(name,n):
    d=data(name);b=d[n];a=d['code']
    out={}
    for ref in REFS:
        if name=="a44":r,i,t,p,x=candidates(ref);peak=np.zeros(len(t))
        else:r,i,t,p,x,peak=study(ref)
        for h,(ii,tt) in enumerate(zip(i,t)):
            k=key(r[ii])
            if k in b and b[k]['first_trigger']==tt:out[k]=(p[h],x[h],peak[h])
    return a,b,out

def details(name,n):
    a,b,d=points(name,n)
    assert len(d)==sum(v["trigger"]>0 for v in b.values())
    for k,(p,x,peak) in d.items():
        if set(b[k]["hard"])-set(a[k]["hard"]):
            print(k[1],b[k]['hard'],np.round([p[2],p[6],x[0],x[1],p[4],x[2],np.hypot(x[3],x[4]),peak],3))

def summarize_trigger(name,n):
    a,b,d=points(name,n)
    for cut in (.09,.105,.12,.135,.145):
        for rate in (1.,1.5,2.1,3.):
            live={k:b[k] for k,(p,x,pe) in d.items() if p[6]<=cut and p[7]<.32 and x[1]>-rate and x[2]<.078}
            print(name,cut,rate,*diff(a,live))
if __name__=="__main__":
    if sys.argv[1]=='table':summarize_trigger(*sys.argv[2:])
    else:details(*sys.argv[1:])

