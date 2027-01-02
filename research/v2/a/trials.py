"""A01. Signed forecast vs one affine response at various strengths."""
from .runner import *
from . import policy
import itertools
def subset(sign=1,theta=.117):
    o=cached()
    omega=o[:,:,2]*o[:,:,4]-o[:,:,1]*o[:,:,5]
    d=o[:,:,3]+np.clip(.07*omega,-.3,.3)
    z=np.cumsum(np.pad(d,((0,0),(1,0))),axis=1)
    z=(z[:,6:]-z[:,:-6])/6
    m=(-z if sign>0 else abs(z)).max(1)
    for i,r in enumerate(rows()):
        if m[i]>theta or r['fall']: yield key(r)
def v1():
    for i,(w,da,ts) in enumerate(itertools.product((.5,.9,1.1),(.15,.35,.7),(0,12))):
        yield f"a{i:02}",[.14,.07,w,da,max(.10,da*.7),.2,ts,0,1,0,0,0]
if __name__=="__main__":
    name=sys.argv[1];v=dict(v1());cases=list(subset(theta=.13))
    run(name,v,cases,policy.impulse_source())
    summarize(name)

