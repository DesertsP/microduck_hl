"""A/B third design, adding short horizon catch and reverse swing inhibition."""
from . import jointsearch as J2
from .jointsearch import *
from .crosscheck import ranked
import inspect
def bank():
    return J2.bank()+read('bank03',OUT)
def warm():
    v=ranked('joined01',[5,8,11,13,15])
    raw=[x for x in v.values()]+[posture.first()['p12']]
    extra=[0,0,0,4,3,6,12,.72,1,0,0,0,0]
    out=[x+extra for x in raw]
    for i,x in enumerate(raw):
        a=extra.copy()
        a[0:3]=[.003,.008,.032]
        a[9:]=[.034,.046,.05,0.] if i%2 else [-.02,.08,.04,.03]
        out.append(x+a)
    return out
def vary(rng,v,s,route):
    a=J2.vary(rng,v[:39],s*.56,route)
    lo=[-.005,-.04,-.08,0,-6,-4,2,0,0,-.17,-.16,-.15,-.23]
    hi=[.012,.05,.13,10,18,24,28,.998,1,.17,.2,.16,.23]
    sd=[.003,.013,.043,2,4,4,4,.22,.35,.04,.046,.048,.062]
    z=np.clip(np.array(v[39:])+np.array(sd)*rng.normal(size=13)*s*(rng.random(13)<rng.uniform(.35,.98)),lo,hi)
    if rng.random()<.18:z[:3]=0.
    if rng.random()<.07:z[9:]=0.
    return a+z.round(6).tolist()
def sample(rng,data):
    bins=[[] for _ in range(6)]
    for j,(k,g) in enumerate(data):
        fail=g['student']['fall']
        idx=4 if len(k)==7 else 2 if k[-1]<0 else 0
        bins[idx+int(not fail)].append(j)
    return list(itertools.chain.from_iterable(rng.choice(bag,size=n,replace=False).tolist()for bag,n in zip(bins,[29,36,10,31,5,25])))
src=inspect.getsource(J2.optimize).replace('reflex2.c','reflex3.c').replace("'bank01','bank02'","'bank01','bank02','bank03'").replace('813713','866721')
exec(src)
if __name__=='__main__':optimize(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]))
