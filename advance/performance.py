"""Optimise tracked motion without diluting the per-level fall test."""
from .blend import *
def loss(rows,data):
    v=utility(rows,data)
    a=np.array([[c[-1],float(r['fall']),r['success'],float(not r['errors']),r['gain'],r['slip']] for (c,_),r in zip(rows,data)])
    clean=a[:,0]==0
    live=(a[:,0]<=.44)&(a[:,1]==0)
    v+=.27*a[clean,1].mean()-.05*a[clean,2].mean()-.052*a[:,2].mean()
    if live.any():
        v-=.038*a[live,3].mean()
        v-=.03*np.clip(a[live,4],0.,.8).mean()
        v+=.012*np.clip(a[live,5]/50,0.,1.5).mean()
    return float(v)
def train(name,initial,seed,workers=4,iterations=50):
    enable_mix()
    search.energy=loss
    search.generate=challenge
    ranges=contract(TUNE,.47)|contract(WALK,.56)|contract({i:DEFAULT[i] for i in (2,4,5,6,7,8,9,21,22,23,24,25,26,27,28,29)},.36)
    ranges.update({0:(.021,-.225,-.07),62:(.03,.78,.988),63:(.11,.42,1.16)})
    evolve(name,initial,ranges,iterations,160,14,workers,seed,'mixed')
    race(name+'eval',[get(name,i) for i in range(9,iterations,10)],[0.]+LEVELS,workers)
    print(rank(name+'eval'),flush=True)
if __name__=='__main__':train('perform',options()[2],443)

