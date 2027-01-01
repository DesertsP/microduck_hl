"""Where do early positive pitch hazards occur? Review only; the
thresholding rule remains causal and receives no truth time."""
import numpy as np
from .scan import data, sliced
from . import bridge as b,walk

def main():
    rs,x=data()
    src=walk.source()
    path=b.OUT/("timing-"+b.sha((src[:src.index("static int eligible")]+b.PROBE+str(len(x))).encode())[:16]+".bin")
    z=np.memmap(path,mode="r",dtype="d").reshape(-1,4)
    for branch in ('turn','stop','turnstop','travel'):
        h=[]
        for r in rs:
            yaw=r["task"].startswith("turn")
            if yaw!=branch.startswith("turn"):continue
            stop=branch.endswith("stop")
            nt=310 if yaw else 250
            lo=nt if stop else 55
            hi=r["ticks"] if stop else min(nt,r["ticks"])
            if r["fall"] and not lo<r['first10']<hi:continue
            if r["fall"]:hi=min(hi,r["first10"]-5)
            if hi<=lo:continue
            y=sliced(r,x)
            t=sliced(r,z)
            sig=.70*t[:,2]+.30*t[:,3]
            mag=np.hypot(y[:,3],y[:,4])
            ok=(mag<.112)&(abs(y[:,1])<1.3)
            g=y[:,3]
            mask=ok[lo:hi]
            zz=sig[lo:hi]
            fn=lambda k:max(zz*k*((g[lo:hi]*k<-.03)&mask),default=0.)
            h.append((fn(-1),fn(1),bool(r['fall']),bool(r['kind']=='wood' and r['success']),bool(r['kind']=='mat' and r['fall'])))
        y=np.asarray(h)
        print(branch,'available',np.sum(y[:,2:],axis=0).astype(int))
        for i in range(2):
            print('sign',i,'alerts fall wood mat')
            for c in (.08,.10,.12,.14,.16):
                ok=y[:,i]>=c
                print(c,int(ok.sum()),*np.sum(y[ok,2:],axis=0).astype(int))
if __name__=='__main__':main()
