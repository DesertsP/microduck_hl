"""Fit shared plant to measured causal velocity trends, keep forecast horizon unchanged."""
from .forecast import *
def loss(a):
    detail=[]
    for i,cut in enumerate([71,50]):
        y,rc=F.run(i,a,last=cut)
        r=F.r
        ref=r.real[r.T-len(y)+cut:r.T+cut]
        q=np.degrees(y[:,:14]-ref[:,:14])
        ang=pitch(y)-pitch(ref)
        rate=y[:,18]-ref[:,18]
        def slope(u):return np.mean(u[-3:],axis=0)-np.mean(u[-6:-3],axis=0)
        detail.append([rms(q[50:]),rms(ang[50:-cut]),rms(ang[-cut:]),rms(rate[-cut:]),
            rms(ang[-6:]),rms(rate[-6:]),rms(q[-6:,[2,3,4,11,12,13]]),
            abs(float(np.mean(rate[-2:]))),abs(float(np.mean(ang[-2:]))),
            abs(float(slope(rate))),rms(slope(q)),abs(float(slope(ang)))])
    z=np.array(detail)@np.array([.17,.1,.30,.6,.33,1.4,.16,5.,1.,3.,.2,1.])
    return float(z[0]+1.25*z[1]),detail
src=inspect.getsource(priorfit.run).replace('134772','1905312').replace('68,46','71,50').replace('23,13','20,9')
src=src.replace('paths=[OUT/',"paths=[OUT/'forecast01/lock.json',OUT/'prefix01/lock.json',OUT/").replace('6 if j%4 else 26','5 if j%4 else 24')
src=src.replace('[.15,.035,.01,.003,.0009,.0003]','[.22,.016,.002,.0006,.00014,.00004]')
exec(src)
if __name__=='__main__':run(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]))
