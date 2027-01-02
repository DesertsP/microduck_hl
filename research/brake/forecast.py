"""Shorter forecasts on known historical episodes. No class or event labels.
Forward integrate with the same plant on both tracks. Align score convention
with the original raw IMU evaluation and retain the filtered discrepancy."""
from .prefix import *
from . import prefix as priorfit
import inspect
def loss(a):
    detail=[]
    for i,cut in enumerate([71,50]):
        y,rc=F.run(i,a,last=cut)
        r=F.r
        z=sensor(y,a)
        ref=r.real[r.T-len(z)+cut:r.T+cut]
        q=np.degrees(y[:,:14]-ref[:,:14])
        ang=pitch(y)-pitch(ref)
        rate=y[:,18]-ref[:,18]
        detail.append([rms(q[50:]),rms(ang[50:-cut]),rms(ang[-cut:]),rms(rate[-cut:]),
            rms(ang[-6:]),rms(rate[-6:]),rms(q[-6:,[2,3,4,11,12,13]]),
            abs(float(np.mean(rate[-3:]))),abs(float(np.mean(ang[-3:]))),
            rms(pitch(z[-8:])-pitch(ref[-8:])),rms(z[-8:,18]-ref[-8:,18])])
    z=np.array(detail)@np.array([.15,.12,.33,1.,.64,2.,.16,4.,.85,.15,.5])
    return float(z.max()+.85*z.min()),detail
src=inspect.getsource(priorfit.run).replace('134772','5999383').replace('68,46','71,50').replace('23,13','20,9')
src=src.replace('paths=[OUT/',"paths=[OUT/'prefix01/lock.json',OUT/").replace('6 if j%4 else 26','4 if j%4 else 24')
src=src.replace('[.15,.035,.01,.003,.0009,.0003]','[.07,.018,.006,.001,.0003,.00006]')
exec(src)
if __name__=='__main__':run(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]))
