"""A development q09 and adaptive screens on fresh virtual machines."""
from .runner import *
import itertools
def collect(item):
    name,k,c=item
    row,y,aux=runner.bench.run(*c,"code",trace=True)
    x=y[:,16:50]
    omega=x[:,2]*x[:,4]-x[:,1]*x[:,5]
    pr=x[:,3]+np.clip(.07*omega,-.3,.3)
    risk=-np.convolve(pr,np.ones(6)/6)[:len(x)]
    row['risk']=float(risk.max())
    row['pos']=float(-risk.min())
    row['minPitch']=float(x[:,3].min());row["maxPitch"]=float(x[:,3].max())
    if runner.storage:
        piece=np.concatenate((x,y[:,50:64]),axis=1).astype('f')
        np.save(runner.storage/('-'.join(map(str,c))+'.npy'),piece)
        row['observed_sha']=sha(piece.tobytes())
    return row

def full(start=9620000,n=128,kinds="wood mat enter exit patch split splitR",tasks="short14 short20 short30 turnL turnR"):
    return list(itertools.product(range(start,start+n),tasks.split(),kinds.split(),['base']))
from . import runner
if __name__=="__main__":
    name=sys.argv[1]
    run(name,{"code":None},full(int(sys.argv[2]),int(sys.argv[3])),save=True,runner=collect)
