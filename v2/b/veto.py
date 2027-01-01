"""Evaluate a first-intervention confidence envelope on previous development
rollouts. This is a proposal filter, not additional simulation evidence."""
from .transfer import unpack
from itertools import product
import numpy as np,sys
def report(name):
    t=unpack(name)
    bad=t['bad'].astype(bool)
    good=(t['kind']=='mat')&(t['saved']==1)
    print('n',len(good),'new hard',bad.sum(),'mat rescues',good.sum())
    for k in 'vx score soft floor pitch roll wx wy wz short long side mid dif reach swing knee rate lag v wmax prior'.split():
        x=t[k]
        print(k,np.percentile(x[good],[5,50,95]).round(2),x[bad].round(2))
    return t
if __name__=='__main__':report(sys.argv[1])
