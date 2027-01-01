from .motion import *
from .review import read
def sample():
    p,rows=read('motion1')
    tr=np.load(ROOT/'runs/seat_teacher/q09.npz')['y'][:,2:,:]
    assert p['keys']==nn('nndev')[0]['keys']
    # All failures and every fourth nonfailure, not used for acceptance.
    return [tuple(k) for i,(k,g) in enumerate(rows) if g['stock']['fall'] or i%5==0]
if __name__=='__main__':
    cfg={'stock':[0]*6}
    for j,cut in [(14,.03),(18,.055)]:
        for h,k,a in [(.10,-.12,.28),(.12,.08,.16),(.12,-.12,-.08),(.08,0,0),(.0,0,.25),(-.08,-.12,.16),(.15,-.25,.05),(.15,.15,-.10)]:
            for dt in [5,10]:
                cfg[f'b{len(cfg)}']=[j,cut,h,k,a,dt]
    launch('transfer',sample(),cfg,(HERE/'transfer.c').read_text(),10,'unified')
