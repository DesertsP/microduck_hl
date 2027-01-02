from .motion import *
from .review import read
def danger():
    p,rows=read('motion1')
    tr=np.load(ROOT/'runs/seat_teacher/q09.npz')['y'][:,2:,:]
    assert p['keys']==nn('nndev')[0]['keys']
    pitch=np.arctan2(tr[:,:,19],-tr[:,:,21])
    return [tuple(k) for i,(k,g) in enumerate(rows) if any(max(pitch[i,j-3:j+1])<-.02 for j in range(29,37))]
if __name__=='__main__':
    cfg={'stock':[0]*6}
    for h in [.2,.32]:
        for knee,ankle in [(-.15,-.12),(.12,.12),(-.23,-.22),(.06,-.16),(-.2,.10),(0,0)]:
            for neck in [.25,-.2]:
                for dt in [10,18]:
                    cfg[f'a{len(cfg)}']=[h,knee,ankle,neck,dt,.065]
    launch('save',danger(),cfg,(HERE/'save.c').read_text(),10,'unified')
