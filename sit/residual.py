from .motion import *
from .review import read
def subset():
    # Restrict tuning to all potentially triggered keys plus every failed task.
    p,rows=read('motion1')
    tr=np.load(ROOT/'runs/seat_teacher/q09.npz')['y'][:,2:,:]
    assert p['keys']==nn('nndev')[0]['keys']
    a=tr[:,21:38]
    possible=((a[:,:,19]<-.014)&(-np.arctan2(a[:,:,19],-a[:,:,21])-.04*np.clip(a[:,:,17],-1,1)>.026)).any(axis=1)
    return [tuple(k) for i,(k,g) in enumerate(rows) if not g['stock']['success'] or possible[i]]
if __name__=='__main__':
    cfg={'stock':[0]*6}
    for j in [22,28]:
        for a in [1,2,3]:
            for i,(knee,ankle) in enumerate([(.03,.045),(-.02,-.015),(.0,.0)]):
                cfg[f'{j}-{a}-{i}']=[j,.027,15,knee,ankle,a]
    launch('residual',subset(),cfg,(HERE/'residual.c').read_text(),10,'unified')
