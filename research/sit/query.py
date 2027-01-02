"""Same-observation diagnostics for early development failures, no future signals at runtime."""
from .motion import *
from .review import read
from experiment01 import skill_models
def query():
    model=skill_models.model('sitstand')
    tr=np.load(ROOT/'runs/seat_teacher/q09.npz')['y'][:,2:,:]
    p,rows=read('motion1')
    assert p['keys']==nn('nndev')[0]['keys']
    for j in [12,15,18,21,24,27,30,33]:
        delta=[]
        for i,(key,g) in enumerate(rows):
            if 40<(g['stock']['fall_tick'] or 0)<80:
                y=tr[i]
                o=np.r_[y[j,16:50],y[j-1,50:64],np.zeros(13)].astype('f')
                d=model(o)-y[j,50:64]
                delta.append(np.r_[.5*(d[2:5]-d[11:14]),d[5:7]])
        print(j,len(delta),np.median(delta,axis=0).round(3))
if __name__=='__main__':query()
