"""Ablate stance initialization, keeping the same external command throughout."""
from .candidate import *
def configs():
    opts=[]
    for strength in [1.05,.86]:
        for threshold in [-2.,.0,1.,1.65,2.15]:
            v=STEP.copy();v[:3]=[-6.,threshold,.056]
            v[7]=v[19]=strength;v[14:19]=[0.]*5
            v[13]=v[20]=v[21]=.34
            opts.append(v)
    return opts
def ablate():
    opts=configs()
    rows=read('margin')
    selected=[(c,b,c[3]) for c,b in rows if c[1]=='stand' and c[-1] and (b['fall'] or b['tilt']>4)]
    a=run('standing',build('sector'),selected,opts,opts[0],120,9)
    ok=np.array([not b['fall'] for c,b,t in selected])
    print('nonfalls',ok.sum(),'falls',(~ok).sum())
    print('lost',a[ok,:,0].sum(0),'saved',(1-a[~ok,:,0]).sum(0))
    print('changed safe',(a[ok,:,1]>0).sum(0))
if __name__=='__main__':ablate()

