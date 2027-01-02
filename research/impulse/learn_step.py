"""Identify phase-dependent gains at a common first alert using counterfactual trials."""
from .branch import *
def options():
    k=[1.25,3.2,.060,50,.39,1,0,.96,0,0,0,0,0,.19]
    def with_values(*pairs):
        a=k.copy()
        for j,v in pairs:a[j]=v
        return a
    return [k,with_values((13,.40)),with_values((13,.58)),with_values((8,.45)),
          with_values((8,-.35)),with_values((10,.31),(9,.7)),with_values((11,.38)),with_values((11,-.38)),
          with_values((12,.36)),with_values((12,-.36)),with_values((5,0.)),with_values((6,1.)),
          with_values((7,.7)),with_values((7,1.23)),with_values((13,.7),(7,1.11)),
          with_values((8,.65),(10,-.22),(13,.18))]
def paired():
    opts=options()
    cases=design('landing',3200,1.25,3.2,seed=174,subset='fall')
    cases=[(c,b,t-2) for c,b,t in cases]
    run('landing',build(),cases,opts,opts[0],85,9)
def describe(name='landing'):
    cfg,a=load_run(name)
    rows,w=load('margin')
    idx={tuple(c):j for j,(c,_) in enumerate(rows)}
    x=np.stack([w[idx[tuple(c)],t+2-c[3]+12,:51] for c,b,t in cfg['cases']])
    u,v=x[:,3]+.055*x[:,1],x[:,4]-.055*x[:,0]
    direction=(np.round(np.arctan2(abs(v),u)*4/np.pi)).astype(int)
    saved=(a[:,:,0]==0)&(a[:,:,12]>.94)&(a[:,:,15]==0)
    for subgroup in [np.ones(len(a),bool)]+[direction==j for j in range(5)]:
        b=a[subgroup]
        print(len(b),saved[subgroup].sum(0).tolist())
    print('any',saved.any(1).sum(),'best',saved.sum(0).max())
    print('slide',np.sum(a[:,:,3]>.05,axis=0))
    print('peak',np.mean(a[:,:,4:7],axis=0).round(1))
if __name__=='__main__':paired();describe()

