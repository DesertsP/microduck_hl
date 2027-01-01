from .dynamic import *
def mix():
    a,b=learned('care2'),learned('care3')
    tables=[]
    for w in np.linspace(0,1,11):
        tables.append(a*w+b*(1-w))
    for w in [.25,.5,.75,1.]:
        t=a.copy();t[:,9:13]=b[:,9:13]*w+a[:,9:13]*(1-w)
        tables.append(t)
    for w in [.25,.5,.75]:
        t=b.copy();t[:,9:13]=b[:,9:13]*w+a[:,9:13]*(1-w)
        tables.append(t)
    return tables
def assess(name='mix'):
    cfg,v=load_run(name)
    a=anchor_rows(cfg['names'])
    direction=np.array([int(e[-1][0]) for e in a])
    for j in [2,3]:
        sel=(direction==j)&(v[:,0,0]>0)
        z=v[sel]
        print(j,'head/torso/leg/slip')
        print(np.column_stack([np.mean(z[:,:,4],0),np.mean(z[:,:,6],0),np.percentile(z[:,:,6],95,axis=0),
                                np.mean(z[:,:,7],0),np.mean(z[:,:,3]>.05,axis=0)*100]).round(1))
if __name__=='__main__':
    compare('mix',mix(),workers=6,source=dynamic())
    assess()

