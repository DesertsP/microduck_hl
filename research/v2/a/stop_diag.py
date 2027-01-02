"""Post-command reversal diagnostics on development observations only."""
from .records import *
def groups(ref):
    r,o=all_records(ref)
    f,w,g,m=mask(r)
    ids=np.flatnonzero(np.array([row['ticks']>=(253 if row['task'].startswith('short') else 313) for row in r]))
    x=o[ids[:,None],np.array([250 if r[i]["task"].startswith('short') else 310 for i in ids])[:,None]+np.arange(-39,1)[None,:]]
    return ids,x,f[ids],w[ids],g[ids],m[ids]
def metrics(x):
    gx=x[:,:,3]
    gy=x[:,:,4]
    w=x[:,:,2]*gy-x[:,:,1]*x[:,:,5]
    e=x[:,:,6:20]-x[:,:,34:48]
    d={}
    for n in (5,10,20,40):
        v=gx[:,-n:]
        d["mean"+str(n)]=v.mean(1)
        d["max"+str(n)]=v.max(1)
        d["abs"+str(n)]=np.abs(v).mean(1)
        d["rms"+str(n)]=np.mean(v*v,1)**.5
        d["future"+str(n)]=np.mean(v+w[:,-n:]*.07,1)
        d["swing"+str(n)]=np.mean(abs(w[:,-n:]),1)
        d["drive"+str(n)]=np.mean(e[:,-n:]**2,(1,2))
    return d
if __name__=="__main__":
    for name in sys.argv[1:]:
        ids,x,f,w,g,m=groups(name)
        print(name,len(ids),f.sum(),(m&f).sum())
        for k,z in metrics(x).items():
            th=np.max(z[w&g]);chosen=z>th
            print(k,round(th,4),chosen.sum(),(chosen&f).sum(),(chosen&f&m).sum(),(chosen&g).sum())

