"""A21: causal two-rate forecast, leg following and angular excitation."""
from .forecast import *
from . import balanced

def source(beta,blob=None):
    if blob is None:blob=gate_data()
    c=balanced.source(blob,"intercept.c")
    text=cparts()+"\n"+vector("driveA",beta[0])+vector("brakeA",beta[1])
    return c.replace("static double cfgA[12];",text+"static double cfgA[12];")

def fit(groups=("train","x01","x04"),reg=.10):
    beta=regression(groups,reg)
    return beta[:,0]

def variants(mode):
    if mode=="drive":
        return {f'd{i:02}':[th,.083,1.,lim,lim,.18,400,10.,.145,.72,h,.077]
            for i,(th,lim,h) in enumerate(itertools.product((.42,.58,.72,.85),(.14,.18),(.55,.9)))}
    if mode=="brake":
        return {f'r{i:02}':[10.,.083,1.,lim,lim,.18,400,th,.145,.72,.85,b]
            for i,(th,lim,b) in enumerate(itertools.product((.25,.33,.4,.5),(.14,.18),(.065,.085)))}
    raise ValueError(mode)

def sparse(ref,beta,v):
    r,i,t,p,x=events(ref)
    scores=x@beta[:,:-1].T+beta[:,-1]
    approved=np.zeros(len(i),bool)
    for k in v.values():
        assert .080<k[1] and .052<k[11] and k[8]<=.168
        approved|=(p[:,6]<k[8]+.0001)&((selection(p,x,True)&(p[:,3]>k[1]-.0001)&(scores[:,0]>k[0]-.0001))|
            (selection(p,x,False)&(p[:,4]>k[11]-.0001)&(scores[:,1]>k[7]-.0001)))
    return [key(r[j]) for j in np.unique(i[approved])]

def batch(name,ref,v,beta):
    cases=sparse(ref,beta,v)
    blob=gate_data()
    print(ref,"cases",len(cases),flush=True)
    run(name,v,cases,source(beta,blob),initializer=init_panel if panel(ref) else init,
        extra={'data_sha':sha(blob),'beta':beta.tolist()})
    summarize(name,None if ref=="train" else ref)

if __name__=="__main__":
    name,ref,mode=sys.argv[1:4]
    beta=fit()
    batch(name,ref,variants(mode),beta)

