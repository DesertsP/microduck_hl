"""A27. Anticipation vs late response; scored at earliest onset.
Intervene only within modest tilt and rate limits before divergent motion.
"""
from .intercept import *
from . import witness

def cue():
    s=cparts().replace("risk>.079","risk>.059")
    return s

def readings(ref):
    return witness.events(ref,cue())

def keep(p,x,motion):
    if motion:
        return (p[:,0]>0)&(p[:,3]>.060)&(p[:,4]<-.010)&(x[:,0]<-.019)&(p[:,6]<.146)&(p[:,5]>-1.22)
    return selection(p,x,motion)

def fit_early(groups=("train","x01","x04"),reg=.10):
    return regression(groups,reg,readings,keep)[:,0]

def program(beta,blob=None):
    s=source(beta,blob)
    s=s.replace(cparts(),cue())
    s=s.replace("tr[4]<-.02 && o[3]>-.137 && omega>-1.4", "tr[4]<-.010 && o[3]<-.019 && omega>-1.02")
    return s

def possible(ref,beta,v):
    r,i,t,p,x=readings(ref)
    scores=x@beta[:,:-1].T+beta[:,-1]
    approved=np.zeros(len(i),bool)
    for k in v.values():
        assert .061<=k[1] and .052<k[11] and k[8]<=.145
        approved|=(p[:,6]<k[8]+.0001)&((keep(p,x,True)&(p[:,5]>-1.021)&(p[:,3]>k[1]-.0001)&(scores[:,0]>k[0]-.0001))|
            (keep(p,x,False)&(p[:,4]>k[11]-.0001)&(scores[:,1]>k[7]-.0001)))
    return [key(r[j]) for j in np.unique(i[approved])]

def drive():
    return {f'h{i:02}':[th,cut,1.,.14,.14,.18,400,10.,angle,.72,.55,.075]
        for i,(th,cut,angle) in enumerate(itertools.product((.29,.41,.53,.65),(.062,.075),(.106,.117)))}

def brake():
    return {f't{i:02}':[10.,.070,1.,.18,.18,.18,400,th,angle,.72,.55,cut]
        for i,(th,cut,angle) in enumerate(itertools.product((.24,.31,.38,.45),(.060,.077),(.107,.119)))}

def go(name,ref,v,beta,s):
    cases=possible(ref,beta,v)
    print(ref,'cases',len(cases),flush=True)
    run(name,v,cases,s,initializer=init_panel if panel(ref) else init,
        extra={'data_sha':sha(gate_data()),'beta':beta.tolist()})
    summarize(name,None if ref=="train" else ref)

if __name__=="__main__":
    if sys.argv[1]=="prepare":
        for ref in sys.argv[2:]:
            z=readings(ref);print(ref,len(z[1]),flush=True)
    else:
        name,ref,mode=sys.argv[1:4]
        beta=fit_early()
        go(name,ref,drive() if mode=="drive" else brake(),beta,program(beta))

