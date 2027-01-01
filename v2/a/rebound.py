"""Counter-lean after braking: detect a dangerous reversal of pitch rate.
The falling direction is inferred only from the current and past onboard state.
"""
from .entry import *

def cue_rebound():
    return cue().replace("avg>.051 && clock<=45","clock<=70")

def candidates(ref):
    file=OUT/f'{ref}-rebound-{sha(cue_rebound().encode())[:12]}.npz'
    if file.exists():
        with np.load(file) as z:
            r=rows() if ref=='train' else list(read(ref))
            return r,z['i'],z['t'],z['p'],z['x']
    r,i,t,p,x=witness.events(ref,cue_rebound())
    ok=qualify(p,x)
    i,t,p,x=i[ok],t[ok],p[ok],x[ok]
    np.savez(file,i=i,t=t,p=p,x=x)
    return r,i,t,p,x

def qualify(p,x):
    rebound=(p[:,1]>0)&(p[:,2]>=3.)&(p[:,2]<=68)
    predict=x[:,0]+.15*x[:,1]
    return rebound&(x[:,1]<-.30)&(predict<-.045)&(x[:,0]>-.104)&(p[:,6]<.167)&(x[:,2]<.12)

def target(groups=("train","x01","x04"),reg=.12):
    return regression(groups,reg,candidates,lambda p,x,m:qualify(p,x))[1,0]

def check(ref,b):
    r,i,t,p,x=candidates(ref)
    f,w,g,m=mask(r)
    ok=qualify(p,x)
    peak=np.full(len(r),-10.)
    np.maximum.at(peak,i[ok],x[ok]@b[:200]+b[200])
    for cutoff in (.25,.35,.45,.55,.65):
        s=peak>cutoff
        print(ref,cutoff,s.sum(),(s&w&g).sum(),(s&g).sum(),(s&f).sum(),(s&f&m).sum())

def program(beta,blob=None):
    s=entry(beta,blob).replace(cue(),cue_rebound())
    s=s.replace("eligible && tr[6]<.117 && fabs(o[4])<.126",
                 "eligible && tr[6]<k[8] && fabs(o[4])<k[6]")
    s=s.replace("if(braking && tr[4]>k[11] && o[3]>.035 && o[3]<.15 && fabs(omega)<1.3)",
        "if(braking && clock>=3. && clock<=68. && omega<-.30 && o[3]+.15*omega < -k[11] && o[3]>-.104)")
    assert "clock<=68." in s
    return s

def selected(refs,beta,v):
    cases={}
    for ref in refs:
        r,i,t,p,x=candidates(ref);ok=qualify(p,x)
        q=x@beta[1,:200]+beta[1,200]
        take=np.zeros(len(i),bool)
        for k in v.values():
            assert k[6]<=.12 and k[8]<.167 and k[11]>=.046
            take|=ok&(q>k[7]-.0001)&(p[:,6]<k[8]+.0001)&(x[:,2]<k[6]+.0001)&(x[:,0]+.15*x[:,1]<-k[11]+.0001)
        for j in np.unique(i[take]):cases[key(r[j])]=r[j]
    return cases

def variants():
    return {f'r{i:02}':[10.,.062,0.,.18,0.,.1,roll,score,angle,.72,.8,.055]
           for i,(score,angle,roll) in enumerate(itertools.product(
               (.30,.42,.54,.66),(.13,.157),(.055,.105)))}

if __name__=="__main__":
    inputs=sys.argv[1:]
    if inputs[0]=='prepare':
        for ref in inputs[1:]:
            r,i,t,p,x=candidates(ref);print(ref,len(r),len(i),qualify(p,x).sum(),flush=True)
    elif inputs[0]=='check':
        b=target()
        for ref in inputs[1:]:check(ref,b)
    else:
        name=inputs[0];refs=inputs[1:] or REFS
        b=fixed();b[1]=target();v=variants()
        routine(name,refs,v,b,program(b),cases=selected(refs,b,v))

