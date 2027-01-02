"""A development-only screen. The q09 simulator remains untouched.
Retain measured 51-channel features at first stop-warning samples only.
Record actual candidate reruns separately; no copied trajectory scores.
"""
from .confirm import *
from . import panel_trace,witness,runner
from .panel_trace import additional
from .verifyset import restore

def identify(rows,b):
    if not len(rows):return [None,None]
    t,p,x=rows[:,0],rows[:,1:11],rows[:,11:]
    score=x@b[:,:200].T+b[:,200]
    reverse=(p[:,1]>0)&(p[:,2]>=3.)&(p[:,2]<=68.)&(p[:,6]<.135)&(x[:,2]<.10)&(x[:,1]<-.3)&(x[:,0]+.15*x[:,1]<-.055)&(x[:,0]>-.104)&(score[:,0]>.35)
    crest=(p[:,1]>0)&(p[:,2]<=50.)&(p[:,6]<.145)&(x[:,2]<.085)&(x[:,1]<-.24)&(x[:,0]>-.036)&(score[:,1]>.41)
    peak=np.maximum.accumulate(np.where((p[:,1]>0)&(p[:,2]<=21.)&(p[:,6]<.18),x[:,0],0.))
    crest&=peak>.067
    result=[]
    for mask in (reverse,crest):
        hit=np.flatnonzero(mask&(x[:,4]<=2.))
        if len(hit):
            j=hit[0]
            result.append([float(t[j]),*p[j].tolist(),*x[j].tolist()])
        else:result.append(None)
    return result

def initialize(source,storage,extra):
    panel_trace.initialize(source,storage,extra)
    global evaluate,beta
    evaluate=witness.probe(cue_rebound())
    b=load_fit()
    beta=np.array([float("%.11g"%v) for v in b.ravel()]).reshape(2,-1)

def watch(item):
    n,k,c=item
    row=runner.bench.run(*c,'code')
    r=evaluate(panel_trace.sensors)
    row['onsets']=identify(r,beta)
    row["observed_sha"]=sha(panel_trace.sensors.tobytes())
    return row

def unpack(row):
    return [row]+[None if h is None else (int(h[0]),np.array(h[1:11]),np.array(h[11:])) for h in row['onsets']]

def audit_x(batch,ref,origin):
    spec=json.loads((OUT/origin/"design.json").read_text())
    v={n:k for n,k in spec["variants"].items() if n!='code'}
    src=restore(origin,next(iter(v)))[0]
    rows=list(read(ref))
    cases={}
    for row in rows:
        z=unpack(row)
        if any(approved(z,k)>=0 for k in v.values()):cases[key(row)]=row
    routine(batch,[ref],v,load_fit(),src,cases=cases)
    results=data(batch)
    for n,k in v.items():
        for c,y in results[n].items():
            expected=approved(unpack(cases[c]),k)
            assert y['first_trigger']==expected,(n,c,y['first_trigger'],expected)

def balanced_panel(start,n):
    # Cycle stress at the virtual-family block level. For n divisible by
    # 32, each (family, stress) gets the same number of hardware draws.
    labels=("all","zero","left","right","mass","combo","base","bus")
    for s,t,k,_ in additional(start,n):
        yield s,t,k,labels[((s-start)//4)%8]
if __name__=="__main__":
    if sys.argv[1].startswith("x"):
        name=sys.argv[1]
        cases=list(balanced_panel(int(sys.argv[2]),int(sys.argv[3])))
        run(name,{"code":None},cases,initializer=initialize,runner=watch,
            extra={"observer":sha(cue_rebound().encode()),"coefficients":load_fit().tolist()})
    else:audit_x(*sys.argv[1:])

