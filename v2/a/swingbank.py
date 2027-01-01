"""New A-only low-speed development individuals and observer evidence.
No scoring is transferred to candidates. Re-execute each predicted hit, then
check intervention times and q09 trajectory hashes against the development bank.
"""
from .coupled import *
from . import signature, panel_trace, runner
from .pressure import init_panel

def plan(start,n):
    assert start%4==0 and n%28==0
    extra=("all","zero","left","right","mass","combo","bus")
    for s in range(start,start+n):
        pressure=extra[((s-start)//4)%7]
        for t in ("short14","short20"):
            for g in ("wood","mat","enter","exit","patch","split","splitR"):
                yield s,t,g,"base"
                if g not in ("split","splitR"):yield s,t,g,pressure

def view(item):
    name,k,c=item
    y=runner.bench.run(*c,'code')
    frames=panel_trace.sensors
    y["observed_sha"]=sha(frames.tobytes())
    rows0=signature.evaluate(frames)
    z=signature.unpack(dict(onsets=signature.identify(rows0,signature.beta)))
    y["direct"]=fused.eligible([z[0],z[1],None],fused.variants()["c00"])
    y["points"]=[]
    if len(rows0):
        p=rows0[:,1:11];x=rows0[:,11:]
        pk=np.maximum.accumulate(np.where((p[:,1]>0)&(p[:,2]<=21.),x[:,0],0.))
        s=x@signature.beta[:,:200].T+signature.beta[:,200]
        m=((p[:,1]>0)&(p[:,2]>=5)&(p[:,2]<=32)&(p[:,7]<=.32)&(p[:,9]<.24)&(pk>.05)&
           (p[:,6]<.158)&(x[:,1]<-.38)&(x[:,0]<.076)&(x[:,0]>-.097)&(s[:,0]>.135)&(s[:,1]>.24))
        for j in np.flatnonzero(m):y["points"].append([float(pk[j]),*rows0[j].tolist()])
    return y

def fresh(name,start,n):
    b=fused.load_fit()
    run(name,{"code":None},list(plan(start,n)),initializer=signature.initialize,runner=view,
        extra={"first":start,"individuals":n,"beta":b.tolist(),"observer":sha(fused.cue_rebound().encode())})

def shortlist(row,b,v,accepted):
    active={n:row['direct'] for n in v}
    if row["points"]:
        z=np.array(row["points"])
        for n,k in v.items():
            use=accepted(z[:,2:12],z[:,12:],z[:,0],b,k)
            if use.any():
                t=int(z[use,1].min())
                if active[n]<0 or active[n]>t:active[n]=t
    return active

def replay(name,refs,cfg=variants,law=controller,accepted=qualify):
    b=fused.load_fit()
    coeff=np.array([float("%.11g"%w) for w in b.ravel()]).reshape(2,-1)
    v=cfg()
    expected={};cases={}
    for ref in refs:
        assert (OUT/ref/'complete.json').exists()
        for r in read(ref):
            hit=shortlist(r,coeff,v,accepted)
            if any(t>=0 for t in hit.values()):
                c=key(r);assert c not in cases
                expected[c]=hit;cases[c]=r
    routine(name,refs,v,b,law(b,gate_data()),cases=cases)
    d=data(name)
    for n in v:
        for c,y in d[n].items():assert y["first_trigger"]==expected[c][n],(c,n,y["first_trigger"],expected[c][n])
if __name__=="__main__":
    name=sys.argv[1]
    if name.startswith("x"):fresh(name,int(sys.argv[2]),int(sys.argv[3]))
    else:replay(name,sys.argv[2:])

