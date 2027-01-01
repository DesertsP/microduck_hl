"""A46. Velocity-aware first cue acceptance and neutral rearm."""
from .decline import *

def limited(beta,blob=None):
    s=responsive(beta,blob)
    s=s.replace("eligible && tr[6]<k[8] && fabs(o[4])<k[6]",
         "eligible && tr[6]<(moving?.117:.145) && fabs(o[4])<(moving?.126:.085)")
    a=s.index("    if(tr[3]<.02 && fabs(o[3])<.07)a[246]=0.;")
    b=s.index("    if(danger==2",a)
    s=s[:a]+"""
    /* Rapid movement or a large cross-axis rate reduces the time available
       to alter a swing. Reject this cue and wait for neutral posture. */
    if(tr[3]<.055 && hypot(o[3],o[4])<.075){
        a[251]+=1.;
        if(a[251]>=16.)a[246]=0.;
    }else a[251]=0.;
    if(danger==1 && a[28]<=0.){
        double slow=bound((.20-o[48])/.065,0.,1.);
        double extra=k[6]*slow;
        double cross=hypot(o[0],o[2]);
        if(cross>k[2]+1.75*extra || omega>k[5]+1.35*extra ||
           tr[6]>k[8]+.022*extra || fabs(o[4])>k[4]+.05*extra)a[246]=1.;
        if(a[246])danger=0;
    }
""" +s[b:]
    s=s.replace("double adjust=k[2]*rate+k[4]*spread;","double adjust=0.;")
    return s

def variants():
    return {f'p{j:02}':[.29,.062,rot,.18,roll,.1,1.,10.,angle,.72,.8,.067]
        for j,(rot,roll,angle) in enumerate((
            (1.6,.040,.100),(1.9,.042,.100),(1.8,.040,.107),(1.5,.055,.102),
            (1.6,.045,.112),(2.2,.040,.110),(1.9,.06,.106),(1.5,.050,.114)))}

def samples(beta,v,refs):
    dv={n:[*k[:2],1.,*k[3:7],10.,.117,*k[9:]] for n,k in v.items() if k[0]<1.}
    cases=common_set(refs,beta,dv) if dv else {}
    bv={n:[*k[:6],.085,k[7],.145,*k[9:]] for n,k in v.items() if k[7]<1.}
    if bv:cases.update(subset(refs,beta,bv))
    return cases

def active_only(group,beta,v):
    # Exact predicate up to first trigger only. If a cue is rejected, the
    # lower bound deliberately retains every later eligible crossing too.
    selected={}
    for ref in group:
        r,i,t,p,x=readings(ref)
        score=x@beta[0,:-1]+beta[0,-1]
        common=keep(p,x,True)&(p[:,6]<.1171)&(p[:,5]>-1.021)
        yes=np.zeros(len(i),bool)
        for k in v.values():
            extra=k[6]*np.clip((.20-p[:,9])/.065,0,1)
            yes|=(score>k[0]-.0001)&(p[:,3]>k[1]-.0001)&(np.hypot(x[:,3],x[:,4])<=k[2]+1.75*extra+.0001)&(p[:,5]<=k[5]+1.35*extra+.0001)&(p[:,6]<=k[8]+.022*extra+.0001)&(x[:,2]<=k[4]+.05*extra+.0001)
        for h in np.unique(i[yes&common]):selected[key(r[h])]=r[h]
    return selected

if __name__=="__main__":
    b=fixed();b[1]=compile_fit()
    refs=sys.argv[2:] or REFS;v=variants()
    routine(sys.argv[1],refs,v,b,limited(b),cases=active_only(refs,b,v))

