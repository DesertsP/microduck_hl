"""A56. Require both IMU pitch rate and the fast angular-rate estimate
to agree after a forward crest. A separate direct counter-lean path
catches small negative-thrust oscillation. Never change motion commands.
"""
from .dual import *
from . import brakelock
from .rebound import candidates as reverse_events
from .crossing import study

def generate_confirm(beta,blob):
    s=generate(beta,blob)
    s=s.replace("if(tr[6]<=k[11] && -omega>=k[6] && -omega<=k[7] && roll<=k[5])", """
                double fast=body[41];
                if(tr[6]<=k[11] && fast<-.18 && -omega>=k[6] && -omega<=k[7] && roll<=k[5])""")
    return s

def settings():
    return {f't{i:02}':[.35,.41,tilt,.18,2.05,roll,.60,1.90,.067,.72,yaw,.145]
        for i,(tilt,roll,yaw) in enumerate(itertools.product(
            (.105,.110),(.047,.060),(.32,1.86)))}

def first(ref,b):
    """Two first eligible postures under fixed broad cue thresholds."""
    values={}
    for arc in (0,1):
        if arc:
            r,i,t,p,x,peak=study(ref)
            mask=(peak>.067)&(x[:,2]<.085)&(p[:,6]<.145)&(x[:,1]<-.24)&(x[:,0]>-.036)&(x[:,4]<=2.)
        else:
            r,i,t,p,x=reverse_events(ref)
            mask=(x[:,2]<.10)&(p[:,6]<.135)&(x[:,0]+.15*x[:,1]<-.055)&(x[:,4]<=2.)
        # C coefficient strings use 11 significant digits.
        exact=np.array([float("%.11g"%v) for v in b[arc]])
        scores=x@exact[:200]+exact[200]
        ix=np.flatnonzero(mask&(scores>(.41 if arc else .35)))
        idx=np.unique(i[ix],return_index=True)[1]
        for h in ix[idx]:
            a=r[i[h]];d=values.setdefault(key(a),[a,None,None])
            d[arc+1]=(t[h],p[h],x[h])
    return values

def approved(v,k):
    allow=[]
    for j,q in enumerate(v[1:]):
        if q is None:continue
        t,p,x=q
        if p[7]>k[10] or x[2]>k[5]:continue
        if j==0:
            if p[6]<=k[2] and -x[1]<=k[4]:allow.append(t)
        elif p[6]<=k[11] and x[41]<-.18 and k[6]<=-x[1]<=k[7]:allow.append(t)
    return min(allow) if allow else -1

def subset(refs,b,variants):
    out={}
    for ref in refs:
        for key0,q in first(ref,b).items():
            if any(approved(q,k)>=0 for k in variants.values()):out[key0]=q[0]
    return out

if __name__=="__main__":
    b=load_fit();v=settings();refs=sys.argv[2:] or REFS
    routine(sys.argv[1],refs,v,b,generate_confirm(b,gate_data()),cases=subset(refs,b,v))

