"""Braking only, after a measured crest and a moderate downward pitch rate.
One decision per stop. A rejected take-over cannot apply late in a tail spin.
"""
from .decline import *

def recovery(beta,blob=None):
    s=responsive(beta,blob)
    a=s.index("        if(moving && tr[3]>k[1]")
    b=s.index("        if(braking &&",a)
    s=s[:a]+s[b:]
    a=s.index("    if(tr[3]<.02 && fabs(o[3])<.07)a[246]=0.;")
    b=s.index("    if(danger){",a)
    s=s[:a]+"""
    if(!braking)a[246]=0.;
    if(danger==2 && fabs(o[2])>2.)danger=0;
    if(danger && a[28]<=0.){
        if(-omega<k[2] || -omega>k[4] || fabs(o[4])>k[5] || tr[7]>k[1])a[246]=1.;
        if(a[246])danger=0;
    }
""" +s[b:]
    # No movement overrides. A new command smoothly yields to q09.
    a=s.index("    if(moving && !s[590]")
    b=s.index("    double q[51]",a)
    s=s[:a]+s[b:]
    a=s.index("        if(i<5 || i>=9){")
    b=s.index("        a[1+i]+=clip1(",a)
    s=s[:a]+s[b:]
    s=s.replace("if((!forward && !braking) || (forward && fabs(o[50])>=.32))a[28]=0.;",
        "if(!braking)a[28]=0.;")
    return s

def settings():
    return {f'k{n:02}':[10.,turn,rate,.18,hi,roll,.085,.41,.145,.72,.8,.067]
        for n,(turn,rate,hi,roll) in enumerate((
            (.32,.9,1.90,.06),(1.86,.9,1.90,.06),
            (.32,1.,1.80,.05),(1.86,1.,1.80,.05),
            (.32,.9,2.20,.06),(1.86,.9,2.20,.06),
        ))}

def first_only(refs,b,v):
    out={}
    for ref in refs:
        r,i,t,p,x,peak=study(ref)
        score=x@b[1,:200]+b[1,200]
        for k in v.values():
            valid=(peak>k[11])&(x[:,2]<k[6])&(p[:,6]<k[8])&(score>k[7])&(x[:,1]<-.24)&(x[:,0]>-.036)&(x[:,4]<=2.)
            # Screen includes the first warning plus near-precision boundaries.
            ix=np.flatnonzero(valid)
            _,at=np.unique(i[ix],return_index=True)
            z=ix[at]
            use=(p[z,7]<=k[1])&(-x[z,1]>=k[2])&(-x[z,1]<=k[4])&(x[z,2]<=k[5])
            for h in i[z[use]]:out[key(r[h])]=r[h]
            near=valid&((np.abs(score-k[7])<.0001)|(np.abs(x[:,1]+k[2])<.0001)|(np.abs(x[:,1]+k[4])<.0001))
            for h in i[near]:out[key(r[h])]=r[h]
    return out

if __name__=="__main__":
    b=fixed();b[1]=compile_fit()
    refs=sys.argv[2:] or REFS;v=settings()
    routine(sys.argv[1],refs,v,b,recovery(b),cases=first_only(refs,b,v))

