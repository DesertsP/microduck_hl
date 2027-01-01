"""A45. Intervene on the downward branch of pitch after a forward stop crest.
Reject a late takeover once the torso has swung appreciably backward.
"""
from .crossing import *

def responsive(beta,blob=None):
    s=entry(beta,blob).replace(cue(),cue_rebound())
    s=s.replace("if(eligible && tr[6]<.117 && fabs(o[4])<.126){","""
    if(!braking)a[250]=0.;
    else if(clock<=21. && tr[6]<.18 && fabs(o[3])<.168 && fabs(o[4])<.154)
        a[250]=fmax(a[250],o[3]);
    if(eligible && tr[6]<k[8] && fabs(o[4])<k[6]){""")
    s=s.replace("if(braking && tr[4]>k[11] && o[3]>.035 && o[3]<.15 && fabs(omega)<1.3)",
        "if(braking && clock<=50. && a[250]>k[11] && omega<-.24 && o[3]>-.036)")
    s=s.replace("double authority=a[245]==2.?.18:k[3];","double authority=k[3];")
    assert "a[250]>k[11]" in s
    return s

def subset(refs,b,v):
    out={}
    for ref in refs:
        r,i,t,p,x,peak=study(ref)
        score=x@b[1,:200]+b[1,200]
        valid=(x[:,1]<-.23999)&(x[:,0]>-.03601)&(x[:,4]<2.001)
        keep=np.zeros(len(i),dtype=bool)
        for k in v.values():
            keep|=(peak>k[11]-.0001)&(x[:,2]<k[6]+.0001)&(p[:,6]<k[8]+.0001)&(score>k[7]-.0001)
        for j in np.unique(i[keep&valid]):out[key(r[j])]=r[j]
    return out

def variants():
    return {f'i{j:02}':[10.,.062,0.,cap,0.,.1,.085,cut,.145,.72,.8,.067]
        for j,(cut,cap) in enumerate(itertools.product((.41,.47,.53),(.14,.18)))}

if __name__=="__main__":
    beta=fixed();beta[1]=compile_fit()
    v=variants();refs=sys.argv[2:] or REFS
    routine(sys.argv[1],refs,v,beta,responsive(beta),cases=subset(refs,beta,v))

