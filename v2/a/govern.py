"""A42. Risk-dependent command shaping during catch and active braking."""
from .entry import *

def trouble(extra=True):
    d=challenge()
    for name in ("a38","a39") if extra else ("a38",):
        assert (OUT/name/"complete.json").exists()
        b=data(name)
        a=b["code"]
        for n,v in b.items():
            if n=="code":continue
            for k,r in v.items():
                if set(r['hard'])-set(a[k]['hard']):d[k]=a[k]
    return d

def feedback(beta,blob=None):
    s=entry(beta,blob)
    s=s.replace("double adjust=k[2]*rate+k[4]*spread;","double adjust=0.;")
    s=s.replace("desired[48]+=sc*(.115-.35*o[48]);","""
        desired[48]+=sc*(.115-.35*o[48]);
        double severity=fabs(o[3])+.04*fabs(omega)+.01*fabs(o[2]);
        double warning=(severity-.077)*12.;
        if(warning<0.)warning=0.;
        if(warning>1.)warning=1.;
        a[249]=fmax(a[249]*.92,warning);
        double trim=bound(desired[48]-.13,0.,.14);
        desired[48]-=k[2]*a[249]*trim;
    }else if(braking){
        double v=clip1(o[3]+.065*omega,.13);
        double correction=v-clip1(v,.04);
        desired[48]+=k[4]*correction;""")
    assert "double severity=" in s
    return s

def variants():
    return {f'e{i:02}':[.29,.062,cut,lim,brake,9.,9.,.31,.117,.72,sc,.060]
        for i,(cut,brake,lim,sc) in enumerate(itertools.product(
            (0.,.35,.65,.92), (0.,.4,.8), (.14,.18),(.55,.8)))}

if __name__=="__main__":
    beta=fixed()
    merged=trouble()
    routine(sys.argv[1],REFS,variants(),beta,feedback(beta),cases=merged)

