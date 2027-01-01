"""A11. Reduce peak push only under high-speed measured backward lean."""
from .action import *
def source(path=OUT/"a03"/"local2.npz"):
    code=(policy.DIR/'route.c').read_text()
    code=code.replace("fabs(o[4])<k[8]","fabs(o[4])<.21").replace("desired[48]+=sc*(.115-.35*o[48]);","""
        double hold=bound((risk-.037)*15.,0.,1.);
        a[46]+=clip1(hold-a[46],.25);
        desired[48]+=sc*(.115-.35*o[48]);
        if(o[48]>.20)desired[48]-=a[46]*(o[48]-.20)*k[8];
    }else{
        a[46]=0.;""")
    return local.source(path,code).replace('(o[i]-meanA[i])','(desired[i]-meanA[i])')

def variants():
    return {f'h{i:02}':[th,depth,1.,lim,lim,.18,400,1.,reduce,.9,heading,1.]
            for i,(th,lim,depth,heading,reduce) in enumerate(itertools.product(
                (.10,.11),(.14,.18),(.01,.03),(.4,.85),(.58,1.15)))}

if __name__=="__main__":
    group=sys.argv[2]
    cases=subset(group,.10)
    name=sys.argv[1]
    run(name,variants(),cases,source())
    summarize(name,None if group=="train" else group)

