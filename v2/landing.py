"""Anticipate relative sole speed before the support exchange.
The v2.quick shared feature cache is unchanged. Only use this correction
after an intervention. Clamp the combined action once, then run allocation.
"""
from . import elastic,quick,trial
import sys
def source():
    src=elastic.source()
    i=src.index('API int adaptive')
    j=src.index('static int update')
    src=src[:j]+src[j:i].replace('k[3]','20.')+(trial.ROOT/'v2/touchdown.c').read_text("utf8")+src[i:]
    assert src.startswith(trial.BASE)
    marker='''        u[i]=o[34+i]+clip1(z-o[34+i],.39);
    }
    if(allocate(u))return lockout(s,10);'''
    rep='''        u[i]=z;
    }
    soften_swing_v2(a,o,u,k[3],.42);
    for(int i=0;i<14;i++)u[i]=o[34+i]+clip1(u[i]-o[34+i],.39);
    if(allocate(u))return lockout(s,10);'''
    assert src.count(marker)==1 and src.count('int ready=recent')==1
    return src.replace(marker,rep).replace('int ready=recent','int ready=fabs(o[50])<.1 && fabs(o[49])<.025 && recent')
def grid():
    out={}
    for i,(th,ev,lim,rad,rate,slope,late) in enumerate([
            (.105,-.78,.25,.115,1.1,-.015,.058),(.105,-.76,.24,.114,1.,-.025,.069),
            (.102,-.79,.25,.109,.94,-.021,.061),(.103,-.82,.21,.116,1.1,-.015,.061),
            (.103,-.79,.25,.103,.87,-.032,.058),(.097,-.80,.215,.108,.94,-.02,.062)]):
        for j,s in enumerate((0.,.075,.15,.26,-.08)):
            out[f'l{i}{j}']=[th,ev,-.68,s,.75,rad,155,18,lim,rate,slope,late]
    return out
if __name__=='__main__':
    quick.run(sys.argv[1],source(),grid(),sys.argv[3:],int(sys.argv[2]))
