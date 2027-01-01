"""Joint margin at first intervention. Distinguish uncertain support and
fast yaw rotation from impending pure fore/aft instability. Keep all q09
writes, including its own guards, when outside the correction envelope.
"""
from . import confident,legacy,quick,coverage
import sys

def source():
    src=confident.source()
    i=src.index('static int update')
    j=src.index('API int adaptive')
    h=src[i:j]
    # c070 drive envelope, plus explicit joint-movement and angular margins
    h=h.replace('k[10]','.006').replace('k[11]','-.010').replace('k[9]','1.68')
    h=h.replace('k[3]','1.10')
    h=h.replace('    if(trigger)a[22]', '''    /* A declined intervention stays declined until a calmer interval.
       No new burst in response to a late sample of the same transient. */
    int quiet=radius2<.0049 && rate2<.90 && risk<.076;
    if(a[271]>0.){
        if(quiet)a[271]-=1.;
        else a[271]=30.;
    }
    if(first && trigger){
        double sq=0.;
        for(int i=0;i<14;i++)if(i<5||i>=9){
            double r=o[i+34]-o[i+6];
            sq+=r*r;
        }
        int budget=fabs(o[2])<=k[9] && fabs(o[0])<=k[3] &&
                   sq<k[10]*k[10] && -o[3]>k[11];
        if(!budget)a[271]=30.;
        if(a[271]>0.)trigger=0;
    }
    if(trigger)a[22]''')
    assert 'int budget=' in h
    return src[:i]+h+src[j:]

def grid():
    out={}
    for i,(level,rate,yaw,resid,pose) in enumerate([
            (.110,1.12,1.75,.95,.04),(.11,1.0,1.55,1.1,.044),(.11,1.05,1.9,.95,.05),
            (.11,1.10,1.8,1.1,.055),(.11,1.15,1.8,.95,.055),(.11,1.18,1.8,.88,.044),
            (.11,1.12,1.7,.91,.046),(.11,1.20,1.65,.96,.047),(.11,1.12,1.65,1.10,.045),
            (.11,1.05,1.5,.80,.049),(.110,1.06,1.2,.78,.056),(.11,1.12,1.70,.78,.061),
            (.105,1.12,1.7,.99,.048),(.105,1.03,1.58,.88,.046),(.105,.98,1.8,.90,.05),
            (.105,.92,1.65,.86,.055),(.105,.9,1.36,.86,.045),(.105,1.10,1.32,.8,.043),
            (.112,1.08,1.67,.87,.052),(.112,1.16,1.5,.96,.049),(.112,1.02,1.75,.95,.046),
            (.108,1.10,1.82,.92,.042),(.108,.91,1.71,.96,.051),(.108,.93,1.25,.84,.057)
        ]):
        out[f'u{i:02d}']=[level,-.78,-.68,rate,.75,.117,155,18,.25,yaw,resid,pose]
    return out

def run(name,n):
    src=source()
    cfg=grid()
    for label,bank in [('motors',['bank_motor']),('loads',['bank_pressure','bank_endurance']),
                       ('initial',None),('wide',['bank_novel'])]:
        if not cfg:break
        tag=name+'_'+label
        if bank:quick.run(tag,src,cfg,bank,n)
        else:legacy.run(tag,src,cfg,n)
        cfg={k:cfg[k] for k in coverage.summary(tag)}
        print('remaining',label,list(cfg),flush=True)

if __name__=='__main__':run(sys.argv[1],int(sys.argv[2]))
