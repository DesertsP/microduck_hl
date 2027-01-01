"""A59. Early reversal during a straight stop only.
Reject late first warnings, off-axis spin and slow negative drift.
"""
from .dual import *

def law(beta,blob):
    s=generate(beta,blob)
    start=s.index('/* Two causal admission')
    end=s.index('static double cfgA[12]',start)
    s=s[:start]+"""/* Straight stop, one decision on first backward swing.
 * k[0] risk threshold, [1] transverse gyro norm cap, [2] tilt cap,
 * [3] action authority, [4:7] pitch-rate cap, roll cap and rate floor,
 * [7] latest brake sample, [8] late pitch veto, [9] table interpolation,
 * [10] preceding yaw limit, [11] predicted backward lean threshold.
 */
""" + s[end:]
    start=s.index("        if(clock<=21.")
    end=s.index("        if(accepted)a[28]",start)
    s=s[:start]+"""
        int accepted=0;
        if(!a[246] && clock>=3. && clock<=k[7] && tr[7]<=k[10] &&
           tr[6]<.135 && roll<.10 && fabs(o[2])<=2. && omega<-.30 &&
           o[3]+.15*omega < -k[11] && o[3]>-.104 &&
           forecastA(body,reverseA)>k[0]){
            a[246]=1.;
            double transverse=sqrt(o[0]*o[0]+o[2]*o[2]);
            accepted=tr[6]<=k[2] && roll<=k[5] && transverse<=k[1] &&
                     -omega>=k[6] && -omega<=k[4] && o[3]>-k[8];
        }
""" +s[end:]
    s=s.replace("a[28]=a[246]=a[247]=a[250]=0.;","a[28]=a[246]=0.;")
    start=s.index("static const double crestA")
    end=s.index("/* Straight stop",start)
    return s[:start]+s[end:]

def versions():
    return {f'm{i:02}':[.35,cross,tilt,.18,hi,roll,lo,stop,back,.72,.32,.055]
        for i,(tilt,hi,lo,cross,roll,stop,back) in enumerate((
            (.110,2.05,.55,2.1,.055,30.,.104),
            (.110,2.00,.60,1.8,.05,30.,.095),
            (.110,1.85,.50,2.0,.055,28.,.100),
            (.105,2.00,.60,1.9,.05,27.,.095),
            (.105,1.75,.70,1.7,.045,25.,.09),
        ))}

def base_set():
    cases={}
    for name,v in (("a47","v01"),("a53","v01"),("a54","a47-v01"),("a55","a47-v01")):
        assert (OUT/name/"complete.json").exists()
        data0=data(name)
        for k,y in data0[v].items():
            if y["trigger"]:cases[k]=data0["code"][k]
    return cases

if __name__=="__main__":
    b=load_fit()
    routine(sys.argv[1],("a47","a53","a54","a55"),versions(),b,law(b,gate_data()),cases=base_set())

