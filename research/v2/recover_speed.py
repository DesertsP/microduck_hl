"""Does the drive need to slow after a correction? Restore the stride once
near-level, predicted pitch AND angular velocity remain inside a deadband.
No sensor model, timestamps, contact or material metadata enter the policy.
"""
from . import bridge,walk,refine
import sys

def source():
    src=walk.source()
    old="""    double target=trigger?1.:(a[22]>k[7]?.5:0.);
    a[23]+=bound(target-a[23],-.035,.20);"""
    new="""    /* k[3] controls return time, not initial risk. A very small
       negative k[2] is the constant-speed, yaw-matched control. */
    double target=trigger?1.:(a[22]>k[7]?.5:0.);
    if(k[3]>0. && a[22]>0.){
        int safe=fabs(a[25])<.076 && fabs(a[26])<.069 && fabs(o[1])<.94
                 && fabs(o[4])<.086 && !trigger;
        a[36]=bound(a[36]+(safe?1.:-2.),0.,38.);
        if(trigger)a[36]=0.;
        double recover=bound((a[36]-k[3])/8.,0.,1.);
        target*=1.-recover;
        if(k[6]<0. && recover>=1. && a[22]>k[7])a[22]=k[7];
    }else a[36]=0.;
    a[23]+=bound(target-a[23],-.035,.20);"""
    assert src.count(old)==1
    return src.replace(old,new).replace("if(trigger)a[22]=k[6]+k[7];","if(trigger)a[22]=fabs(k[6])+k[7];").replace(
        "double risk=(1.-k[3])*a[26]-k[3]*a[25];","double risk=a[26];")

def grid():
    out={}
    g=refine.grid()
    for i,base in enumerate(("r122","r112","r052")):
        for j,(keep,slow,release) in enumerate(((120,-.55,0),(120,-1e-12,0),(120,-.55,3),(120,-.55,10),
              (120,-.55,21),(-120,-.55,10),(-120,-.55,21),(120,-.75,10),(120,-.35,10),
              (155,-.68,20),(160,-.58,14),(120,.55,10))):
            k=g[base].copy()
            k[6],k[2],k[3]=keep,slow,release
            out[f"d{i}{j:02d}"]=k
    return out

if __name__=="__main__":
    bridge.run(sys.argv[1],grid(),source(),int(sys.argv[2]),"all",["v2.recover_speed",*sys.argv[1:]])
