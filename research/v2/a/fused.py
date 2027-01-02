"""A63. One straight-stop supervisor with two early warning mechanisms."""
from .signature import *
from .confirm import first
from .dual import generate

def controller(beta,blob):
    s=generate(beta,blob)
    a=s.index("/* Two causal admission")
    b=s.index("static double cfgA[12]",a)
    s=s[:a]+"""/* One decision per warning on a measured stop following forward travel.
 * k[0] reversal score cutoff, [1] cross-rate cap, [2] late-tilt veto,
 * [3] command adjustment bound, [4] rate cap, [5] roll cap,
 * [6] minimum rate, [7] latest sample, [8] backward-lean cap,
 * [9] lookup exponent, [10] preceding yaw cap, [11] crest progress.
 */
""" +s[b:]
    a=s.index("        if(clock<=68.")
    b=s.index("        if(accepted)a[28]=1.;",a)
    s=s[:a]+"""
        if(clock<=k[7] && tr[7]<=k[10] && fabs(o[2])<=2. && a[28]<=0.){
            double cross=sqrt(o[0]*o[0]+o[2]*o[2]);
            int moderate=(cross<=k[1] && roll<=k[5] && -omega>=k[6] && -omega<=k[4]);
            if(!a[246] && clock>=3. && tr[6]<.135 && roll<.10 &&
               omega<-.30 && o[3]+.15*omega<-.055 && o[3]>-.104 &&
               forecastA(body,reverseA)>k[0]){
                a[246]=1.;
                if(moderate && tr[6]<=k[2] && o[3]>-k[8])accepted=1;
            }
            if(!a[247] && tr[6]<.145 && roll<.085 &&
               a[250]>.067 && omega<-.24 && o[3]>-.036 &&
               forecastA(body,crestA)>.41){
                a[247]=1.;
                /* Wait until current and smoothed rates agree. The current
                   measured posture must have departed from the crest. */
                /* Allow time for the crest to develop after the stop itself.
                   Veto large pre-stop excursions on the delayed leg. */
                if(moderate && clock>=8. && tr[6]<=k[2]+.010 &&
                   -omega>=.60 && -omega<=1.90 &&
                   body[41]<-.18 && body[40]-o[3]>k[11])accepted=1;
            }
        }
""" +s[b:]
    return s

def variants():
    return {f'c{i:02}':[.35,cross,tilt,.18,hi,roll,lo,stop,back,.72,yaw,res]
        for i,(cross,tilt,hi,roll,lo,stop,back,yaw,res) in enumerate((
            (2.1,.11,2.05,.055,.55,30.,.104,.32,.005),
            (1.8,.11,2.,.05,.60,30.,.095,.32,.005),
            (1.9,.105,2.,.05,.60,27.,.095,.32,.005),
            (1.75,.105,1.85,.045,.70,26.,.095,.32,.008),
            (2.1,.11,2.05,.055,.55,30.,.104,1.86,.005),
            (1.8,.11,2.,.05,.60,30.,.095,1.86,.005),
            (1.9,.105,2.,.05,.60,27.,.095,1.86,.005),
            (1.75,.105,1.85,.045,.70,26.,.095,1.86,.008),
        ))}

def eligible(z,k):
    times=[]
    for n,h in enumerate(z[1:]):
        if h is None:continue
        t,p,x=h
        if p[2]>k[7] or p[7]>k[10] or np.hypot(x[3],x[4])>k[1] or x[2]>k[5]:continue
        if not k[6]<=-x[1]<=k[4]:continue
        if n==0:
            if p[6]<=k[2] and x[0]>-k[8]:times.append(t)
        elif p[2]>=8. and p[6]<=k[2]+.010 and .60<=-x[1]<=1.90 and x[41]<-.18 and x[40]-x[0]>k[11]:times.append(t)
    return min(times) if times else -1

def claims(refs,b,v):
    out={}
    for ref in refs:
        if ref in ("x08","x09","x10","x11"):
            episodes=(unpack(z) for z in read(ref))
        else:episodes=first(ref,b).values()
        for z in episodes:
            if not any(eligible(z,k)>=0 for k in v.values()):continue
            c=key(z[0])
            assert c not in out
            out[c]=z
    return out

if __name__=="__main__":
    name=sys.argv[1];refs=tuple(sys.argv[2:]) or REFS+("x08","x09")
    b=load_fit();v=variants()
    obs=claims(refs,b,v)
    routine(name,refs,v,b,controller(b,gate_data()),cases={k:r[0] for k,r in obs.items()})
    d=data(name)
    for n,k in v.items():
        for c,y in d[n].items():
            expected=eligible(obs[c],k)
            assert expected==y['first_trigger'],(n,c,y['first_trigger'],expected)

