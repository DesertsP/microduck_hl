"""A71. One decision at the earliest A69 p00 support cue.
No subsequent intervention from a late supplemental crossing. A59 is retained.
"""
from . import coupled
from .coupled import *

def source_c(beta,blob):
    s=coupled.controller(beta,blob)
    a=s.index(' * k[0,1] short and crest')
    b=s.index('static double cfgA[12]',a)
    s=s[:a]+""" * On the first p00 crossing only, apply a second measured guard.
 * k[0] and k[1] minimum forecast scores, k[2] recent tilt ceiling,
 * k[3] authority, k[4] pitch rate cap, k[5] roll cap,
 * k[6,7] knee mismatch and its moving average minimum,
 * k[8] cross-axis rate cap, k[9] lookup decay, k[10] maximum
 * remaining forward pitch, k[11] minimum hip pitch separation.
 */
""" +s[b:]
    a=s.index('            if(!accepted && tr[9]')
    b=s.index('        if(accepted)a[28]',a)
    s=s[:a]+"""
            if(!accepted && !a[247] && tr[9]<.24 && clock>=7. && tr[6]<.136 &&
               a[250]>.057 && o[3]<.052 && o[3]>-.072 &&
               omega<-.60 && omega>-2.45 && roll<.070 &&
               body[41]<-.46 && a[250]-o[3]>.035 &&
               o[3]+.12*omega<-.112 && cross<2.35 &&
               body[7]>.215 && body[47]>.155 && body[53]>1.36){
                double reverse=forecastA(body,reverseA),crest=forecastA(body,crestA);
                if(reverse>.245 && crest>.44){
                    a[247]=1.;
                    if(reverse>k[0] && crest>k[1] && tr[6]<k[2] &&
                       omega>-k[4] && roll<k[5] && cross<k[8] &&
                       body[7]>k[6] && body[47]>k[7] && o[3]<k[10] &&
                       body[8]>k[11])accepted=1;
                }
            }
        }
""" +s[b:]
    return s

def fixed_variants():
    return {f'r{i:02}':[rv,cr,tilt,.18,rate,roll,knee,avg,cross,.72,cap,hip]
      for i,(rv,cr,tilt,rate,roll,knee,avg,cross,cap,hip) in enumerate((
         (.250,.445,.136,2.18,.057,.28,.19,2.1,.035,.035),
         (.255,.450,.133,2.12,.055,.30,.20,2.1,.035,.040),
         (.260,.460,.134,2.13,.060,.30,.23,2.1,.040,.045),
         (.280,.46,.132,2.15,.057,.31,.21,2.,.029,.070),
         (.280,.47,.130,2.10,.055,.32,.23,2.0,.025,.085),
         (.27,.48,.13,2.1,.06,.285,.23,2.15,.035,.060),
         (.30,.50,.13,2.10,.057,.32,.225,2.,.035,.075),
         (.29,.47,.125,2.05,.05,.31,.24,1.9,.03,.085)
      ))}

def screen(name,refs,options=fixed_variants,create=source_c):
    samples={}
    for ref in refs:
        assert (OUT/ref/"complete.json").exists()
        for c,q in data(ref)["code"].items():
            if c in samples:assert samples[c]["trajectory"]==q["trajectory"]
            samples[c]=q
    b=fused.load_fit()
    routine(name,refs,options(),b,create(b,gate_data()),cases=samples)
if __name__=="__main__":screen(sys.argv[1],sys.argv[2:] or ("a69","a70"))

