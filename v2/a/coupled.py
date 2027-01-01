"""A69. A59 direct feedback plus an earlier support-confirmed recovery."""
from .premise import *

def controller(beta,blob):
    s=generate(beta,blob)
    a=s.index("/* Two causal admission")
    b=s.index("static double cfgA[12]",a)
    s=s[:a]+"""/* Preserve A59 m00, and allow one supplementary response following a
 * low speed forward stop with adverse measured support and tilt history.
 * k[0,1] short and crest forecast floors, k[2] tilt limit, k[3] action,
 * k[4,5] rate and roll limits, k[6,7] knee separation and its mean,
 * k[8] cross-axis limit, k[9] interpolation exponent, k[10] tracking
 * error minimum, k[11] 120ms rearward projection minimum.
 */
""" +s[b:]
    a=s.index("        if(clock<=21.")
    b=s.index("        if(accepted)a[28]",a)
    s=s[:a]+"""
        if(clock<=21. && tr[6]<=.20 && fabs(o[3])<=.168 && roll<=.154)
            a[250]=fmax(a[250],o[3]);
        int accepted=0;
        if(clock<=30. && tr[7]<=.32 && fabs(o[2])<=2. && a[28]<=0.){
            double cross=sqrt(o[0]*o[0]+o[2]*o[2]);
            if(!a[246] && clock>=3. && tr[6]<.135 && roll<.10 &&
               omega<-.30 && o[3]+.15*omega<-.055 && o[3]>-.104 &&
               forecastA(body,reverseA)>.35){
                a[246]=1.;
                if(cross<=2.1 && roll<=.055 && -omega>=.55 && -omega<=2.05 &&
                   tr[6]<=.11)accepted=1;
            }
            /* Require measured knee separation, its persistence, and
               sustained servo lag. These are not measured support forces. */
            if(!accepted && tr[9]<.24 && clock>=7. && tr[6]<k[2] &&
               a[250]>.057 && o[3]<.052 && o[3]>-.072 &&
               omega<-.60 && omega>-k[4] && roll<k[5] &&
               body[41]<-.46 && a[250]-o[3]>.035 &&
               o[3]+.12*omega< -k[11] && cross<k[8] &&
               body[7]>k[6] && body[47]>k[7] && body[53]>k[10] &&
               forecastA(body,reverseA)>k[0] && forecastA(body,crestA)>k[1])
                accepted=1;
        }
""" +s[b:]
    return s

def controls():
    # A59 m00 known active controls, then newly diagnosed A64/A65 signals.
    d={}
    for ref,n in (("a59","m00"),("a60","m00"),("a64","a63-c01"),("a65","a59-m00")):
        assert (OUT/ref/"complete.json").exists()
        q=data(ref)
        for c,y in q[n].items():
            if y["trigger"]:d[c]=q["code"][c]
    return d

def program(name,chosen=variants,law=controller):
    b=fused.load_fit();v=chosen()
    normal=controls()
    for ref in REFS:
        obs=subset(ref,b,v)
        for n,d in obs.items():
            for c,(_,y) in d.items():normal[c]=y
    routine(name,REFS+("a59","a60","a64","a65"),v,b,law(b,gate_data()),cases=normal)
if __name__=="__main__":program(sys.argv[1])

