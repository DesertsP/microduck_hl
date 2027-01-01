"""Focus on backward instability predictions that persist across horizons.
No test time lookup; tune separate development risk ranges using all surfaces.
"""
import itertools, sys
from . import bridge,walk

def grid():
    out={}
    for i,(th,rad,omega,slope,tail) in enumerate([
        (.092,.115,1.25,-.02,.09),(.092,.115,1.25,-.02,.085),(.095,.11,1.,-.03,.08),
        (.093,.11,1.,-.018,.075),(.097,.092,.9,-.02,.077),(.105,.101,.86,-.022,.073),
        (.085,.096,.94,-.008,.073),(.089,.114,.9,-.002,.085),(.092,.121,1.1,-.02,.082),
        (.102,.122,.98,-.014,.072),(.10,.115,.88,-.012,.064),(.105,.115,1.1,-.015,.058),
        (.11,.105,1.1,-.01,.069),(.10,.104,.93,-.02,.08),(.104,.094,1.3,-.03,.072),
        (.089,.11,1.35,-.02,.067)
    ]):
        for j,(amp,cap,slow,keep) in enumerate([(.86,.25,.52,97),(.82,.21,-.45,105),(.75,.25,-.55,120)]):
            out[f"r{i:02d}{j}"]=[th,.033,slow,0.,amp,rad,keep,18,cap,omega,slope,tail]
    return out

if __name__=="__main__":
    bridge.run(sys.argv[1],grid(),walk.source(),int(sys.argv[2]),"all",sys.argv)
