"""Examine how much authority to give the foot-placement correction.

Only development seeds at this stage. Adjust advance in the direction
of travel, optionally reuse q09's own yaw correction. A zero correction
preserves all of the original state and action history.
"""
from . import window, bridge
import sys
import itertools

def source():
    c=window.source()
    old="if(o[48]>.055)v[48]=bound(o[48]*(1.-a[23]*k[2]),.055,o[48]);"
    new="""
    double speed=fabs(k[2]);
    int reorient=(k[2]<0.);
    if(o[48]>.055){
        double amount=a[23]*speed;
        v[48]=bound(o[48]*(1.-amount),.055,o[48]);
        if(reorient && !s[590] && fabs(o[50])<.06){
            /* Correct accumulated yaw bias only while following a straight
               command. Reuse the base controller's current yaw estimate. */
            v[50]=bound(.15-3.6*s[160]-.18*s[161]-3.2*s[168]-4.8*s[167],-.65,.65);
            v[49]=bound(.009-1.5*s[167]-.2*s[168],-.032,.032);
        }
    }"""
    if c.count(old)!=1:raise ValueError("source version")
    return c.replace(old,new)

def grid():
    # (trigger level, maximum admitted tilt proxy, angular rate and late envelope).
    gates=[(.102,.101,.83,.075),(.108,.112,1.,.06),(.116,.117,.94,.075),(.12,.125,.9,.065)]
    out={}
    settings=[(.82,.38,.35,97),(.80,.18,-.4,110),(.92,.16,-.55,130),(.74,.30,-.33,100),
              (.82,.24,.52,145),(.68,.33,.21,90),(.9,.18,.3,115),(.82,.38,-.35,97)]
    for i,(th,rad,om,tail) in enumerate(gates):
        for j,(g,lim,vel,dur) in enumerate(settings):
            out[f"m{i}{j}"]=[th,.033,vel,0.,g,rad,dur,18,lim,om,-.1,tail]
    return out

if __name__=="__main__":
    bridge.run(sys.argv[1],grid(),source(),int(sys.argv[2]),"all",sys.argv)
