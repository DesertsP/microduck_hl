"""Development rescue attempts while balance remains within a small cone."""
from . import bridge as h
from pathlib import Path
import itertools,sys

def source():
    src=h.source()
    return src[:src.index('static int update(double*a')]+Path(__file__).with_suffix('.c').read_text('utf8')

def make():
    cfg={}
    for i,(th,rad,omega,slope,tail) in enumerate([
        (.092,.112,1.25,-1.,-1.),(.111,.123,1.3,-1.,-1.),
        (.095,.105,1.15,.004,.060),(.088,.114,1.,.012,.085),
        (.094,.115,1.25,-.02,.095),(.10,.11,1.2,.012,.115),
        (.102,.101,.83,-.1,.075),(.095,.088,.75,-.1,.09)]):
        for j,(g,lim,vel) in enumerate([(.82,.38,.35),(.74,.34,.0),(.86,.25,.52)]):
            cfg[f"w{i}{j}"]=[th,.033,vel,0.,g,rad,97,18,lim,omega,slope,tail]
    return cfg

if __name__=="__main__":
    cfg=make()
    h.run(sys.argv[1],cfg,source(),int(sys.argv[2]),sys.argv[3],sys.argv)
