"""A43. Bounded geometric prediction in both detector and corrective law.
The frozen forecast helper uses measured gravity, gyroscope and joint velocity.
Its capped extrapolation is entirely independent of physical delay settings.
"""
from .entry import *
from .govern import trouble

def ahead(beta,blob=None):
    s=entry(beta,blob)
    s=s.replace("double adjust=k[2]*rate+k[4]*spread;","double adjust=0.;")
    s=s.replace("double desired[51];\n    for(int j=0;j<51;j++)desired[j]=o[j];",
         "double desired[61];\n    forecast(o,k[2],k[4],desired);")
    assert "forecast(o,k[2],k[4],desired);" in s
    return s

def variants():
    return {f'g{i:02}':[.29,.062,tau,lim,dt,9.,9.,.31,.117,.72,sc,.060]
        for i,(tau,dt,lim,sc) in enumerate(itertools.product(
            (.006,.013,.021,.032), (-.004,0.,.006), (.14,.18),(.55,.80)))}

if __name__=="__main__":
    beta=fixed()
    routine(sys.argv[1],REFS,variants(),beta,ahead(beta),cases=trouble())

