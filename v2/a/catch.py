"""Focused reversal and stop screens, preserving original stop scoring."""
from .rebound import *

def variants():
    return {f'z{i:02}':[10.,.062,0.,.18,0.,.1,.10,score,angle,.72,.8,.055]
        for i,(score,angle) in enumerate(itertools.product((.35,.41,.48),(.135,.16)))}

if __name__=="__main__":
    b=fixed();b[1]=target()
    v=variants()
    cases=selected(REFS,b,v)
    routine(sys.argv[1],REFS,v,b,program(b),cases=cases)

