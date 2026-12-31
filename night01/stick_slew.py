"""Input-shaping sensitivity, not a controller change. Every segment is still
scored against the full step request. Never interpolate the final stop command."""
import sys
from . import regress,joystick,stick_range

def trace(seed,d):
    mode, cmd = d.split("_")
    x,segments = stick_range.trace(seed, cmd)
    ticks=int(mode)
    if ticks:
        for i,j,vec in segments:
            u=x[i-1,:3].copy()
            for k in range(ticks):
                x[i+k,:3]=u+(k+1)/ticks*(x[i+k,:3]-u)
    return x,segments

def init(packages):
    joystick.trace = trace
    stick_range.original(packages)

def cases(kind, first, n):
    assert kind=="slew"
    for i in range(first,first+n):
        stress=("substep","mixedFault","mixLoad","joint_mix","jitter","ankleMount-1","ankleMount+1","lowSagFloor")[(i+i//4)%8]
        for d in ("changeL","changeR"):
            for mode in (0,8,18):
                yield i,f"{mode}_{d}","nominal",0,False,"continuous"
                yield i,f"{mode}_{d}",stress,0,False,"compound"

if __name__=="__main__":
    regress.init=init
    regress.suite=cases
    regress.run(*sys.argv[1:4],*map(int,sys.argv[4:]))
