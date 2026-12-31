"""Development only. Pair 50 stop sequences with two types of opposing offsets."""
import sys
from . import regress,transfer

base = regress.init

def init(packages):
    base(packages)
    for angle in [-.5,.5]:
        transfer.worlds[f"ankleMount{angle:+}"]={"zero":[[4,13],[angle,-angle]]}

def cases(kind, first, n):
    assert kind=="ankles"
    for seed in range(first,first+n):
        for world in ("nominal","ankleMount-0.5","ankleMount+0.5",
                      "ankleMount-1","ankleMount+1","ankleRead-1","ankleRead+1"):
            yield seed,"cycle",world,0,False,"ankles"

if __name__=="__main__":
    regress.suite=cases
    regress.init=init
    regress.run(*sys.argv[1:4],*map(int,sys.argv[4:]))
