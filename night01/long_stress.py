"""Cross-package comparison under repeated physical exposures, separate from acceptance."""
import sys
from . import regress


def scenarios(which,first,n):
    assert which=="pressure"
    for seed in range(first,first+n):
        for world in ("nominal","substep","jitter","ankleMount+1","ankleMount-1",
                      "RLegHot20","LLegHot20","mixLoad"):
            yield seed,"cycle",world,0,False,"repeated"


if __name__=="__main__":
    regress.suite=scenarios
    regress.run(*sys.argv[1:4],*map(int,sys.argv[4:]))
