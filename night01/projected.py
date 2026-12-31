"""Keep the old study unchanged. Test the corrected pulse formulas on the actual package."""
import sys
from pathlib import Path
from . import frozen, transfer, decelerate as decel


def init(group):
    transfer.init("11-1:5")
    decel.sim=transfer.sim
    root=Path("runs/build/assembly14")
    assert "#define bound(" in (root/"controller.c").read_text()
    lib,base=frozen.open_package(root)
    decel.actors={}
    for k in group.split(","):
        p=base.copy()
        p[2]=-int(k)
        decel.actors[k]=(lib.control,p)


if __name__=="__main__":
    decel.init=init
    decel.run(*sys.argv[1:4],*map(int,sys.argv[4:]))
