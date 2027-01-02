"""Archive exactly one post-disclosure study variant before held-out evaluation."""
import sys, json
from pathlib import Path
from . import rescue_next, rescue_hold
from .rescue_fit import recorded,frozen

def pin(mode):
    assert mode in (5,8,18,22,24,25)
    assert not Path("runs/rescueCheck").exists()
    src,dll=rescue_next.build()
    dev={}
    for name in ("rescueFit","rescueScan","rescueDelay","rescuePanel"):
        folder=Path("runs")/name
        assert (folder/"summary.json").is_file()
        dev[name]=frozen.digest(folder/"summary.json")
    panel=json.loads(Path("runs/rescuePanel/design.json").read_bytes())
    assert mode in panel["actors"] and panel["source"]==frozen.digest(src)
    row=dict(mode=mode,source=frozen.digest(src),entry="test"+str(mode),
             time=recorded.now(),research_only=True,development_digest=dev,
             hold=frozen.digest(Path(rescue_hold.__file__)),
             original=frozen.digest(Path("experiment01/release/night01_main/constants.bin")),
             feedback=frozen.digest(Path("runs/rescueFit/coeff.bin")))
    dest=Path("experiment01/review/rescue_study.c")
    with dest.open("xb") as f:f.write(src.read_bytes())
    with rescue_hold.LOCK.open("x") as f:json.dump(row,f,indent=1)

if __name__=="__main__":
    assert __debug__
    pin(int(sys.argv[1]))
