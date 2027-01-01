"""S01 separate speed and stride ablations on unmodified commands."""
from .trial import begin, BASE, ROOT, cases
import argparse

def source():
    return BASE+"\n"+(ROOT/"v2/speed.c").read_text(encoding="utf8")

SPEED={
    "cap14":[0,0,.14,.2,.03,.02,1,.12,.05,0,0,0],
    "adapt":[1,.096,.42,.25,.035,.018,1,.10,.08,0,0,0],
    "stride":[2,.096,.22,.25,.035,.018,1,.10,.08,0,0,0],
    "early":[1,.074,.35,.16,.028,.015,1,.15,.11,0,0,0]
}

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("batch")
    p.add_argument("--start",type=int,default=9610000)
    p.add_argument("--count",type=int,default=48)
    p.add_argument("--workers",type=int,default=5)
    p.add_argument("--only-cap",action="store_true")
    a=p.parse_args()
    subset={"cap14":SPEED["cap14"]} if a.only_cap else SPEED
    begin(a.batch,cases("main",a.start,a.count),dict(code=None,**subset),source(),
          a.workers,args=["v2.speed",a.batch,"--start",a.start,"--count",a.count,"--workers",a.workers]
                         +(["--only-cap"] if a.only_cap else []))
