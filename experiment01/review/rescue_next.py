"""Independent follow-up and held-out batches. Never use formal traces."""
from pathlib import Path
import hashlib,sys
from . import rescue as lab
from ..build import compile_c
from .. import omni

original=lab.build
def build():
    base,_=original()
    text=base.read_text(encoding="ascii")
    text+=Path("experiment01/review/forecast.h").read_text(encoding="ascii")+"\n"
    for k in range(19,31):
        text+=f"API int test{k}(const double*p,double*s,const double*o,double*u){{return forecast_step(p,s,o,u,HEALTH,{k});}}\n"
    path=Path("runs/build")/("advance_"+hashlib.sha256(text.encode()).hexdigest()[:12]+".c")
    if not path.exists():
        with path.open("x",encoding="ascii",newline="\n") as f:f.write(text)
    assert path.read_text(encoding="ascii")==text
    return path,compile_c(path)


def plan(key):
    if key=="rescueDelay":
        actors=["code",1,3,5,6,7,8,*range(19,31)]
        for seed in range(722000,722040):
            yield (seed,"cycle",0.,None,"nominal",6,1,0,actors)
    else:raise ValueError(key)


if __name__=="__main__":
    record_start=lab.start
    lab.start=lambda key,cmd:record_start(key,cmd.replace("review.rescue ","review.rescue_next ",1))
    lab.build=build
    lab.plan=plan
    assert __debug__
    lab.run(sys.argv[1],int(sys.argv[2]))
