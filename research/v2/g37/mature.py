"""Separate G37 extension. Keep early rescue, require more margin in sustained travel."""
from . import run as r
import argparse
base=r.build
# scale from a few strides to sustained travel, in integrated commanded metres
OPTIONS={"early":(.24,.13),"stride":(.40,.13),"travel":(.55,.13),
         "steady":(.70,.13),"reserve":(.55,.10),"coast":(.80,.11)}
def build(actor):
    if actor not in OPTIONS:return base(actor)
    distance,limit=OPTIONS[actor]
    s,k=base("sway")
    if "a[290]" in s[42258:]:raise ValueError("history overlap")
    s=r.replace(s,"    double incl=o[3]*o[3]+o[4]*o[4];", """
    /* Command integral indicates sustained straight walking, not measured travel.
       Stationary or turning motion clears the distance proxy. */
    a[290]=(o[48]>.05 && !s[590] && fabs(o[50])<.30 && fabs(o[49])<.04)?
        fmin(2.,a[290]+.02*o[48]):0.;
    double incl=o[3]*o[3]+o[4]*o[4];""")
    return r.replace(s,"a[107]>.135*.135",f"a[290]>{distance} && a[107]>{limit}*{limit}"),k

def init(names,ext,model):
    r.build=build
    original(names,ext,model)
original=r.init
r.init=init
r.build=build

if __name__=="__main__":
    # Do not alter the original driver's plan or files.
    p=argparse.ArgumentParser()
    p.add_argument("label",choices=["near","dev","drive","holdmain","holdstress","holddrive","holdmat"])
    p.add_argument("actors",nargs="+")
    p.add_argument("--workers",type=int,default=10)
    p.add_argument("--model")
    a=p.parse_args()
    r.HERE=r.HERE/"phase"
    r.HERE.mkdir(exist_ok=True)
    r.run(a.label,a.actors,a.workers,a.model)
