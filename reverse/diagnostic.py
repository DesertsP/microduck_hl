"""Shared-prefix finite-difference check and independent forward path audit."""
import argparse
import json
import numpy as np
from terrain.bench import Bench,inputs
from .lab import ROOT,install

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--save",action="store_true")
    a=p.parse_args()
    chosen=json.loads((ROOT/"choice.json").read_text())["name"]
    b=Bench(adaptive=False)
    lib=install(b,chosen)
    slopes={}
    for seed in range(9900200,9900216):
        x,_=inputs(seed,350,0.,noise=True)
        for actor in ("code",chosen):
            actions={}
            prefix=None
            for speed in [19,21,34,36,39,41,144,146]:
                b.rt.sim.reset(seed,seed%4,"export")
                x[50,0]=-speed/1000.
                y=b.rt.sim.run(b.policies[actor],x[:51],b.rt.params)
                assert len(y)==51 and not np.any(y[:,15])
                if prefix is not None:assert np.array_equal(prefix,y[:50])
                prefix=y[:50].copy()
                actions[speed]=y[50,64:78].copy()
            for k in (20,35,40,145):
                value=float(np.rad2deg(abs(actions[k-1]-actions[k+1]).max()))
                slopes.setdefault(str(k),{}).setdefault(actor,[]).append(value)
    checks=[]
    for seed in range(9900220,9900224):
        for task in ("short14","short20","short30","turnL","turnR","pivot","lateral"):
            for stress in ("base","combo"):
                u=b.run(seed,task,"wood",stress)
                v=b.run(seed,task,"wood",stress,chosen)
                assert u["trajectory"]==v["trajectory"]
                checks.append([seed,task,stress,u["trajectory"]])
    out={"candidate":chosen,"stat":"max joint target delta deg, first frame, +/-0.001 m/s",
         "seeds":[9900200,9900215],"probes":slopes,"nonreverse_equal":checks}
    if a.save:
        with (ROOT/"probes.json").open("x",encoding="ascii") as f:json.dump(out,f,indent=1)
    else:assert json.loads((ROOT/"probes.json").read_text())==out
    for k,t in slopes.items():print(k,{a:np.round(np.percentile(v,[0,50,100]),4) for a,v in t.items()})
    print("identical",len(checks))

if __name__=="__main__":main()
