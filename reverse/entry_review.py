"""Verify B02 separately. Development only."""
import json,argparse
from .review import ROOT,load,paired
def main():
    p=argparse.ArgumentParser()
    p.add_argument("--save",action="store_true")
    save=p.parse_args().save
    by=load("entry")
    data={}
    for group,f in {
        "wood":lambda k:k[2]=="wood",
        "mat":lambda k:k[2]=="mat",
        "light":lambda k:k[2]=="wood" and k[1] in (21,25,30,34,36,41,"jitter"),
        "return":lambda k:k[2]=="wood" and k[1]=="returnLight",
        "speed16":lambda k:k[1]==160,
        "speed21":lambda k:k[1]==21 and k[2]=="wood",
        "combo":lambda k:k[3]=="combo",
    }.items():
        keys=[k for k in by["code"] if f(k)]
        data[group]={a:paired(by,keys,a) for a in ("cap","fade")}
        print(group,len(keys))
        for a in ("code","cap","fade"):
            r=data[group]["cap" if a=="code" else a]
            u=r["code" if a=="code" else "trial"]
            print(a,u["passed"],u["fall"],u["first2"],u["hard"],u["no_switch"],
                  round(u["p95"]["first_jump"],4),u["latency95"],
                  "-" if a=="code" else [len(r[k]) for k in ("new_fall","lost","post_fail")])
    path=ROOT/"entry_results.json"
    if save:
        with path.open("x",encoding="ascii") as f:json.dump(data,f,separators=(',',':'))
    else:assert json.loads(path.read_text())==json.loads(json.dumps(data))

if __name__=="__main__":main()
