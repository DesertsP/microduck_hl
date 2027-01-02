"""A75. Defer the first eligible direct warning to avoid the braking transient.
An unsafe early cue stays rejected for the remainder of the stop.
"""
from .moderate import law,versions
from .dual import load_fit
from .entry import *
from . import signature

def late(beta,blob):
    raw=law(beta,blob)
    match="accepted=tr[6]<=k[2]"
    assert raw.count(match)==1
    return raw.replace(match,"accepted=clock>=12. && tr[6]<=k[2]")

def panel(refs):
    cases={}
    for ref in refs:
        assert (OUT/ref/"complete.json").exists()
        if ref=="a65":
            d=data(ref)
            records=[d["code"][c] for c,v in d["a59-m00"].items() if v["trigger"]]
        else:records=read(ref)
        for row in records:
            if ref.startswith("x"):
                if row["direct"]<0:continue
            elif row["actor"]!="code":continue
            c=key(row)
            if c in cases:assert cases[c]["trajectory"]==row["trajectory"]
            cases[c]=row
    return cases

def study(name,refs,build=late,settings=versions):
    b=load_fit()
    cases=panel(refs)
    v=settings()
    routine(name,refs,v,b,build(b,gate_data()),cases=cases)

if __name__=="__main__":
    refs=sys.argv[2:] or ("a59","a60","a65","a68","x10")
    study(sys.argv[1],refs)

