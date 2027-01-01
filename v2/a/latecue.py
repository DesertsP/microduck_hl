"""A76. Apply the A75 timing veto at each detector's first warning only."""
from . import timing
from .timing import *

def guarded(beta,blob):
    s=timing.source_c(beta,blob)
    assert s.count("if(cross<=2.1 && roll<=.055")==1
    s=s.replace("if(cross<=2.1 && roll<=.055", "if(clock>=12. && cross<=2.1 && roll<=.055")
    assert s.count("if(reverse>k[0] && crest>k[1]")==1
    return s.replace("if(reverse>k[0] && crest>k[1]", "if(clock>=12. && reverse>k[0] && crest>k[1]")

def compare_variants():
    v=fixed_variants()
    # Disable the supplementary cue. Verify against A75 on all common reruns.
    v["direct"]=[10.,*v["r00"][1:]]
    return v

def check_direct(name):
    d=data(name)
    checked=set()
    for ref in ("a75","a77"):
        if not (OUT/ref/"complete.json").exists():continue
        for c,y in data(ref)["m00"].items():
            if c not in d["direct"]:continue
            assert y["trajectory"]==d["direct"][c]["trajectory"],(ref,c)
            checked.add(c)
    print("direct comparison overlap",len(checked))
    for n,y in d.items():
        if n not in ("code","direct"):print("vs direct",n,*diff(d["direct"],y))

if __name__=="__main__":
    name=sys.argv[1]
    screen(name,sys.argv[2:] or ("a71","a72","a73"),options=compare_variants,create=guarded)
    check_direct(name)

