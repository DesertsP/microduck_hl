"""Repaired Q33R and a memory gate for G37. No changes to the original Q33."""
from . import competition as c, settle
from .ab_history import guard
import argparse
import re

NAMES = ("Q33R","P37")
base = settle.versions


def build(name):
    if name not in NAMES:
        raise ValueError("unsupported variant")
    parent = "G33" if name=="Q33R" else "G37"
    src,knobs = guard.build(parent)
    # Vibration history is indexed indirectly. Each of 20 channels occupies
    # nine doubles at indices 110..289 of the local array of size 296.
    if ("double *h=a+110+j*9" not in src or
        not re.search(r"#define VCHAN\s+20\b",src) or "a[290]" in src):
        raise ValueError("unexpected history layout")
    if name=="Q33R":
        damaged,_ = settle.build("Q33")
        block=settle.CONFIRM
        return guard.replace(damaged,block,block.replace("a[110]","a[290]")),knobs
    # Keep G37's first turn-stop test and cooldown. Do not use a[109]:
    # it tracks G37's one-shot post-turn decision.
    before="    if(wake_b(o,a))a[22]=218.+13.;"
    code=guard.replace(settle.MEMORY,
        "    double estimate=assess_b(o,a);\n    int wake=fire_b(o,estimate,k,a);",
        "    int wake=wake_b(o,a);")
    if any(f"a[{i}]" in src[42258:] for i in (107,108)):
        raise ValueError("memory in use")
    return guard.replace(src,before,guard.replace(code,"fabs(k[7])","13.")),knobs


def versions(names):
    selected=[k for k in names if k not in NAMES]
    chosen=base(selected) if selected else {}
    return {k:build(k) if k in NAMES else chosen[k] for k in names}


c.POOL.update({k:("repaired",k) for k in NAMES})
c.versions=versions


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("batch")
    p.add_argument("suite",choices=["main","stresses","forward","second","edge","sentinel"])
    p.add_argument("actors",nargs="+",choices=list(c.POOL))
    p.add_argument("--workers",type=int,default=6)
    a=p.parse_args()
    c.assemble(a.suite,a.actors,a.workers,a.batch)
