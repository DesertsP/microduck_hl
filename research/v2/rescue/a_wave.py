"""Add the early-warning ablation, keeping the same development harness."""
from . import competition as c
from .guarded import versions as other
from .ab_history import guard_a
import argparse


def versions(names):
    others=[k for k in names if k!="GA"]
    chosen=other(others) if others else {}
    return {k:guard_a.build(k) if k=="GA" else chosen[k] for k in names}


c.POOL.update({"GA":("guard_a","GA")})
c.versions=versions


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("batch")
    p.add_argument("suite",choices=["main","stresses","forward","second","edge","sentinel"])
    p.add_argument("actors",nargs="+",choices=list(c.POOL))
    p.add_argument("--workers",type=int,default=7)
    a=p.parse_args()
    c.assemble(a.suite,a.actors,a.workers,a.batch)
