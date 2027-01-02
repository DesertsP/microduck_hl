"""Apply the same full comparison to causal changes in post-turn braking."""
from . import competition as c
import argparse
from .ab_history import guard

original=c.versions
labels=("G33","G37")


def versions(names):
    plain=[k for k in names if k not in labels]
    selected=original(plain) if plain else {}
    return {k:guard.build(k) if k in labels else selected[k] for k in names}


# The parent and spawned workers both select from predeclared code only.
c.POOL.update({k:("guard",k) for k in labels})
c.versions=versions


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("batch")
    p.add_argument("suite",choices=["main","stresses","forward","second","edge","sentinel"])
    p.add_argument("actors",nargs="+",choices=list(c.POOL))
    p.add_argument("--workers",type=int,default=6)
    a=p.parse_args()
    c.assemble(a.suite,a.actors,a.workers,a.batch)
