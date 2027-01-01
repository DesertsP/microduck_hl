"""Use identical three-way machinery with the original G37 and disjoint seeds."""
import sys
from . import unify as u, review
from .join import compose
from .run import HERE, digest,t,Path,subprocess,require

OUT=HERE/"original"
NAMES=("code","G37","merged")
standard_manifest=u.manifest

def merged():
    return compose("G37")

def manifest(start):
    result=standard_manifest(start)
    for name in ("original.py","ORIGINAL.md"):
        result["drivers"][name]=digest((HERE/name).read_bytes())
    return result

def configure():
    # The worker initializer and paired reader use the same named sources.
    for m in (u,review):
        m.FOLDER=OUT
        m.NAMES=NAMES
        m.compose=merged
        m.manifest=manifest

def freeze():
    d=manifest(9870000)
    d["parent"]=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip()
    OUT.mkdir(exist_ok=False)
    t.put(OUT/"lock.json",d)
    (OUT/"merged.c").write_bytes(merged()[0].encode())

if __name__ in ("__main__","__mp_main__"):
    configure()
if __name__=="__main__":
    action=sys.argv[1]
    if action=="freeze":freeze()
    elif action=="review":review.main("unified","--write" in sys.argv)
    elif action in u.PANELS:u.run(action,int(sys.argv[2]))
    else:raise ValueError(action)
