from .run import HERE,identity,grid,build,require,digest,t
from pathlib import Path
import subprocess,sys,json

def lock(name):
    actors=[name,"G37","P37"]
    plan={label:grid(label)[0] for label in ("holdmain","holdstress","holddrive","holdmat")}
    require(sum(map(len,plan.values()))==6992,"grid")
    ids=[{k[0] for k in jobs} for jobs in plan.values()]
    require(len(set.union(*ids))==sum(map(len,ids))==212,"overlap")
    t.verify()
    data=dict(candidate=name,inputs=identity(actors),driver=digest((HERE/"run.py").read_bytes()),
              protocol=digest((HERE/"PROTOCOL.md").read_bytes()),
              plan={k:digest(t.encode(v)) for k,v in plan.items()},
              parent=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip())
    with (HERE/"lock.json").open("xb") as f:f.write(t.encode(data)+b"\n")
    with (HERE/"source.c").open("xb") as f:f.write(build(name)[0].encode())

if __name__=="__main__":lock(sys.argv[1])
