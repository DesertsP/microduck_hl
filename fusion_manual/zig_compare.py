"""Recheck controllers built with the board's Zig CC, unchanged physics."""
from . import run as r
from concurrent.futures import ProcessPoolExecutor
import json

out=r.ROOT/"local/manual-board"
def init():
    r.load()
    w=r.ct.CDLL(str(out/"walk.dll"))
    s=r.ct.CDLL(str(out/"sit.dll"))
    q=r.ct.CDLL(str(out/"q12.dll"))
    for lib in [w,s,q]:
        lib.duck_check.argtypes=[r.P,r.ct.c_int]
        assert lib.duck_check(r.lab.rt.params.ctypes.data,r.lab.rt.params.size)==1
    w.tune.argtypes=[r.P]
    w.tune.restype=None
    w.tune(r.lab.gains.ctypes.data)
    w.setup.argtypes=[r.ct.c_int]+[r.P]*7
    w.setup.restype=None
    r.mod=r.frozen=w
    r.seat=s
    r.q12=q
    r.lab.policies.update(dict.fromkeys(r.ACTORS,w.trial))

if __name__=="__main__":
    init()
    with ProcessPoolExecutor(6,initializer=init) as pool:
        rows=list(pool.map(r.run,r.jobs(),chunksize=3))
    assert [x["rows"]["execution"] for x in rows]==[x["rows"]["execution"] for x in json.loads((r.D/"results.json").read_bytes())]
    (r.D/"zig_results.json").write_text(json.dumps(rows,indent=1)+"\n")
    print(len(rows))
