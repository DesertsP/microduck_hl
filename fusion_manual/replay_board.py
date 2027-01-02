"""Offline test process. Reads only local fixture files and never connects to robotd."""
import ctypes as c
import json, time, math
from pathlib import Path

P=c.c_void_p
D=c.c_double
def doubles(raw):
    return (D*(len(raw)//8)).from_buffer_copy(raw)

p=doubles(Path("params.bin").read_bytes())
g=doubles(Path("gains.bin").read_bytes())
walk,seat=[c.CDLL("./"+name+".so",mode=c.RTLD_LOCAL) for name in ("walk","sit")]
for lib in (walk,seat):
    lib.duck_check.argtypes=[P,c.c_int]
    if lib.duck_check(p,len(p))!=1:raise ValueError("constants")
walk.tune.argtypes=[P]
walk.tune.restype=None
walk.tune(g)
walk.setup.argtypes=[c.c_int]+[P]*7
walk.setup.restype=None
walk.trial.argtypes=[P]*4
rows=[]
timing=[]
with open("frames.bin","rb") as f:
    for name,hz,n in json.loads(Path("cases.json").read_bytes()):
        events=doubles(f.read(12*n*8))
        expected=doubles(f.read(10*n*8))
        log=(D*(10*n))()
        state=(D*4096)()
        walk.setup(3,events,log,None,None,seat.duck_action,seat.brake_transfer,None)
        peak=0.
        bad=wrong=wait=fault=0
        for i in range(n):
            o=doubles(f.read(61*8))
            target=doubles(f.read(14*8))
            u=(D*14)()
            start=time.perf_counter_ns()
            rc=walk.trial(p,state,o,u)
            timing.append(time.perf_counter_ns()-start)
            wait+=rc==1
            fault+=rc==2
            j=i*10
            wrong+=log[j+3:j+10]!=expected[j+3:j+10]
            if rc==0:
                if not all(math.isfinite(v) for v in u):raise ValueError("nonfinite")
                error=max(abs(x-y) for x,y in zip(u,target))
                peak=max(peak,error)
                bad+=error>1e-6
        rows.append([name,hz,n,peak,bad,wrong,wait,fault])
    if f.read(1):raise ValueError("extra frames")
timing.sort()
print(json.dumps(dict(rows=rows,frames=len(timing),over20ms=sum(x>=20000000 for x in timing),
    ms=[timing[int((len(timing)-1)*q)]/1e6 for q in (.5,.95,.99,1)])))
