"""Export host reference frames for offline ARM replay only."""
import ctypes as c
import gzip,json,shutil,sys
zig='--zig' in sys.argv
from sim.frozen_env import Controller
from . import run as r

out=r.ROOT/"local"/"manual-board"
out.mkdir(exist_ok=True)
if zig:
    from .zig_compare import init
    init()
else:
    r.load()
assert r.identity()==json.loads((r.D/"manifest.json").read_bytes())
for n in ["walk","sit"]:
    src=gzip.decompress((r.F/(n+".c.gz")).read_bytes())
    if n=="walk":
        src+=b"\n"+(r.D/"manual.c").read_bytes()+b"\n"+(r.D/"bench.c").read_bytes()
    (out/(n+".c")).write_bytes(src)
r.lab.rt.params.tofile(out/"params.bin")
r.lab.gains.tofile(out/"gains.bin")
shutil.copyfile(r.D/"replay_board.py",out/"replay_board.py")
archive=json.loads((r.D/("zig_results.json" if zig else "results.json")).read_bytes())
r.mod.trial.argtypes=Controller._argtypes_
streams=[]
subset=archive[:19]
if zig:
    for name in ("rise","denied","revoke"):
        subset.append(next(x for x in archive[19:] if x["job"][0]==name and x["rows"]["manual"]["fall"]>=0))
for row in subset:
    name,hz,seed,floor,impulse,direction=row["job"]
    e,v=r.stream(name,hz,seed)
    log=r.np.zeros((len(e),10))
    frames=[]
    @Controller
    def capture(p,s,o,u):
        obs=c.string_at(o,61*8)
        rc=r.mod.trial(p,s,o,u)
        frames.append(obs+(c.string_at(u,14*8) if rc==0 else bytes(14*8)))
        return rc
    r.lab.policies["manual"]=capture
    r.mod.setup(3,e.ctypes.data,log.ctypes.data,None,None,r.seat.duck_action,r.seat.brake_transfer,None)
    def inject(x,*args):x[:,:3]=0
    y,*_=r.lab.simulate((seed,"walk",floor,120,direction,"hit",impulse),
                      "manual",length=len(e),extra=inject)
    ref=row["rows"]["manual"]
    assert r.sha(y.tobytes())==ref["trajectory"] and r.sha(log.tobytes())==ref["control"]
    streams.append([name,hz,len(e)])
    with (out/"frames.bin").open("wb" if len(streams)==1 else "ab") as f:
        f.write(e.tobytes()+log.tobytes()+b"".join(frames))
(out/"cases.json").write_text(json.dumps(streams))
print(sum(n for _,_,n in streams),"reference frames")
