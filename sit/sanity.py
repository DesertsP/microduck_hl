"""Check disabled feedback against the unchanged upstream rise host."""
from . import bench as b
from .bench import HERE,ROOT,h,json
from unittest.mock import patch
for parent in ("original","unified"):
    path=ROOT/"v2/g37"/parent
    host=h.Harness((path/"merged.c").read_text(),json.loads((path/"lock.json").read_bytes())["sources"]["merged"][1])
    cfg={"stock":[0]*6}
    b.init((HERE/"window.c").read_text(),cfg,parent)
    for key in b.design(9919000,1):
        seed,w,prior,stress,kind,a,low=key
        value=b.work(key)[1]["stock"]
        sim=host.seat.sim
        reset=sim.reset
        def init(*args,**kwargs):
            c=reset(*args,**kwargs)
            b.apply(sim,c,a)
            if low:c.voltage=7.05
            return c
        with patch.object(sim,"reset",init):
            r,y=host.run(("rise",seed,w,prior,stress,kind),"candidate")
        assert r["trajectory"]==value["trajectory"]
    print(parent,"16 matching baselines")
