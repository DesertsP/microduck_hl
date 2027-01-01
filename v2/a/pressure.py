"""A on fresh development perturbations, same terrain.panel mechanics."""
from . import runner, action
from .runner import *
from terrain import bench, panel
import itertools

def init_panel(source,save=False,extra=None):
    assert not save
    bench.commands=panel.joystick
    bench.source=panel.source
    old=bench.runscore
    def score(y,*args):
        row=old(y,*args)
        o=y[:,16:50]
        v=o[:,3]+np.clip(.07*(o[:,2]*o[:,4]-o[:,1]*o[:,5]),-.3,.3)
        sig=np.convolve(v,np.ones(6)/6)[:len(y)]
        avg=np.convolve(o[:,3],np.ones(10)/10)[:len(y)]
        row.update(risk=float(-sig.min()),lean=float(avg.max()),
            motion=float(-sig[y[:,94]>.025].min(initial=0.)))
        return row
    bench.runscore=score
    runner.storage=False
    runner.bench=b=panel.Panel()
    if source:
        dll=b.ctrl=ct.CDLL(str(compile_text("v2a",source)))
        dll.tune.argtypes=[ct.c_void_p];dll.tune.restype=None
        b.policies["adaptive"]=dll.adaptive

def cases(start,scale=1):
    for n in range(scale):
        p=start+400*n
        for s,t,k,v in panel.suite("stresses"):
            yield p+(s-9701000),t,k,v
        for s,t,k,v in panel.suite("forward"):
            yield p+200+(s-9702000),t,k,v

if __name__=="__main__":
    name=sys.argv[1];seed=int(sys.argv[2])
    if len(sys.argv)==3:
        run(name,{"code":None},list(cases(seed)),initializer=init_panel)
    else:
        path=Path(__file__).parent/sys.argv[3]
        run(name,dict(code=None,**json.loads(path.read_text())),list(cases(seed)),action.source(),initializer=init_panel)
        summarize(name)

