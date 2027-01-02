"""OFFLINE-ONLY counterfactual teacher probe. Never linked to deployment."""
from .runner import *
from .trials import subset
from . import runner,policy
from sim.frozen_env import Controller
from sim.native import checked,verify
from pathlib import Path

def setup(source,save,extra):
    init(source,save,extra)
    import onnxruntime as ort
    opts=ort.SessionOptions();opts.intra_op_num_threads=1
    path=Path(os.environ["VELSTAND"])
    session=ort.InferenceSession(checked(path,verify()[2]["model/policy.onnx"]),providers=["CPUExecutionProvider"],sess_options=opts)
    @Controller
    def query(_p,_s,obs,a):
        try:
            x=np.ctypeslib.as_array(obs,(61,)).astype("f")
            np.ctypeslib.as_array(a,(14,))[:]=session.run(["actions"],{"obs":x[None]})[0][0]
            return 0
        except Exception:
            return 1
    lib=runner.bench.ctrl
    lib.register_query.argtypes=[ct.c_void_p]
    lib.register_query.restype=None
    lib.keep=query
    lib.register_query(query)

def source():
    c=(policy.DIR/"impulse.c").read_text()
    c=c[:c.index("    double v[65];")]+"""
    double answer[14];
    if(!teacher_fn || teacher_fn(p,s,o,answer))return lockout(s,60);
    for(int i=0;i<14;i++){
        int j=i>=9?i-9:i;
        if(k[7]==1. && (j<2 || j>4))continue;
        if(k[7]==2. && (j<2 || j>3))continue;
        double proposal=answer[i];
"""+c[c.index("        double change="):]
    return (PKG/'controller.c').read_text(encoding="utf8")+"""
typedef int (*probe)(const double*,double*,const double*,double*);
static probe teacher_fn;
API void register_query(probe fn){teacher_fn=fn;}
"""+c

def variants():
    for i,(th,lim,dur) in enumerate(__import__('itertools').product((.10,.12,.14,.16),(.18,.5),(4,500))):
        yield f"q{i:02}",[th,.07,1.,lim,lim,.25,dur,0,1,0,0,0]
if __name__=="__main__":
    name=sys.argv[1]
    run(name,dict(variants()),list(subset(theta=.099)),source(),initializer=setup)
    summarize(name)

