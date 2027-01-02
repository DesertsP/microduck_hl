"""Non-simulation arithmetic probes for the exact call patterns in the pinned engine."""
import ctypes as ct
import json
from pathlib import Path
import numpy as np
from . import direction,frozen,drive_engine,build
from .simulator import HERE


def check():
    engine=(HERE/"engine.c").read_text()
    driver=drive_engine.source()
    terms=[
        "clamp((goal[i]-d->qpos[j+1]-d->qpos[j+2])*c->kp*.166*p[0],-.97,.97)",
        "exp(-pow(fabs(v)/p[3],p[4]))",
        "clamp(u,c->low[i],c->high[i])",
        "clamp(queue[idx][j]-goal[j],-limit,limit)",
        "clamp(delayed-goal[i],-limit,limit)",
    ]
    for k in terms[:4]:
        assert k in engine
    assert terms[-1] in driver
    clamp=next(line for line in engine.splitlines() if line.startswith("static double clamp"))
    code="#include <math.h>\n"+clamp+"""
    typedef struct { double kp,low[14],high[14]; } Config;
    typedef struct { double qpos[35]; } Data;
    __declspec(dllexport) void probe(const double *a,double*out){
        Config cc,*c=&cc;
        Data dd,*d=&dd;
        int i=0,j=0,idx=0;
        double goal[14],queue[16][14],p[13];
        double v=a[4],u=a[7],limit=a[10],delayed=a[11];
        goal[i]=a[0];d->qpos[j+1]=a[1];d->qpos[j+2]=a[2];c->kp=a[3];
        p[0]=a[5];p[3]=a[6];p[4]=a[12];c->low[i]=a[8];c->high[i]=a[9];
        queue[idx][j]=a[13];
    """
    for i,t in enumerate(terms):
        code+=f"out[{i}]={t};\n"
    code+="}\n"
    fn=direction.library(code,"engine_arithmetic").probe
    fn.argtypes=[ct.c_void_p,ct.c_void_p]
    fn.restype=None
    a=np.random.default_rng(11).uniform([-1,-1,-.1,.2,-10,.2,.2,-2,-1,.1,.01,-1,1,-1],
        [1,1,.1,6,10,3,10,2,-.1,1,.2,1,3,1],(8192,14))
    values=np.zeros((len(a),len(terms)))
    for u,v in zip(a,values):
        fn(u.ctypes.data,v.ctypes.data)
    x=a.T
    targets=np.stack([np.clip((x[0]-x[1]-x[2])*x[3]*.166*x[5],-.97,.97),
        np.exp(-np.power(abs(x[4])/x[6],x[12])),np.clip(x[7],x[8],x[9]),
        np.clip(x[13]-x[0],-x[10],x[10]),np.clip(x[11]-x[0],-x[10],x[10])],axis=1)
    err=np.abs(values-targets)
    result=dict(compiler=frozen.digest(build.compiler()),inputs=len(values),terms=terms,
        max=err.max(0).tolist(),errors=(err>1.e-12).sum(0).tolist())
    print(result["max"],result["errors"])
    with (HERE/"evidence/engine_calls.json").open("x") as f:
        json.dump(result,f,indent=2)
    assert np.isfinite(err).all() and err.max()<=1e-12

if __name__=="__main__":
    check()
