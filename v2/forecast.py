"""Fit local short-horizon state forecasts without future command inputs.

Measured q09 trajectories, development only. Fit on v2train and the first half
of v2wide. The second half is for development diagnostics, never the final panel.
"""
import ctypes as ct
import argparse
import hashlib
import json
import time
from pathlib import Path
import numpy as np
from .scan import data, sliced
from .trial import compile_text, OUT, ROOT, sha, put

FC=Path(__file__).with_suffix(".c")
HELPER="""
#include <math.h>
#include <string.h>
"""+FC.read_text("utf8")+"""
__declspec(dllexport) void full(const float*t, int n, double*w){
    double h[130]={0}, x[66];
    for(int i=0;i<n;i++){
        for(int j=0;j<66;j++)x[j]=t[66*i+j];
        look_features(h,x,w+i*392);
    }
}
"""
def make():
    h=ct.CDLL(str(compile_text("lookdev",HELPER)))
    h.full.argtypes=[ct.c_void_p,ct.c_int,ct.c_void_p]
    h.full.restype=None
    return h

def features(dll,z):
    assert z.dtype==np.float32 and z.shape[1]==66 and z.flags.c_contiguous
    w=np.empty((len(z),392),dtype="d")
    dll.full(z.ctypes.data,len(z),w.ctypes.data)
    return w

def collect(dll,rs,x):
    # During exploitation only score the tail after a forward command.
    # Do not fit e.g. next stop behaviour using its future occurrence as a label.
    stats=np.zeros((395,395))
    rng=np.random.default_rng(62804)
    chunks=[]
    n=0
    for r in rs:
        if r["seed"]>=9640192:
            continue
        z=sliced(r,x)
        w=features(dll,z)
        i=np.arange(55,len(w)-17)
        same=(abs(z[i+16,48]-z[i,48])<.01)&(abs(z[i+16,50]-z[i,50])<.01)
        i=i[same & (abs(z[i,3])<.18)]
        target=np.stack([-np.mean(z[i[:,None]+j+np.arange(-1,2),3],axis=1) for j in (5,9,15)],axis=1)
        keep=(rng.random(len(i))<.085)|(target.max(axis=1)>.092)|(z[i,3]<-.075)
        y=target[keep]
        # Emphasise the dangerous part of the state distribution moderately.
        a=np.sqrt(1+4*(y.max(axis=1)>.12))
        chunks.append(np.column_stack((w[i[keep]],np.clip(y,-.28,.38)))*a[:,None])
        n+=len(y)
        if len(chunks)>=128:
            b=np.concatenate(chunks)
            stats+=b.T@b
            chunks=[]
    if chunks:
        b=np.concatenate(chunks)
        stats+=b.T@b
    return stats,n

def fit(stats,alpha):
    a=stats[:392,:392]
    ident=np.maximum(.0001*a[-1,-1],np.diag(a))
    ident[-1]=0
    return np.linalg.solve(a+alpha*np.diag(ident),stats[:392,-3:])

def validate(dll,rs,x,weights,folder):
    readings=np.empty((len(x),len(weights)*3),dtype=np.float32)
    w=np.column_stack(weights)
    for r in rs:
        z=sliced(r,x)
        i=r["offset"]
        readings[i:i+len(z)]=features(dll,z)@w
    readings.tofile(folder/"estimates.bin")
    for j in range(len(weights)):
        rr=[r for r in rs if r["seed"]>=9640192]
        def diag(r):
            i=r["offset"]
            z=readings[i:i+r["ticks"],3*j:3*j+3]
            s=np.maximum(z[:,0],.75*z[:,1]+.25*z[:,2])
            # Exclude before first command. Test 9+ frames of anticipation on failures.
            return max(s[55:r["first10"]-8 if r["fall"] else len(s)],default=0)
        score=np.array([diag(r) for r in rr])
        wood=np.array([r["kind"]=="wood" and r["success"] for r in rr])
        fall=np.array([r["fall"] and r["kind"]=="mat" for r in rr])
        non=np.array([not r["fall"] for r in rr])
        print(j,"wood max",score[wood].max(),"mat falls",fall.sum(),"non",non.sum(),
              [(t,int(sum(score[fall]>t)),int(sum(score[non]>t))) for t in [.11,.13,.15,.17,.19]],flush=True)

def main():
    p=argparse.ArgumentParser()
    p.add_argument("batch")
    a=p.parse_args()
    store=OUT/a.batch
    store.mkdir(exist_ok=False)
    start=time.time()
    rs,x=data()
    h=make()
    stats,n=collect(h,rs,x)
    np.save(store/"normal.npy",stats)
    print("rows",n,"elapsed",time.time()-start,flush=True)
    alpha=(.0003,.002,.01,.04)
    weights=[fit(stats,v) for v in alpha]
    for j,w in enumerate(weights):
        coef="static const double forward_pitch[392][3]={\n"+",\n".join("{"+",".join(format(v,".13g") for v in r)+"}" for r in w)+"\n};\n"
        (store/("f%d.h"%j)).write_bytes(coef.encode())
    validate(h,rs,x,weights,store)
    put(store/"fit.json",dict(n=n,alpha=alpha,elapsed=time.time()-start,
                               forecast=sha(FC.read_bytes()),script=sha(Path(__file__).read_bytes()),
                               data=sha((OUT/"scan/design.json").read_bytes())))
if __name__=="__main__":
    main()
