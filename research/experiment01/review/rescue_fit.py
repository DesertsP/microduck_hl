"""Post-disclosure research. Only fresh, non-official generated states."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
from pathlib import Path
import sys, json
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from . import exposure
from .. import drives, frozen, recorded
from ..simulator import inputs, deadline
from lab.policy import Onnx

def start(key,command):
    file=Path("experiment01/receipts")/(key+".start.json")
    data=dict(time=recorded.now(),command=command,branch=recorded.git("branch","--show-current"),
        commit=recorded.git("rev-parse","HEAD"),uncommitted=recorded.git("status","--porcelain","--","experiment01/review"))
    with file.open("x") as f:json.dump(data,f,indent=1)
    path=Path("runs")/key
    path.mkdir(exist_ok=False)
    return path

def end(key):
    with (Path("experiment01/receipts")/(key+".end.json")).open("x") as f:
        json.dump(dict(time=recorded.now(),status="complete"),f)

def init():
    global teacher
    exposure.initialize("night01_main")
    teacher=Onnx()

def train(seed):
    s=exposure.s
    rng=np.random.default_rng([seed,120])
    worlds=drives.cases()
    data=np.zeros((6,66,66))
    errs=np.zeros((6,14))
    for i,cmd in enumerate([(.16,0,0),(.20,0,0),(-.16,0,0),(.14,.1,.65),(.14,-.1,-.65),(0,.16*(-1)**seed,0),(0,0,(-1)**seed),(-.14,-.10,-.65)]):
        j=int(rng.integers(155,331))
        x,_=inputs(seed,j+150,0.)
        x[50:j,:3]=cmd
        h=drives.configure(s,seed,worlds[("nominal","nominal","nominal","jitter","mixedFault","ankleMount-1")[(seed+i)%6]],len(x))
        if seed%3:
            s.c.lag=6 if seed%3==1 else 3
            s.c.imu_lag=int(seed%3==1)
        y=s.run(exposure.ctrl,x,exposure.constants)
        obs=np.zeros((len(y),61),np.float32)
        obs[:,:34]=y[:,16:50]
        obs[1:,34:48]=y[:-1,50:64]
        obs[:,48:51]=x[:len(y),:3]
        for k,(a,b) in enumerate(((70,87),(87,105),(105,122),(j,j+6),(j+6,j+21),(j+21,j+91))):
            idx=np.arange(a,min(b,len(y)),2 if k==5 else 1)
            if not len(idx):continue
            target=np.array([teacher(obs[t]) for t in idx])
            M=np.column_stack((np.ones(len(idx)),obs[idx,:51],target))
            data[k]+=M.T@M
            errs[k]+=np.sum(abs(target-y[idx,50:64]),axis=0)
    return data,errs


def run(key,jobs):
    path=start(key,"review.rescue_fit "+" ".join(sys.argv[1:]))
    (path/"design.json").write_text(json.dumps(dict(first=720000,n=256,per_seed=8,role="post-disclosure fit only")))
    gram=np.zeros((6,66,66))
    err=np.zeros((6,14))
    with ProcessPoolExecutor(jobs,initializer=init) as pool:
        for i,(v,e) in enumerate(pool.map(train,range(720000,720256))):
            gram+=v
            err+=e
            if i%32==0:print(i,flush=True)
    coeff=[]
    for m in gram:
        a,b=m[:52,:52],m[:52,52:]
        mean=a[:1,:]/a[0,0]
        variance=np.maximum(0,np.diag(a)-a[0,0]*mean.ravel()**2)
        penalty=np.diag(np.maximum(variance,a[0,0]*.0001)*.006)
        penalty[0,0]=0.
        coeff.append(np.linalg.solve(a+penalty,b))
    mat=np.stack(coeff).astype('<f8')
    assert np.isfinite(mat).all()
    mat.tofile(path/"coeff.bin")
    gram.astype('<f8').tofile(path/"moments.bin")
    out=dict(observations=gram[:,0,0].tolist(),mean_abs_teacher_difference=(err/gram[:,0,:1]).tolist(),
             trials=2048,digest=frozen.digest(path/"coeff.bin"))
    (path/"summary.json").write_text(json.dumps(out,indent=1))
    end(key)

if __name__=="__main__":
    assert sys.argv[1]=="rescueFit" and __debug__
    run(sys.argv[1],int(sys.argv[2]))
