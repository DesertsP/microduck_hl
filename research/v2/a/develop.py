"""Load causal sensor/command traces from q09 development only."""
from pathlib import Path
import json, hashlib
import numpy as np
from terrain.bench import commands

OUT=Path("runs/v2/a")
DATA=Path("runs/terrain/v2train")
def key(r):return r['seed'],r['task'],r['kind'],r['stress']
def rows():
    r=list(map(json.loads,(DATA/'stats.jsonl').read_text().splitlines()))
    assert len(r)==3360 and all(9610000<=v['seed']<9610096 for v in r)
    return r

def load(r):
    s,t,k,d=key(r)
    path=DATA/'traces'/f"{s}-{t}-{k}-{d}-code.npz"
    with np.load(path) as f:y=f["y"]
    assert hashlib.sha256(y).hexdigest()==r["trajectory"]
    return y

def observation(y,cmd):
    o=np.zeros((len(y),61))
    o[:,:34]=y[:,16:50]
    o[1:,34:48]=y[:-1,50:64]
    o[:,48:55]=cmd[:len(y),:7].astype("f")
    return o

def cached():
    path=OUT/"q09.npy"
    if not path.exists():
        f=np.lib.format.open_memmap(path,mode="w+",dtype=np.float32,shape=(3360,410,65))
        for i,r in enumerate(rows()):
            y=load(r)
            cmd=commands(r["seed"],r["task"])[0]
            f[i,:len(y),:51]=observation(y,cmd)[:,:51]
            f[i,:len(y),51:]=y[:,50:64]
        del f
    return np.load(path,mmap_mode="r")
if __name__=="__main__":print(cached().shape)

