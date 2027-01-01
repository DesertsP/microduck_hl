"""Decode only public causal observations. The reference force channels are diagnostics."""
from .probe import data, trace, TRAIN, OUT, name
from terrain.bench import commands
import numpy as np, argparse, hashlib, json, time
from pathlib import Path

def obs(row,y):
    o=np.zeros((len(y),51),dtype=np.float32)
    o[:, :34]=y[:,16:50];o[1:,34:48]=y[:-1,50:64];o[:,48:51]=commands(row["seed"],row["task"])[0][:len(y),:3]
    return o
def prepare(dest,source,probe=False):
    rows=data(source)
    n=len(rows)
    o=np.zeros((n,410,51),dtype=np.float32)
    info=np.zeros((n,410,9),dtype=np.float32)
    for ix,r in enumerate(rows):
        if probe:
            fn=f"{name(r)}_{r['delay']}_{r['duration']}_{r['mode']}.npz"
            with np.load(source/'traces'/fn) as z:y=z['y']
            assert hashlib.sha256(y).hexdigest()==r["trajectory"]
        else:y=trace(r,source)
        o[ix,:len(y)]=obs(r,y)
        info[ix,:len(y),:6]=y[:,7:13]
        info[ix,:len(y),6:8]=y[:,13:15]
        info[ix,:len(y),8]=y[:,0]
    dest.mkdir(exist_ok=False,parents=True)
    np.save(dest/'obs.npy',o);np.save(dest/'force.npy',info)
    h=hashlib.sha256((source/'stats.jsonl').read_bytes()).hexdigest()
    (dest/'manifest.json').write_text(json.dumps({'source':source.as_posix(),'sha256':h,'observations':hashlib.sha256(o).hexdigest(),'n':n}))
def load(label='baseline'):
    dest=OUT/label
    manifest=json.loads((dest/'manifest.json').read_text())
    src=Path(manifest['source'])
    assert hashlib.sha256((src/'stats.jsonl').read_bytes()).hexdigest()==manifest['sha256']
    return data(src),np.load(dest/'obs.npy',mmap_mode='r'),np.load(dest/'force.npy',mmap_mode='r')
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument("dest")
    p.add_argument("--source",type=Path,default=TRAIN)
    p.add_argument("--probe",action="store_true")
    a=p.parse_args()
    t=time.time()
    prepare(OUT/a.dest,a.source,a.probe)
    print('cache',a.dest,time.time()-t)
