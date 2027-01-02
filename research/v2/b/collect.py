"""Generate supervised DEVELOPMENT targets only. Never imported by the runtime."""
from pathlib import Path
import json,sys,time,hashlib
import numpy as np
from .prepare import OUT,load
from .probe import key
from sim.native import verify,checked
def query(model,o):
    import onnxruntime as ort
    opts=ort.SessionOptions()
    opts.intra_op_num_threads=1
    m=ort.InferenceSession(checked(Path(model),verify()[2]['model/policy.onnx']),
            opts,providers=['CPUExecutionProvider'])
    x=np.zeros((len(o),61),dtype=np.float32)
    x[:,:51]=o
    bs=256 if str(m.get_inputs()[0].shape[0])!='1' else 1
    return np.vstack([m.run(['actions'],{'obs':x[i:i+bs]})[0] for i in range(0,len(x),bs)])
def sample():
    rng=np.random.default_rng(53)
    t=np.arange(410)[None,:]
    for k in ('baseline','reference'):
        rr,O,_=load(k)
        p,r=O[:,:,3],O[:,:,4]
        if k=='reference':
            at=np.array([row['at'] for row in rr])[:,None]
            keep=(t>=at)&((t<at+50)|(rng.random(p.shape)<.4))
        else:
            # Emphasize high pitch excursions of either sign. Include normal load transfers.
            keep=(abs(p)>.077)|(rng.random(p.shape)<.055)
        keep&=(O[:,:,5]<-.95)
        yield O[keep].copy()
def main(model,label):
    start=time.time()
    dest=OUT/label
    dest.mkdir(exist_ok=False,parents=True)
    x=np.vstack(list(sample()))
    y=query(model,x)
    np.savez(dest/'targets.npz',x=x,y=y)
    info=dict(start=start,model=verify()[2]['model/policy.onnx'],n=len(x),source=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),elapsed=time.time()-start,xdigest=hashlib.sha256(x).hexdigest(),ydigest=hashlib.sha256(y).hexdigest())
    (dest/'complete.json').write_text(json.dumps(info,indent=1))
    print(info)
if __name__=='__main__': main(*sys.argv[1:])
