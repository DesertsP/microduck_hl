"""Offline reference requests on development prefixes. No model shipped."""
from .atlas import *
CACHE=ROOT/'runs/impulse'
def init_net():
    global net,inp
    import onnxruntime as ort
    reference.verify()
    opt=ort.SessionOptions()
    opt.intra_op_num_threads=1
    net=ort.InferenceSession(str(MODEL),opt,providers=['CPUExecutionProvider'])
    inp=net.get_inputs()[0].name
def ask(x):
    a=np.zeros((1,61),'f')
    out=np.empty((len(x),14),'f')
    for i,r in enumerate(x):
        a[0,:51]=r[:51]
        out[i]=net.run(None,{inp:a})[0][0]
    return out
def package(name):
    rows,w=load(name)
    # Query every development state while writable, sparsify calm gait.
    a=w[:,:,0:51]
    risk=np.linalg.norm(a[:,:,3:5],axis=-1)+.045*np.linalg.norm(a[:,:,:2],axis=-1)
    keep=((w[:,:,78].astype(int)&16)==0)&((risk>.115)|(np.arange(a.shape[1])%7==0))
    ix=np.argwhere(keep)
    x=a[keep]
    print(name,len(x),flush=True)
    with ProcessPoolExecutor(4,initializer=init_net) as pool:
        y=np.vstack(list(pool.map(ask,np.array_split(x,100))))
    np.savez(CACHE/(name+'_teacher.npz'),ix=ix,x=x,y=y)
    print(np.percentile(y,[5,50,95],axis=0),flush=True)
if __name__=='__main__':package('bank')

