"""Learn bounded, quadratic and phase-coupled joint feedback, offline only.
Independent development histories only. No model is part of the C runtime."""
from .runner import *
from sim.native import checked, verify
import itertools

def samples(name):
    folder=OUT/name
    if (folder/'xy.npy').exists():return np.load(folder/'xy.npy',mmap_mode='r')
    assert (folder/'complete.json').exists()
    rng=np.random.default_rng(2417)
    asm=[]
    for r in read(name):
        if "sensors_sha" not in r:continue
        q=np.load(folder/'traces'/('-'.join(map(str,key(r)))+'-'+r['actor']+'.npy'))
        assert sha(q.tobytes())==r['sensors_sha']
        # Keep transition windows, stratify other phases.
        asm.append(q[(q[:,5]<-.94)&((np.arange(len(q))<22)|(rng.random(len(q))<.21))])
    q=cached()
    valid=(q[:,:,5]<-.94)
    x=q[:,:,:51][valid&((rng.random(q.shape[:2])<.04)|(q[:,:,3]<-.067))]
    asm.append(x)
    d=np.concatenate(asm)
    print(name,d.shape,flush=True)
    import onnxruntime as ort
    opts=ort.SessionOptions();opts.intra_op_num_threads=1
    path=Path(os.environ["VELSTAND"])
    s=ort.InferenceSession(checked(path,verify()[2]["model/policy.onnx"]),providers=["CPUExecutionProvider"],sess_options=opts)
    zeros=np.zeros((1,61),dtype='f');y=[]
    for obs in d:
        zeros[0,:51]=obs
        y.append(s.run(["actions"],{"obs":zeros})[0][0])
    data=np.column_stack((d,np.vstack(y)))
    np.save(folder/'xy.npy',data)
    return data


def poly(z,dim=0):
    x=np.hstack((np.ones((len(z),1)),z))
    if dim==0:return x
    i,j=np.triu_indices(z.shape[1])
    return np.hstack((x,z[:,i]*z[:,j]))

def fit(name,variant=1):
    data=np.array(samples(name),dtype=float)
    rng=np.random.default_rng(107)
    idx=rng.permutation(len(data))
    train=data[idx[10000:]];test=data[idx[:10000]]
    mu=train[:,:51].mean(axis=0);sd=np.maximum(train[:,:51].std(axis=0),.01)
    z=(train[:,:51]-mu)/sd
    testz=(test[:,:51]-mu)/sd
    nt=poly(z[:1],variant).shape[1]
    xx=np.zeros((nt,nt));xy=np.zeros((nt,14))
    for l in range(0,len(z),4096):
        x=poly(z[l:l+4096],variant)
        xx+=x.T@x;xy+=x.T@train[l:l+4096,51:]
    testx=poly(testz,variant)
    for c in (.00002,.0002,.002,.02):
        w=np.linalg.solve(xx+np.eye(nt)*len(z)*c,xy)
        err=testx@w-test[:,51:]
        print(c,nt,np.round(np.mean(err**2)**.5,5),np.round(np.mean(err**2,axis=0)**.5,3),flush=True)
        if c==.0002:
            out=OUT/name/f"quad{variant}.npz"
            np.savez(out,mu=mu,sd=sd,w=w)
if __name__=="__main__":
    fit(sys.argv[1],int(sys.argv[2]) if len(sys.argv)>2 else 1)
