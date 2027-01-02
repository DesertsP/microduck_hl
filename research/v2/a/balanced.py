"""A13. Local affine feedback with covered steering, braking and gait states.
Only the development interventions of A03, A09, A10 and X01 are used offline.
The C program receives ordinary onboard feedback with a fixed lookup table.
"""
from .localfit import *
from .records import all_records
from . import action,policy
import struct

def teacher_rows(d):
    import onnxruntime as ort
    opts=ort.SessionOptions();opts.intra_op_num_threads=1
    path=Path(os.environ["VELSTAND"])
    s=ort.InferenceSession(checked(path,verify()[2]["model/policy.onnx"]),providers=["CPUExecutionProvider"],sess_options=opts)
    buf=np.zeros((1,61),dtype='f')
    y=np.empty((len(d),14),dtype='f')
    for j,x in enumerate(d):
        buf[0,:51]=x
        y[j]=s.run(["actions"],{"obs":buf})[0][0]
    return np.column_stack((d,y))

def additional():
    cache=OUT/"a10"/"brake.npy"
    if cache.exists():return np.load(cache)
    asm=[]
    rng=np.random.default_rng(3345)
    for group in ("a09","a10"):
        assert (OUT/group/'complete.json').exists()
        for r in read(group):
            if "sensors_sha" not in r:continue
            q=np.load(OUT/group/'traces'/('-'.join(map(str,key(r)))+'-'+r['actor']+'.npy'))
            assert sha(q.tobytes())==r['sensors_sha']
            asm.append(q[(q[:,5]<-.949)&((np.arange(len(q))<25)|(rng.random(len(q))<.17))])
    _,o=all_records("x01")
    # Supply unusual postures and transition motions without double-counting rest.
    mask=(o[:,:,5]<-.95)&((np.abs(o[:,:,3])>.076)|(rng.random(o.shape[:2])<.014))
    asm.append(o[mask])
    a=samples("a03")[:,:51]
    # Explore bounded yaw and side requests around real straight motion.
    x=a[(a[:,48]>.1)&(a[:,50]==0.)&(a[:,5]<-.949)].copy()
    x[:,48]=np.clip(x[:,48]+rng.uniform(-.046,.045,len(x)),.075,.32)
    x[:,49]=rng.uniform(-.043,.043,len(x))
    x[:,50]=rng.uniform(-.75,.75,len(x))
    asm.append(x)
    d=np.vstack(asm);print(d.shape,flush=True)
    xy=teacher_rows(d)
    np.save(cache,xy)
    return xy

def balanced(path,n=768,dim=12,nn=1600,reg=.0003,lamb=7.):
    start=time.time()
    data=np.array(np.vstack((samples("a03"),additional())),dtype=float)
    # Retain physically plausible examples near the guard region.
    data=data[(np.abs(data[:,3])<.21)&(np.abs(data[:,4])<.2)]
    rng=np.random.default_rng(129)
    idx=rng.permutation(len(data))
    train=data[idx[10000:]];test=data[idx[:10000]]
    mu,sd,z=prepare(train[:,:51])
    # Match neighbourhoods by device state; virtual command changes after entry.
    sd[49:51]*=1.85
    z=(train[:,:51]-mu)/sd
    p=metric(z,dim)
    xx=z@p
    a=np.column_stack((np.ones(len(z)),z))
    c=centres(xx,n)
    coef,sh=local(a,train[:,51:],c,xx,nn,reg,lamb)
    out=OUT/"a10"/(path+'.npz')
    assert not out.exists()
    np.savez(out,mu=mu,sd=sd,p=p,c=c,w=coef,sh=sh)
    tz=(test[:,:51]-mu)/sd
    check(np.column_stack((np.ones(len(tz)),tz)),test[:,51:],c,tz@p,coef,sh)
    print(n,dim,nn,path,time.time()-start,flush=True)

def pack(path):
    d=np.load(path)
    encoded=[]
    scale=np.max(np.abs(d["w"]),axis=(1,2))/32765.
    coeff=np.rint(d["w"]/scale[:,None,None]).astype("<i2")
    out=struct.pack("<2I",len(d["c"]),d["p"].shape[1])
    for z in (d["mu"],d["sd"],d["p"],d["c"],scale):
        out+=np.asarray(z,dtype="<f8").tobytes()
    return out+coeff.tobytes()

def coefficients(data):
    n,dim=struct.unpack_from("<2I",data)
    assert 4<=dim<=51 and 8<=n<=5000
    off=8
    def read(k):
        nonlocal off
        z=np.frombuffer(data,offset=off,count=k,dtype="<f8")
        off+=k*8
        return z
    mu=read(51);inv=1/read(51);axes=read(dim*51).reshape(51,dim).T
    c=read(n*dim);scale=read(n)
    q=np.frombuffer(data,offset=off,dtype="<i2")
    assert len(q)==n*52*14
    from .quad import vector
    lookup="\n".join(",".join(str(int(v)) for v in q[i:i+24])+"," for i in range(0,len(q),24))
    return "\n".join((f"#define ACT_COUNT {n}\n#define ACT_DIM {dim}",vector("meanA",mu),
        vector("invA",inv),vector("axesA",axes),vector("centresA",c),vector("scaleA",scale),
        "static const short lookupA[]={\n"+lookup+"\n};\n"))

def source(data,route="route.c"):
    gate=(policy.DIR/route).read_text()
    base=(policy.DIR/"impulse.c").read_text()
    law=(policy.DIR/"surface.c").read_text()
    return (PKG/'controller.c').read_text(encoding='utf8')+'\n'+coefficients(data)+base[:base.index("    double omega=")]+gate+'\n'+law+'\n'+base[base.index("        double change="):]

def variants():
    return {f'b{i:02}':[th,depth,1.,lim,lim,.18,400,1.,.24,.72,heading,1.]
            for i,(th,lim,depth,heading) in enumerate(itertools.product(
                (.095,.105),(.14,.18),(.00,.025),(0.,.6,1.)))}

if __name__=="__main__":
    if sys.argv[1]=="fit":
        balanced(sys.argv[2]);raise SystemExit()
    name,group,token=sys.argv[1:4]
    cases=action.subset(group,.095)
    data=pack(OUT/"a10"/(token+'.npz'))
    run(name,variants(),cases,source(data),extra={'data_sha':sha(data)})
    summarize(name,None if group=="train" else group)

