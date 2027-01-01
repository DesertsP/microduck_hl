"""T02. Query velstand only offline on old T01 DEVELOPMENT histories.
Derive a single affine, bounded feedback rule by regularized least squares.
"""
from . import run,bench
from .bench import HERE,PKG
import sys,ctypes as ct,numpy as np,json,itertools,hashlib
from pathlib import Path

def fit(model):
    import onnxruntime as ort
    from sim.native import checked,verify
    opts=ort.SessionOptions()
    opts.intra_op_num_threads=1
    m=ort.InferenceSession(checked(Path(model),verify()[2]['model/policy.onnx']),
                          opts,providers=["CPUExecutionProvider"])
    data=Path("runs/terrain/dev01")
    rows=[]
    for line in (data/"stats.jsonl").read_text().splitlines():
        r=json.loads(line)
        seed,task,kind=[r[k] for k in ("seed","task","kind")]
        y=np.load(data/"traces"/f"{seed}-{task}-{kind}-base-code.npz")["y"]
        assert hashlib.sha256(y).hexdigest()==r['trajectory']
        o=np.zeros((len(y),61))
        o[:,:34]=y[:,16:50]
        o[1:,34:48]=y[:-1,50:64]
        o[:,48:55]=bench.commands(seed,task)[0][:len(y),:7]
        pr=abs(o[:,3]+np.clip(.07*(o[:,2]*o[:,4]-o[:,1]*o[:,5]),-.16,.16))
        risk=np.convolve(pr,np.ones(8)/8,"full")[:len(y)]
        # Include recovery windows and regular steps, omit far-fallen poses.
        for j in np.where((o[:,5]<-.945)&((risk>.068)|(np.arange(len(y))%31==5)))[0]:
            target=m.run(["actions"],{"obs":o[j:j+1].astype("f")})[0][0]
            rows.append(np.r_[o[j,:51],y[j,50:64],target])
    data=np.asarray(rows)
    x,t=data[:,:65],data[:,65:]
    x=x.copy()
    x[:,5]+=1
    mu=x.mean(axis=0)
    sd=np.maximum(.01,x.std(axis=0))
    z=(x-mu)/sd
    coef=np.linalg.solve(z.T@z+np.eye(65)*len(z)*.005,z.T@(t-t.mean(axis=0)))/sd[:,None]
    matrix=np.vstack([coef,t.mean(axis=0)-mu@coef]).T
    print(len(data),np.mean((x[:,51:]-t)**2)**.5,np.mean((x@coef+matrix[:,65]-t)**2)**.5)
    with (HERE/"feedback.h").open("x",newline="\n") as f:
        f.write("/* Offline affine fit, dev01 only, %d observations. */\n"%len(data))
        f.write("static const double feedback[14][66]={\n")
        for row in matrix:f.write("{"+", ".join("%.12g"%v for v in row)+"},\n")
        f.write("};\n")

def init(model,conf,save):
    assert not save
    run.bench=b=bench.Bench(model=model,adaptive=False)
    run.variants=conf
    run.folder=None
    install(b)

def install(b):
    src="\n".join(p.read_text(encoding='utf8') for p in [PKG/'controller.c',HERE/'feedback.h',HERE/'feedback.c'])
    b.ctrl=ct.CDLL(str(bench.compile_text('t02',src)))
    b.ctrl.tune.argtypes=[ct.c_void_p]
    b.ctrl.tune.restype=None
    b.policies["adaptive"]=b.ctrl.adaptive

def knobs():
    v={"code":None}
    for i,(weight,axes,decay) in enumerate(itertools.product([.5,.9],[0,1,2],[.05,.14])):
        v[f'f{i:02}']=[.132,weight,axes,decay,.18,.08]+[0]*6
    return v

if __name__=="__main__":
    cmd=sys.argv[1]
    run.init=init
    if cmd=="fit":fit(sys.argv[2])
    elif cmd=="screen":
        from .search import subset
        run.batch("teachdev",subset(),knobs(),5)
    elif cmd=="cross":
        cases=itertools.product(range(9602400,9602432),["short14","short20","short30","turnL","turnR"],
                                ["wood","mat","enter","exit","patch","deep"],["base"])
        run.batch("teachcross",cases,{k:knobs()[k] for k in ['code',*sys.argv[2:]]},6)
    elif cmd in ("test","bounded"):
        start=9720000 if cmd=="bounded" else 9710000
        cases=itertools.product(range(start,start+64),["short14","short20","short30","turnL","turnR"],
                            ["wood","mat","enter","exit","patch","split","splitR"],["base"])
        assert sys.argv[2]=="--model"
        v=json.loads((HERE/("t03.json" if cmd=="bounded" else "t02.json")).read_text())
        v.update(export=None,execution=None)
        run.batch("bounded" if cmd=="bounded" else "teachtest",cases,v,8,sys.argv[3])
    else:raise ValueError(cmd)

