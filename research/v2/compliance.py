"""Detect evidence compatible with yielding support from body and joint motion.
Development terrain groups provide only OFFLINE weak labels for this diagnostic.
No injected compliance or contact truth is supplied to any controller.
"""
import ctypes as ct
import numpy as np
import sys, time
from pathlib import Path
from . import bridge as b,scan
C=Path(__file__).with_suffix('.c')
F=595
def make():
    src=b.BASE+b.old('support.h')+C.read_text('utf8')+"""
API void frames(const float*z,int n,int stride,double*f){
    double h[72]={0},o[51];
    for(int i=0;i<n;i++){
        for(int j=0;j<51;j++)o[j]=z[i*stride+j];
        touch_c(h,o,f+i*PAR_C);
    }
}
API int length_c(){return PAR_C;}"""
    dll=ct.CDLL(str(b.compile_text("touch",src)))
    assert dll.length_c()==F
    dll.frames.argtypes=[ct.c_void_p,ct.c_int,ct.c_int,ct.c_void_p]
    dll.frames.restype=None
    return dll

def features(d,z):
    assert z.dtype==np.float32 and z.flags.c_contiguous
    w=np.empty((len(z),F))
    d.frames(z.ctypes.data,len(z),z.shape[1],w.ctypes.data)
    return w

def obs(bank):
    path=b.OUT/bank
    x=np.memmap(path/'obs.bin',dtype='<f4',mode='r').reshape(-1,75)
    for row in map(b.json.loads,(path/'stats.jsonl').open()):
        assert 9640000<=row['seed']<9670000
        i=row['offset']
        z=x[i:i+row['calls']]
        assert b.sha(z.tobytes())==row['obs_sha']
        yield row,z

def collect(d,rs,x):
    out=np.zeros((F+1,F+1))
    source=b.Counter()
    rng=np.random.default_rng(10805)
    q=[]
    def flush():
        a=np.concatenate(q)
        out[:]+=a.T@a
        q.clear()
    for row in rs:
        if row['seed']>=9640192 or row['kind'] not in ('wood','mat','patch'):continue
        z=scan.sliced(row,x)
        w=features(d,z)
        idx=np.arange(51,len(w))
        keep=idx[(rng.random(len(idx))<.25)&(np.abs(z[idx,3])<.155)]
        soft=float(row['kind']!='wood')
        source[row['kind']]+=len(keep)
        q.append(np.column_stack([w[keep],np.full(len(keep),soft)])*(1. if soft else 1.4142))
        if len(q)==56:flush()
    if q:flush()
    return out,source

def fit(name):
    start=time.time()
    path=b.OUT/name
    path.mkdir(exist_ok=False)
    d=make()
    rows,x=scan.data()
    m,cnt=collect(d,rows,x)
    reg=.0005
    a=reg*np.diag(m)[:-1].copy()+.00001
    a[-1]=0.
    coef=np.linalg.solve(m[:-1,:-1]+np.diag(a),m[:-1,-1])
    src="static const double signature_c[PAR_C]={"+",".join(format(v,".13g") for v in coef)+"};\n"
    (path/'weights.h').write_bytes(src.encode())
    b.put(path/"fit.json",dict(data=b.sha((b.OUT/'scan/design.json').read_bytes()),c=b.sha(C.read_bytes()),
        script=b.sha(Path(__file__).read_bytes()),hash=b.sha(src.encode()),samples=cnt,reg=reg,elapsed=time.time()-start))
    print(cnt,time.time()-start,flush=True)
    from collections import defaultdict
    cases=defaultdict(list)
    for row in rows:
        if row['seed']<9640192 or row['kind'] not in ('wood','mat','patch','enter','exit'):continue
        y=features(d,scan.sliced(row,x))@coef
        n=min(len(y),int(row["first10"] or 232))
        if n<85:continue
        a=np.convolve(np.clip(y,-.2,1.2),np.ones(19)/19,'valid')
        cases[row['kind']].append((a[54:n-18].mean(),a[54:n-18].max(),a[n-19]))
    for k,u in cases.items():
        print(k,len(u),np.round(np.percentile(u,[5,50,95],axis=0),3),flush=True)
    for row,z in obs("bank_pressure"):
        if row['kind']!='wood' or row['seed']!=9644011:continue
        if row['task']=='short14' and row['stress']=='mass':
            y=features(d,z)@coef
            print('loaded wood score at trigger',np.clip(y[124:143],-.2,1.2).mean(),flush=True)

if __name__=="__main__":fit(sys.argv[1])
