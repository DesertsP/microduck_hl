"""Use rolling support windows in the calibration loss. Include actuation variation
on both surfaces. The time of crossing and contact schedules are never inputs.
"""
from .compliance import *
from collections import defaultdict
import json

def available(rows,x,dev):
    for row in rows:
        if (row['seed']<9640192)==dev and row['kind'] in ('wood','mat','patch'):
            yield row,scan.sliced(row,x)
    for r,z in obs("bank_pressure"):
        if r["kind"] not in ("wood","mat"):continue
        if (r["seed"]<9644008)==dev:yield r,z

def train(d,rs,x):
    m=np.zeros((F+1,F+1))
    c=b.Counter()
    pool=[]
    def add():
        a=np.concatenate(pool)
        m[:]+=a.T@a
        pool.clear()
    for r,z in available(rs,x,True):
        w=features(d,z)
        u=np.vstack([np.zeros(F),w.cumsum(axis=0)])
        moving=(z[:,48]>.055)
        i=np.arange(83,len(w),5)
        i=i[moving[i]&(abs(z[i,3])<.16)]
        if len(i)==0:continue
        target=float(r['kind']!='wood')
        a=(1. if target else 1.6)*(2.7 if r['seed']>=9644000 else 1.)
        for j,weight in [(1,.20),(9,.55),(23,1.)]:
            h=(u[i+1]-u[i+1-j])/j
            pool.append(np.column_stack([h,np.full(len(i),target)])*a*weight)
        if len(pool)>=128:add()
        c[r["kind"]]+=len(i)
    if pool:add()
    return m,c

def assess(w,d,rs,x):
    groups=defaultdict(list)
    for r,z in available(rs,x,False):
        y=features(d,z)@w
        n=min(len(z),int(r["first10"] or 243))
        if n<90:continue
        a=np.convolve(np.clip(y,-.7,1.5),np.ones(21)/21,'valid')
        if r['seed']==9644011 and r['kind']=='wood' and r['task']=='short14' and r['stress']=='mass':
            print('wood with mass',np.round(a[122],3),flush=True)
        b=a[63:n-20]
        groups[(r["kind"],'extra' if r["seed"]>=9644000 else 'basic')].append([b.mean(),b.max(),b[-1]])
    for k,u in groups.items():
        print(k,len(u),np.round(np.percentile(u,[5,50,95],axis=0),3).tolist(),flush=True)

def estimate(name):
    path=b.OUT/name
    path.mkdir(exist_ok=False)
    start=time.time()
    rows,x=scan.data()
    d=make()
    m,cnt=train(d,rows,x)
    reg=.0003
    a=reg*np.diag(m)[:-1].copy()+.00001
    a[-1]=0.
    coef=np.linalg.solve(m[:-1,:-1]+np.diag(a),m[:-1,-1])
    src="static const double signature_c[PAR_C]={"+",".join(format(v,".13g") for v in coef)+"};\n"
    (path/'weights.h').write_bytes(src.encode())
    b.put(path/"fit.json",dict(data=b.sha((b.OUT/'scan/design.json').read_bytes()),
       more=b.sha((b.OUT/'bank_pressure/design.json').read_bytes()),c=b.sha(C.read_bytes()),
       script=b.sha(Path(__file__).read_bytes()),hash=b.sha(src.encode()),anchors=cnt,reg=reg,elapsed=time.time()-start))
    print(cnt,time.time()-start,flush=True)
    assess(coef,d,rows,x)
if __name__=='__main__':estimate(sys.argv[1])
