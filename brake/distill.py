"""Small gain-scheduled linear state feedback tables from development only."""
from pathlib import Path
import json,numpy as np,hashlib,gzip,sys
D=Path(__file__).resolve().parent
OUT=D.parent/'local/brake'
def design(x):
    pitch=x[:,3];omega=x[:,1];roll=x[:,4];bend=(x[:,9]-x[:,18])*.5
    return np.array([pitch/.105,omega/1.4,roll/.1,bend/.21]).T
def train(table,z,ridge,prior):
    # Gaussian local weighted linear regression. Shared raw target units.
    x=z[:,4:52].astype(float)
    y=z[:,52:66].astype(float)
    scale=np.array([2.0]*3+[.15]*3+[.24]*14+[5.]*14+[.28]*14)
    h=np.column_stack([np.ones(len(x)),x/scale])
    desc=design(x)
    centers=np.array([[p,v,r,b]for p in [0.,1.,2.2]for v in [-.8,.8]for r in [-.6,.6]for b in [0.,1.7]])
    arr=[];pred=np.zeros_like(y);total=np.zeros((len(y),1))
    for center in centers:
        w=np.exp(-.65*np.sum((desc-center)**2,axis=1))
        ww=w*np.where(z[:,1]==3,prior,1.)
        u=h.T*ww
        beta=np.linalg.solve(u@h+np.diag([.001]+[1.]*48)*ww.sum()*ridge,u@y)
        pred+=(h@beta)*w[:,None];total+=w[:,None]
        beta[1:]/=scale[:,None]
        arr.append([*center,*beta.ravel()])
    err=pred/np.maximum(total,1e-60)-y
    a=np.asarray(arr)
    assert a.shape==(24,690) and np.isfinite(a).all()
    return a,dict(train_rms=float(np.sqrt(np.mean(err*err))),rows=len(h),ridge=ridge,prior=prior)
def fit(tag,path):
    root=OUT/tag
    data=(root/'examples.gz').read_bytes()
    assert json.loads((root/'end.json').read_bytes())['samples']==hashlib.sha256(data).hexdigest()
    z=np.frombuffer(gzip.decompress(data),dtype='<f4').reshape(-1,80)
    z=z[(z[:,2]>=42)&(z[:,7]>-.035)]
    summary={}
    tables=[]
    for i,(ridge,prior) in enumerate([(.003,1.),(.035,4.)]):
        a,v=train(i,z,ridge,prior)
        tables.append(a)
        summary[i]=v
    c='static const double brake_affine[2][24][690]={\n'+',\n'.join('{'+',\n'.join('{'+','.join(format(q,'.9g')for q in r)+'}' for r in arr)+'}' for arr in tables)+'};\n'
    with (D/path).open('x',newline='\n') as f:f.write(c)
    print(summary,flush=True)
    with (root/'fit.json').open('x') as f:json.dump(dict(model=path,sha=hashlib.sha256(c.encode()).hexdigest(),stats=summary),f)
if __name__=='__main__':fit(*sys.argv[1:])
