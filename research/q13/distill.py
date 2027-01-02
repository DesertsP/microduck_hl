"""Learn explicit local feedback, with per-axis normalization and ridge shrinkage."""
from .arena import *
def fit(tag='train02',lam=.01):
    rows=read(tag)
    ids=[i for i,(k,g) in enumerate(rows) if g['onnx']['done']]
    obs=np.load(TMP/tag/'obs.npy',mmap_mode='r')
    z=obs[ids].astype(float)
    center=z.mean(axis=0)
    delta=z-center
    scale=np.array([1]*3+[.12]*3+[.16]*14+[4.]*14+[.20]*14)
    x=delta[:,:,:48]/scale
    y=delta[:,:,49:]
    rows=[]
    for t in range(300):
        inds=[t]
        if 50<=t<=99:inds=list(range(50,100,3))
        if t>=158:inds=list(range(158,300,7))
        a=x[:,inds].reshape(-1,48);b=y[:,inds].reshape(-1,14)
        g=np.linalg.solve(a.T@a+np.eye(48)*len(a)*lam,a.T@b)/scale[:,None]
        rows.append(np.r_[center[t,:48],center[t,49:],g.ravel(),np.zeros(134)])
    dst=TMP/tag/('schedule'+str(lam)+'.npy')
    a=np.stack(rows)
    assert a.shape==(300,62*14) and np.isfinite(a).all()
    if dst.exists():assert np.array_equal(np.load(dst),a)
    else:
        with dst.open('xb') as f:np.save(f,a)
    return dst
if __name__=='__main__':
    cfg={}
    for lam in [.0002,.002,.02]:
        w=fit(lam=lam)
        for label,k in [('full',[1,1,1,1,1,.8,300]),('up',[1,1,0,1,1,.8,300]),
                        ('early',[1,1,1,1,0,.8,300]),('down',[1,1,1,0,0,.8,300])]:
            cfg[label+str(lam)]=(k,w)
    cfg['open']=([1,0,1,1,1,.8,300],w)
    launch('affine02',design(12101000,32),cfg,(HERE/'schedule.c').read_text(),workers=9)
