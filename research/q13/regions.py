"""Piecewise affine feedback fitted to teacher and visited-state responses.
Every table maps body observations to a target with no network at runtime.
"""
from .arena import *

def segmentation():
    return [(0,10),(10,20),(20,35),(35,100),(100,106),(106,113),(113,120),(120,128),
           (128,140),(140,163),(163,200),(200,300)]

def examples():
    tags=['train02','query01']
    x=np.load(TMP/tags[0]/'obs.npy',mmap_mode='r')
    v=np.load(TMP/tags[1]/'query.npy',mmap_mode='r')
    assert len(x)==len(v)
    assert fingerprint(TMP/tags[1]/'query.npy')==json.loads((TMP/tags[1]/'end.json').read_text())['observations']
    return x,v
def groups(z,count,rng):
    # Lloyd's algorithm using fixed geometric scales. Distances are computed
    # from the joint state and projections already available in the 50 Hz ABI.
    scale=np.array([1.8,1.5,2.,.16,.17,.12]+[.29]*14+[5.]*14+[.32]*14)
    scale[[0,1,3,4,8,9,10,17,18,19]]*=.6
    sigma=1/scale**2
    x=z[:,:48]/scale
    x=np.clip(x,-12,12)
    loc=x[rng.choice(len(x),count,replace=False)]
    for i in range(9):
        a=loc if i==8 else loc
        ids=(np.sum(a*a,1)-2*x@a.T).argmin(1)
        loc=np.stack([x[ids==j].mean(0) if (ids==j).any() else x[rng.integers(len(x))] for j in range(count)])
    return loc*scale,sigma
def fit(name,count,lam,frac=1.,mode='visit'):
    rng=np.random.default_rng(93522)
    dest=TMP/(name+'.npy')
    x,v=examples()
    header=np.zeros((300,2));records=[]
    f=np.full(14,.7);f[5:9]=.5
    for lo,hi in segmentation():
        lo1=max(0 if lo<100 else 100,lo-4)
        hi1=min(100 if lo<100 else 300,hi+4)
        def pack(a,i):
            block=a[:,lo1:hi1].reshape(-1,a.shape[2]).astype(float)
            z=np.c_[block[:,:48],block[:,i:i+14]]
            valid=(z[:,5]<-.84)&(abs(z[:,48:]).max(1)<3.2)&(abs(z[:,:3]).max(1)<9.)
            z=z[valid]
            if i==49 and mode=='filtered':
                # Use the observed previous filtered output for teacher states.
                z[:,34:48]+=0.
            return z
        a=pack(x,49);b=pack(v,62)
        z=np.r_[a,b[rng.choice(len(b),int(len(b)*frac),replace=False)]]
        z=z[rng.choice(len(z),min(40000,len(z)),replace=False)]
        centers,sigma=groups(z,count,rng)
        e=z[:,:48];target=z[:,48:]
        dist=(e*e)@sigma[:,None]+(centers**2)@sigma-2*(e*sigma)@centers.T
        header[lo:hi]=[len(records),count]
        for i,center in enumerate(centers):
            # Overlapping neighbourhoods retain support on either side of each boundary.
            n=min(len(e),max(380,int(2.6*len(e)/count)))
            ids=np.argpartition(dist[:,i],n-1)[:n]
            weights=1/(.18+dist[ids,i]/(dist[ids,i].max()+1e-8))**1.7
            weights/=weights.sum()
            d=e[ids]-center
            u=target[ids]
            dx=weights@d
            y=weights@u
            x0=(d-dx)*weights[:,None]
            reg=lam/sigma
            mat=np.linalg.solve(x0.T@(d-dx)+np.diag(reg),x0.T@(u-y))
            records.append(np.r_[center,y-dx@mat,mat.ravel()])
    params=np.r_[header.ravel(),sigma,np.array(records).ravel()]
    assert np.isfinite(params).all()
    with dest.open('xb') as out:np.save(out,params)
    print(name,len(params),flush=True)
    return dest

def configs(ws):
    cfg={}
    for w in ws:
        for label,p in [('all',[1,1,1,1]),('rise',[0,1,1,1]),('early',[0,1,0,0]),('late',[0,0,1,1]),
                      ('blend',[.20,.30,.25,.15]),('dynamic',[0,.06,.45,.35])]:
            cfg[label+w.stem]=(p+[.7,.75,1.,3.,0.,0.,0.],w)
    return cfg
if __name__=='__main__':
    paths=[fit('table01',16,.001),fit('table02',48,.00015),fit('table03',32,.003,.35)]
    launch('regions01',design(12102100,32),configs(paths),(HERE/'regions.c').read_text(),workers=10)
