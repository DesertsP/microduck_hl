import numpy as np,json
def read(name):
    f=np.load('runs/'+name+'.npz')
    return f['obs'][:,:32],json.loads(str(f['items']))
def fit(x,items,j,m=4):
    ok=np.array([a['success'] for c,a in items])
    sign=np.array([np.sign(a['fall_pitch'] or 0) for c,a in items])
    z=x[:,j-m+1:j+1]
    v=np.c_[z.mean(1),z[:,:,:6].std(1)]
    q=v[ok];a=v[sign<0]
    w=np.linalg.solve(np.cov(q.T)+np.diag(q.var(0))*.04,a.mean(0)-q.mean(0))
    w/=max((q-q.mean(0))@w)
    bias=-q.mean(0)@w
    return v@w+bias, np.r_[bias,w]
if __name__=='__main__':
    a,ca=read('new');b,cb=read('more')
    x=np.concatenate([a,b]);items=ca+cb
    sign=np.array([np.sign(z['fall_pitch'] or 0) for c,z in items])
    print(len(items),sum(sign<0))
    for j in [18,20,22,24,26]:
        for m in (4,8):
            r,w=fit(x,items,j,m)
            print(j,m,sum((r>1.06)&(sign<0)),len(set(items[i][0][1] for i in np.flatnonzero((r>1.06)&(sign<0)))),sum((r>1.06)&(sign>=0)),np.round(np.percentile(r[sign<0],[25,50,75,95]),2))
