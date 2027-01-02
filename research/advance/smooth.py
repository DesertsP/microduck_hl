"""Compact-support, partition of unity on development clusters.
Block Jacobi refinement of the blended least-squares solution.
"""
from .collect import *
def train_smooth(name,tags,n=384,v=1,ridge=.005,h=8,refine=3,temp=-2.,stride=1):
    t0=time.time()
    def progress(*msg):print(name,*msg,round(time.time()-t0,1),flush=True)
    a=dataset(*tags)[::stride].copy()
    x,y=a[:,:51],a[:,51:]
    sc,d=metric(x,v)
    m=partitions(d[::2],n,np.random.default_rng(45))
    progress('partition',len(a),n)
    groups=np.empty((len(a),h),np.int32)
    weights=np.empty((len(a),h),'f')
    for i in range(0,len(x),4096):
        z=region(d[i:i+4096],m)
        idx=np.argpartition(z,h,axis=1)[:,:h+1]
        groups[i:i+4096]=idx[:,:h]
        t=np.take_along_axis(z,idx,axis=1)
        if temp<0:
            w=np.maximum((t[:,h:]-t[:,:h])/np.maximum(t[:,h:],.0001),0)**(-temp)
        else:
            w=np.exp((t.min(1)[:,None]-t[:,:h])/temp)
        weights[i:i+4096]=w/np.maximum(w.sum(1)[:,None],1.e-15)
    del d
    group=groups.ravel()
    index=group.argsort(kind='stable').astype('i')
    cnt=np.bincount(group,minlength=n)
    blocks=np.split(index,cnt.cumsum()[:-1])
    weights=weights.ravel()
    q=np.ones((len(x),52),'f');q[:,1:]=x
    mat=np.zeros((n,52,14))
    inverse=np.empty((n,52,52))
    err=y.copy()
    progress('support',cnt.min(),cnt.max())
    for it in range(refine+1):
        residual=y.copy()
        for j,block in enumerate(blocks):
            ix=block//h
            b=q[ix]
            scale=weights[block,None]
            wb=b*scale
            if it==0:
                cov=wb.T.astype('d')@b.astype('d')
                reg=np.maximum(np.diag(cov)-cov[0]**2/max(cov[0,0],1e-8),cov[0,0]*.00025)
                reg[0]=0
                inverse[j]=np.linalg.inv(cov+np.diag(reg*ridge+1.e-6))
            mat[j]+=inverse[j]@(wb.T@err[ix])
            residual[ix]-=wb@mat[j].astype('f')
        err=residual
        progress(it,'rms',round(float(np.mean(err**2)**.5),6))
        if it in (0,refine) or it==3:
            folder=STORE/(name+'_'+str(it));folder.mkdir(exist_ok=False)
            blob=np.concatenate([sc,m.ravel(),mat.ravel()]).astype('<f4')
            (folder/'regions.bin').write_bytes(blob.tobytes())
            (folder/'fit.json').write_text(dump(dict(n=n,v=v,ridge=ridge,k=h,temp=temp,tags=tags,refine=it,stride=stride,sha=sha(blob.tobytes()))))
if __name__=='__main__':
    train_smooth('s1',['train','variants'],384,1,.01,8,6,-2.,2)
    train_smooth('s2',['train','variants','student'],512,0,.01,8,6,-1.6,2)
    train_smooth('s3',['train','variants','student'],768,1,.007,10,6,-1.2,2)

