"""Offline local feedback gain design using operating point neighbourhoods."""
from .fit import *
import argparse

def prepare(a):
    mu=a.mean(axis=0)
    sd=np.maximum(a.std(axis=0),.01)
    # suppress noise-dominated heads, emphasize tilt, leg pitch and rate
    sd[5]=.025
    sd[11:15]*=1.8
    sd[25:29]*=2.
    sd[39:43]*=1.8
    sd[6:8]*=1.3;sd[15:17]*=1.3
    sd[0:3]*=1.25
    sd[49]=.02
    z=(a-mu)/sd
    return mu,sd,z

def metric(z,n):
    vals,basis=np.linalg.eigh(z.T@z/len(z))
    return basis[:,::-1][:,:n]

def squared(x,y):
    return (x*x).sum(1)[:,None]+(y*y).sum(1)[None,:]-2*x@y.T

def centres(a,n):
    rng=np.random.default_rng(4073)
    # Include operating points in the long tail of rescue samples.
    x=a[rng.choice(len(a),min(32000,len(a)),replace=False)]
    seen=np.full(len(x),1e20);c=[]
    for j in range(n):
        i=rng.choice(len(x),p=seen/seen.sum())
        c.append(x[i]);seen=np.minimum(seen,((x-c[-1])**2).sum(1))
    c=np.stack(c)
    for k in range(6):
        b=np.concatenate([squared(x[i:i+4096],c).argmin(1) for i in range(0,len(x),4096)])
        accum=np.zeros_like(c);np.add.at(accum,b,x)
        cnt=np.bincount(b,minlength=n)
        c[cnt>0]=accum[cnt>0]/cnt[cnt>0,None]
    return c

def local(a,b,c,xx,nn,reg,lamb):
    targets=np.column_stack((a,b))
    out=[];sh=[]
    for i in range(0,len(c),64):
        ds=squared(c[i:i+64],xx)
        for d in ds:
            ids=np.argpartition(d,nn)[:nn]
            v=targets[ids]
            scale=d[ids].max()
            w=np.exp(-lamb*d[ids]/(scale+.0001))
            A=v[:,:a.shape[1]]
            cross=A.T@(w[:,None]*v)
            out.append(np.linalg.solve(cross[:,:a.shape[1]]+np.eye(a.shape[1])*reg*w.sum(),
                                       cross[:,a.shape[1]:]))
            sh.append(scale)
    return np.stack(out), np.array(sh)

def check(a,b,c,xx,coef,scale,count=8):
    ds=squared(xx,c)
    idx=np.argsort(ds,axis=1)[:,:count]
    pred=np.zeros((len(a),count,b.shape[1]))
    for k in range(count):
        pred[:,k]=np.einsum("ij,ijk->ik",a,coef[idx[:,k]])
    dd=np.take_along_axis(ds,idx,axis=1)
    for j in [1,4,8]:
        for temp in ([0.] if j==1 else [.5,1.,2.]):
            w=np.exp(-(dd[:,:j]-dd[:,:1])*temp)
            val=np.sum((w/w.sum(1,keepdims=True))[:,:,None]*pred[:,:j],axis=1)
            err=np.mean((val-b)**2,axis=1)**.5
            print(j,temp,np.sqrt(np.mean(err**2)).round(5),np.quantile(err,[.5,.95,.99]).round(4),flush=True)

def train(name,path,n,dim,nn,reg=.0001,lamb=6.):
    start=time.time()
    data=np.array(samples(name),dtype=float)
    rng=np.random.default_rng(107)
    idx=rng.permutation(len(data))
    train=data[idx[10000:]];test=data[idx[:10000]]
    mu,sd,z=prepare(train[:,:51])
    p=metric(z,dim)
    xx=z@p
    a=np.column_stack((np.ones(len(z)),z))
    c=centres(xx,n)
    coef,sh=local(a,train[:,51:],c,xx,nn,reg,lamb)
    tz=(test[:,:51]-mu)/sd
    check(np.column_stack((np.ones(len(tz)),tz)),test[:,51:],c,tz@p,coef,sh)
    out=OUT/name/(path+'.npz')
    assert not out.exists()
    np.savez(out,mu=mu,sd=sd,p=p,c=c,w=coef,sh=sh)
    print(n,dim,nn,path,time.time()-start,flush=True)

if __name__=="__main__":
    arg=argparse.ArgumentParser()
    arg.add_argument("name")
    arg.add_argument("path")
    arg.add_argument("--n",type=int,default=256)
    arg.add_argument("--nn",type=int,default=3500)
    arg.add_argument("--dim",type=int,default=12)
    train(**vars(arg.parse_args()))

