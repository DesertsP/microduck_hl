"""B15. Fit a low-order polynomial of stance and movement variables to *future
inertial motion* on q09 development episodes. No reference actions, seed flags,
ground labels, hidden torques or fall labels are inputs or training targets.
"""
from pathlib import Path
from .policy import HERE,PKG
from .prepare import load,OUT
from .fit import encode
from sim.native import compile_text
import argparse,numpy as np,ctypes as ct,json,time,hashlib

# Keep a sparse set of interaction terms. Identity term is last.
IDX=[0,1,2,4,6,7,9,11,13,18,19,20,24,25,26,27,30,31,32,35,37,48,50,51,54,59]
def program():
    return '\n'.join(f.read_text(encoding='utf8') for f in [PKG/'controller.c',HERE/'support.h',HERE/'forecast.h'])

def feature(O):
    dll=ct.CDLL(str(compile_text('b_phase',program())))
    dll.feature_batch_b.argtypes=[ct.c_void_p,ct.c_int,ct.c_int,ct.c_void_p]
    dll.feature_batch_b.restype=None
    o=np.require(O,dtype=np.float64,requirements='C')
    n,l,d=o.shape;assert d==51
    x=np.zeros((n,l,72))
    dll.feature_batch_b(o.ctypes.data,n,l,x.ctypes.data)
    return x

def design(X,idx):
    x=np.c_[X,np.ones(len(X))]
    y=x[:,idx+[72]]
    return (x[:,None,:]*y[:,:,None]).reshape(len(x),-1)
def target(O):
    # Future risk is measured from inertial histories. Learn the continuous
    # severity, not a brittle classifier for a particular scoring threshold.
    p=np.hypot(O[:,:,3],O[:,:,4])
    mov=O[:,:,48]>.05;idle=np.abs(O[:,:,48])<=.02
    fwd=np.maximum.accumulate(mov,axis=1)
    ok=(O[:,:,5]<-.96)&(p<.16)&fwd
    future=np.zeros_like(p)
    for j in range(4,20):
        future[:,:-j]=np.maximum(future[:,:-j],p[:,j:])
    return future,ok&mov,ok&idle
def fit(label,ridge,out):
    start=time.time()
    rows,O,_=load(label)
    rng=np.random.default_rng(187)
    Xs=[[],[]];Ys=[[],[]]
    for b in range(0,len(O),100):
        o=O[b:b+100]; x=feature(o)
        y,m,i=target(o)
        for j,valid in enumerate([m,i]):
            pick=valid&((rng.random(y.shape)<.1)|(y>.135))
            Xs[j].append(x[pick])
            Ys[j].append(y[pick])
    pieces=[]
    for j in range(2):
        x=np.vstack(Xs[j]);y=np.concatenate(Ys[j])
        idx=IDX
        mu=x.mean(0);sd=np.maximum(.08,x.std(0))
        x=(x-mu)/sd
        t=np.clip((y-.105)/.155,0,1)
        n=len(t);r=rng.permutation(n)
        dim=73*(len(idx)+1)
        xx=np.zeros((dim,dim));xy=np.zeros(dim)
        for k in range(0,n,2304):
            sl=r[k:k+2304];a=design(x[sl],idx)
            xx+=a.T@a;xy+=a.T@t[sl]
        c=np.linalg.solve(xx+np.eye(dim)*ridge*n,xy).reshape(-1,73)
        pieces.append(np.r_[mu,1/sd,c.ravel()])
        print(j,n,t.mean(),time.time()-start,flush=True)
    coeff=np.vstack(pieces)
    header='/* v2.b.forecast, q09-only inertial prognosis. */\nstatic const int sb_idx[]={'+','.join(str(i) for i in IDX+[72])+'};\nstatic const double sb_model[2]['+str(coeff.shape[1])+']={\n'+encode(coeff)+'\n};\n'
    out.write_text(header,encoding='utf8',newline='\n')
    print(hashlib.sha256(out.read_bytes()).hexdigest())
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--base',default='baseline')
    p.add_argument('--ridge',type=float,default=.04)
    p.add_argument('--out',default='prognosis.h')
    args=p.parse_args(); fit(args.base,args.ridge,HERE/args.out)
