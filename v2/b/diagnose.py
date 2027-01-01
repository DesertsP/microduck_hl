"""Causal controller diagnostics, independent geometric estimates vs contact truth for review only."""
from .screen import init,changes
from . import screen
from .probe import data, key, OUT
from .prepare import load
from .fit import schedule
import json, gzip
import numpy as np

def records(label,actor):
    path=OUT/label
    conf=json.loads((path/'design.json').read_text())
    src={key(r):r for r in load(conf['baseline'])[0]}
    prog=gzip.decompress((path/'program.c.gz').read_bytes()).decode()
    init(prog,conf['variants'])
    for row in data(path):
        if row['actor']!=actor:continue
        base=src[key(row)]
        yield base,row

def replay(row):
    actor=row['actor']
    stats,y,aux=screen.bench.run(*key(row),actor='adaptive',knobs=screen.knobs[actor],trace=True)
    assert stats['trajectory']==row['trajectory']
    return y,aux

def slip_info(y):
    loaded=y[:,7:9]>.2
    cum=(y[:,11:13]*loaded).cumsum(0)
    val=cum-np.maximum.accumulate(np.where(loaded,0,cum),axis=0)
    end,j=np.unravel_index(val.argmax(),val.shape)
    prev=np.where(~loaded[:end,j])[0]
    t=1+prev[-1] if len(prev) else 0
    return int(t),int(end),int(j),float(val[end,j]*1000)
def report(label,actor):
    for base,row in records(label,actor):
        if not changes(base,row)['bad']:continue
        y,aux=replay(row)
        t,e,j,k=slip_info(y)
        a=row['first_trigger']
        print(f"{base['seed'] % 10000:04d} {base['kind']:6s} {base['task']:7s} t={a:3d} rel={t-a:3d}..{e-a:3d} side={j} slip={k:4.1f}mm active={aux[e,3]:.2f} nf={int(row['fall'])}")
def support_benchmark(label='baseline'):
    rows,o,f=load(label)
    masks={}
    for i,row in enumerate(rows):
        if i%100==0:
            ph=schedule(o[i:i+100].reshape(-1,51)).reshape(-1,o.shape[1],24)
        n=row['ticks']
        z=ph[i%100,:n]
        act=o[i,1:n,48]>.05
        contact=f[i,:n-1,:2]
        left=(contact[:,0]>1)&(contact[:,1]<.2)
        right=(contact[:,1]>1)&(contact[:,0]<.2)
        valid=act&(left|right);strong=valid&(abs(z[1:,1])>.45)
        pred=z[1:,1]>0
        good=pred==left
        for k in ['all',row['kind']]:
            counts=masks.setdefault(k,np.zeros(5,dtype=int))
            counts += [valid.sum(),(valid&good).sum(),strong.sum(),(strong&good).sum(),(act&(abs(z[1:,1])>.45)).sum()]
    for k,(a,b,c,d,e) in masks.items():
        print(k,a,b,c,d,e,b/a,c/a,d/c,d/e)
if __name__=='__main__':
    import sys
    if sys.argv[1]=='support':support_benchmark(*sys.argv[2:])
    else:report(*sys.argv[1:])
