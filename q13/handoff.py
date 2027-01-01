"""Synthetic 100 ms trunk pushes. Never score as natural reproduction."""
from . import paired as p, lab as L
from .joint import source,sha,HERE,json
from concurrent.futures import ProcessPoolExecutor

def init():
    L.load()
    dll=L.ct.CDLL(str(L.native.compile_text('joint_transfer',source())))
    dll.duck_action.argtypes=L.models['q13'].duck_action.argtypes
    dll.candidate.argtypes=[L.P]*4
    L.models['joint']=dll

def one(case):
    cfg,t,j=case
    row={}
    for actor in ['q12','q13','joint','onnx']:
        v,y=p.run(actor,L.r.pars[cfg],-166,push=(t,j))
        v['prefix']=L.hashlib.sha256(y[:367].tobytes()).hexdigest()
        row[actor]=v
    assert row['q13']['prefix']==row['joint']['prefix']
    return case,row

if __name__=='__main__':
    cases=[(cfg,t,j) for cfg in ['stock','new'] for t in [60,195,205,225]
           for j in [-.24,-.14,-.08,0.,.08,.14,.24] if j or t==60]
    with ProcessPoolExecutor(4,initializer=init) as pool:
        rows=list(pool.map(one,cases))
    with (HERE/'handoff.json').open('x') as f:
        json.dump(dict(source=sha(source()),rows=rows),f,allow_nan=False)
    print(len(rows))
