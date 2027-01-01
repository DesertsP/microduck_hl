"""A38. First-entry control: reject a late or poorly aligned first cue.
Rearm after a neutral sample with no large forward balance excursion.
"""
from .cushion import *
from .audit import diff

REFS=("train","x01","x04","x03","x05")

def entry(beta,blob=None):
    s=cushion(beta,blob)
    # The same broad early cue initiates selection. Missing the risk window
    # should not make a controller jump in on the opposite half swing.
    s=s.replace("eligible && tr[6]<k[8]","eligible && tr[6]<.117")
    s=s.replace("if(cross>k[6] || omega>k[5])a[246]=1.;",'''
        if(cross>k[6] || omega>k[5] || tr[6]>k[8] || fabs(o[4])>.078)a[246]=1.;''')
    return s

def common_set(refs,beta,v):
    cases={}
    for ref in refs:
        conf={n:[*k[:8],.117,*k[9:]] for n,k in v.items()}
        subset=set(possible(ref,beta,conf))
        r=rows() if ref=="train" else read(ref)
        for q in r:
            if key(q) in subset:
                assert key(q) not in cases
                cases[key(q)]=q
    return cases

def routine(name,refs,v,beta,program,do_validate=True,cases=None):
    if cases is None:cases=common_set(refs,beta,v)
    print('selected',len(cases),flush=True)
    run(name,dict(code=None,**v),list(cases),program,initializer=init_panel,
        extra={'data_sha':sha(gate_data()),'beta':beta.tolist(),'groups':list(refs)})
    d=data(name)
    if do_validate:
        for k,q in d['code'].items():
            assert cases[k]['trajectory']==q['trajectory'],k
    for n,b in d.items():
        if n!="code":print(n,*diff(d['code'],b),flush=True)

def variants(mode):
    if mode=="drive":
        return {f'j{i:02}':[.29,.062,0.,.18,0.,omega,rot,10.,tilt,.72,.80,.06]
                for i,(tilt,rot,omega) in enumerate(((.117,9.,9.),(.117,1.9,.1),
                    (.112,1.9,.1),(.112,2.2,.5),(.107,1.9,.1),(.103,1.9,.1),
                    (.107,2.3,.5),(.114,2.3,.5)))}
    if mode=="brake":
        return {f'k{i:02}':[10.,.062,0.,.18,0.,.1,1.9,score,.112,.72,.80,avg]
            for i,(score,avg) in enumerate(itertools.product((.25,.31,.35,.40),(.060,.077)))}
    raise ValueError(mode)

if __name__=="__main__":
    name,mode=sys.argv[1:3]
    beta=fixed()
    refs=tuple(sys.argv[3:]) or REFS
    routine(name,refs,variants(mode),beta,entry(beta))

