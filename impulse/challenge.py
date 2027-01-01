"""More demanding pairwise rescue/guard tests: include all known false triggers."""
from .branch import *
from collections import Counter
def choice():
    # tree >= 2.25 is more permissive than the intended trigger
    cases=design('safe',50000,0.,2.25,subset='safe')
    data=read('margin')
    refusal=[(c,b,c[3]) for c,b in data if b['fall'] and 0<=b['refuse']<=b['at']]
    cases.extend(refusal)
    bank=design('bank',10000,0.,2.25,subset='safe',bank='bank')
    cases.extend(bank)
    return [(c,b) for c,b,t in cases]
def report(name):
    rows=read(name)
    for key in {tuple(r['cfg']) for c,r in rows}:
        part=[(z['base'],z['test']) for c,z in rows if tuple(z['cfg'])==key]
        vals=Counter((b['fall'],z['trigger']>0,z['fall'],0<=z['refuse']<=z['at']) for b,z in part)
        print(key[:2],dict(vals))
def sweep():
    k=[1.25,3.25,.06,48,.39,1,0,.96,0,0,0,0,0,.19]
    opts=[]
    for risk in [2.4,2.7,3.,3.25,3.5,3.75,4.,4.25]:
        v=k.copy();v[1]=risk;opts.append(v)
    cases=choice()
    print('counterexamples',len(cases),flush=True)
    tests('counter1',build(),cases,opts,7)
    report('counter1')
if __name__=='__main__':sweep()

