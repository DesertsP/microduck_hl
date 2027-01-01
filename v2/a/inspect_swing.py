"""Examine joint separation, request tracking and the reversal onsets."""
from .premise import *

def signals(refs=REFS):
    answers={}
    for ref in refs:
        r,i,t,p,x,pk=proposal(ref)
        for n,j in enumerate(i):answers[(key(r[j]),int(t[n]))]=(p[n],x[n],pk[n])
    return answers

def cases(name,n,w):
    d=data(name)
    a=d["code"];b=d[n];beta=fused.load_fit()
    for c,y in b.items():
        hit=y["first_trigger"]
        if (c,hit) not in w:continue
        p,x,pk=w[c,hit];z=beta[:,:200]@x+beta[:,200]
        q=a[c]
        if q['fall'] and not y['fall']:label='saved'
        elif q['fall']:label='still'
        elif q["success"] and not y['success']:label='lost'
        else:label="unchanged"
        if set(y['hard'])-set(q["hard"]):label="hard"
        h=np.array([*z,p[2],p[6],pk,x[0],x[1],x[41],x[2],np.hypot(x[3],x[4]),
              x[7],x[47],x[7]-x[47],x[8],x[9],x[11],x[13],x[53],x[15],x[55],x[29],x[30],x[33]])
        yield c,y,label,h

if __name__=="__main__":
    w=signals()
    rows0=list(cases(*sys.argv[1:3],w))
    desc="rev crest clock tilt pk pitch rate fast roll cross knee mean gap hip ankle bend err lag speed past kvel avel aacc".split()
    for tag in ("saved","still","unchanged","lost","hard"):
        v=np.array([x for c,y,l,x in rows0 if l==tag]);print(tag,len(v))
        if not len(v):continue
        if tag in ("lost","hard"):
            for c,y,l,x in rows0:
                if l==tag:print(c,*np.round(x,3))
        else:
            for r in np.percentile(v,[10,50,90],axis=0):print(*np.round(r,3))
    print(*desc)

