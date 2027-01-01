"""New pressure screening for an already fixed first-warning candidate."""
from .signature import *
from .moderate import versions

def first_reversal(z,k):
    if z[1] is None:return -1
    t,p,x=z[1]
    return t if (p[2]<=k[7] and p[7]<=k[10] and p[6]<=k[2] and x[2]<=k[5]
                 and np.hypot(x[3],x[4])<=k[1] and k[6]<=-x[1]<=k[4] and x[0]>-k[8]) else -1

def check(batch,ref):
    d=json.loads((OUT/"a59"/"design.json").read_text())
    v={n:k for n,k in d['variants'].items() if n!='code'}
    raw=restore('a59','m00')[0]
    cases={}
    for q in read(ref):
        z=unpack(q)
        if any(first_reversal(z,k)>=0 for k in v.values()):cases[key(q)]=q
    routine(batch,[ref],v,load_fit(),raw,cases=cases)
    results=data(batch)
    for n,k in v.items():
        for c,q in results[n].items():
            expected=first_reversal(unpack(cases[c]),k)
            assert expected==q['first_trigger'],(n,c,q['first_trigger'],expected)
if __name__=='__main__':check(*sys.argv[1:])

