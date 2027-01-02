"""Screening diagnostics on triggered histories. No trigger may read labels."""
from .records import *
from collections import Counter

def failures(name,ref):
    r,o=all_records(ref)
    idx={key(x):i for i,x in enumerate(r)}
    d=data(name)
    cnt=Counter()
    for n,b in d.items():
        for k,x in b.items():
            if set(x['hard'])-set(r[idx[k]]['hard']):cnt[k]+=1
    print('added hard',name)
    for k,n in cnt.most_common(12):
        i=idx[k];x=r[i]
        t=next(b[k]["first_trigger"] for b in d.values() if k in b and b[k]['trigger'])
        print(n,i,k[1],k[2],x["hard"],x["first10"],t,x['ticks'],np.round(o[i,t-12:t+1:3,3]*57,2),round(o[i,t,4]*57,2),round(o[i,t,1],2))

def scan(a,b):
    s=compare(a,b);w=[]
    for k in ('mat','patch','split','splitR','enter','exit'):
        z=compare(a,{q:v for q,v in b.items() if q[2]==k})
        w.append(z['complete']-z['lose'])
    return [s['hard'],s['new'],s['mat'],s['wood'],w]

def table(name,more):
    a={key(x):x for x in rows()}
    b=data('x01')['code']
    d=data(name);e=data(more)
    for n in e:print(n,scan(a,d[n]),scan(b,e[n]))
if __name__=="__main__":
    if sys.argv[1]=='fail':failures(*sys.argv[2:])
    elif sys.argv[1]=='table':table(*sys.argv[2:])

