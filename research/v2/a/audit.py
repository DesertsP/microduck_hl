"""Compare the same candidate on each paired development surface."""
from .pivot import *
from collections import Counter

def pool(groups,pick=None):
    # Each row is a paired run, never an imputed unchanged simulation.
    joined={};base={};features={}
    for name,ref in groups:
        d=data(name);r,i,t,p,x=readings(ref)
        a={key(v):v for v in r}
        j={key(v):k for k,v in enumerate(r)}
        lookup={(int(ii),int(tt)):z for z,(ii,tt) in enumerate(zip(i,t))}
        assert not set(a)&set(base)
        base.update(a)
        for n,b in d.items():
            if n=='code' or (pick and n not in pick):continue
            out=joined.setdefault(n,{})
            for k,v in b.items():
                if not v['trigger']:continue
                at=v['first_trigger']
                h=lookup[j[k],at]
                out[k]=v
                features[n,k]=(p[h],x[h])
    return base,joined,features

def diff(a,b):
    c=compare(a,b)
    by_surface=Counter();by_hard=Counter()
    for k,v in b.items():
        by_surface[k[2]]+=int(v['success'])-int(a[k]['success'])
        by_hard.update(set(v['hard'])-set(a[k]['hard']))
    return [c[x] for x in 'active saved mat new hard slide complete lose wood'.split()]+[dict((k,h) for k,h in by_surface.items() if h<0)]

def boundaries(a,b,signals,n):
    print('new hard failures of',n)
    for k,v in b.items():
        if not (set(v['hard'])-set(a[k]['hard']) or (k[2]=='wood' and a[k]['success'])):continue
        p,x=signals[n,k]
        onset=v['first_trigger']
        print(k,'t',onset,'steady',a[k]['success'],'orig',a[k]['hard'],'new',v['hard'],
              'tilt',round(p[6],3),'omega',round(p[5],3),'gyro',round(float(np.hypot(x[3],x[4])),2),
              'pitch',round(x[0],3),'roll',round(x[2],3))

def panelsets(index):
    names=tuple(f'a{index+i:02}' for i in range(3))
    return list(zip(names,("train","x01","x04")))

if __name__=="__main__":
    if sys.argv[1] in ('27','30'):groups=panelsets(int(sys.argv[1]))
    elif sys.argv[1]=='35':groups=[('a35','x03'),('a36','x05')]
    elif sys.argv[1]=='33':groups=[('a33','x01'),('a34','x03')]
    else:raise ValueError
    a,b,s=pool(groups)
    for n,v in b.items():
        print(n,*diff(a,v))
    for n in sys.argv[2:]:boundaries(a,b[n],s,n)

