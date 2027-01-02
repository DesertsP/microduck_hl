"""Resolve the first and worst continuous slip over a paired chosen subset."""
from .pivot import *

def select(ref):
    r,i,t,p,x=readings(ref)
    scores=x@fixed()[0,:200]+fixed()[0,200]
    ix=keep(p,x,True)&(p[:,3]>.0619)&(p[:,6]<.1171)&(scores>.2899)&(p[:,5]>-1.021)
    return [key(r[h]) for h in np.unique(i[ix])]

def collect(name,ref):
    b=fixed(); blob=gate_data()
    v={'code':None,'h01':drive()['h01']}
    run(name,v,select(ref),pivot(b,blob),save=True,extra={'data_sha':sha(blob),'beta':b.tolist()})
    summarize(name)

def trace(name,r):
    path=OUT/name/"traces"/("-".join(map(str,key(r)))+"-"+r["actor"]+".npz")
    with np.load(path) as z:y=z["y"]
    assert sha(y.tobytes())==r["trajectory"]
    return y

def segment(y):
    loaded=y[:,7:9]>.2
    paths=np.cumsum(y[:,11:13]*loaded,axis=0)
    paths-=np.maximum.accumulate(np.where(loaded,0.,paths),axis=0)
    t,i=np.unravel_index(paths.argmax(),paths.shape)
    idx=np.where(~loaded[:t,i])[0]
    a=idx[-1]+1 if idx.size else 0
    return int(a),int(t),int(i),paths[:,i]*1e3

def inspect(name):
    d=data(name)
    a=d['code'];b=d['h01']
    for k,q in b.items():
        if 'slide' not in q['hard'] or 'slide' in a[k]['hard']:continue
        y=trace(name,q)
        start,t,i,h=segment(y)
        onset=q['first_trigger']
        print(k[:3],onset,start-onset,t-onset,i,round(h[t],1),np.round(y[t,:2],2),q['hard'])
        print('increments',np.round(np.diff(np.r_[0.,h[start:t+1]]),1))
if __name__=="__main__":
    if sys.argv[1]=='inspect':inspect(sys.argv[2])
    else:collect(*sys.argv[1:3])

