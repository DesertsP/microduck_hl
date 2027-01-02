"""Development controls for estimating observer specificity on stress history.
Physics and scoring are unchanged. Store only sensors the C function saw.
"""
from .pressure import *
from . import runner
from .profile import sparse

def initialize(source,storage,extra):
    init_panel(source,False,extra)
    runner.storage=storage
    previous=bench.runscore
    def capture(y,mode,seg,x,aux,lost):
        global sensors
        o=np.zeros((len(y),51),dtype=np.float32)
        o[:,:34]=y[:,16:50]
        o[1:,34:48]=y[:-1,50:64]
        o[:,48:51]=x[:len(y),:3]
        o[y[:,95]>=0,48:51]=0
        sensors=o[~np.asarray(lost[:len(o)],bool)]
        return previous(y,mode,seg,x,aux,lost)
    bench.runscore=capture

def record(item):
    name,k,c=item
    r=runner.bench.run(*c,"code")
    assert len(sensors)==r['ticks']-r['drops'],(len(sensors),r['ticks'],r['drops'])
    r['observed_sha']=sha(sensors.tobytes())
    np.save(runner.storage/("-".join(map(str,c))+".npy"),sensors)
    return r

def get(name):
    for r in read(name):
        a=np.load(OUT/name/"traces"/("-".join(map(str,key(r)))+".npy"))
        assert sha(a.tobytes())==r['observed_sha']
        yield r,a

def additional(first,n=160):
    runs=[]
    for s in range(first,first+n):
        for t in ["short14","short20","short30","turnL","turnR"]:
            for k in ["wood","mat","enter","exit","patch"]:
                st=("all","zero","left","right","mass","combo","base","bus")[(s-first)%8]
                runs.append((s,t,k,st))
    return runs

if __name__=="__main__":
    name=sys.argv[1]
    if sys.argv[2].startswith('x'):
        ref=sys.argv[2]
        basis=data(ref)['code']
        cases=sparse(ref,.07,.067)
    else:
        basis=None
        cases=additional(int(sys.argv[2]),int(sys.argv[3]))
    run(name,{"code":None},cases,save=True,initializer=initialize,runner=record)
    if basis is not None:
        assert all(r['trajectory']==basis[key(r)]['trajectory'] for r in read(name))

