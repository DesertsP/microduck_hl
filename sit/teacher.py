"""Common-window ONNX arm. The current controller never loads this module."""
from . import bench as b
from .bench import *
from .review import read
from experiment01 import skill_models as sm
import ctypes as ct
from experiment01.simulator import Controller
def init(parent):
    global model
    model=sm.model("sitstand")
    b.init((HERE/'dual.c').read_text(),{'stock':[0]*6},parent)
    sim=b.bench.seat.sim
    run=sim.run
    def session(original,x,p):
        calls=[0,0]
        prep=[0]
        c=sim.c
        original.argtypes=Controller._argtypes_
        @Controller
        def dispatch(par,state,obs,u):
            try:
                state=ct.cast(state,ct.POINTER(ct.c_double))
                if int(obs[51])!=1 or state[990]:
                    c.head=c.legs=1.
                    return original(par,state,obs,u)
                if prep[0]<50:
                    prep[0]+=1
                    return original(par,state,obs,u)
                x1=np.ctypeslib.as_array(obs,shape=(61,)).astype('f')
                x1[51]=0
                c.head,c.legs=.5,.7
                if x1[48]>.5:
                    calls[0]+=1
                    state[992]=max(0,calls[0]-100)
                else:
                    calls[1]+=1
                    # R01 completion bit means the whole slot actually ran.
                    state[902]=int(calls[1]==200)
                np.ctypeslib.as_array(u,shape=(14,))[:]=model(x1)
                state[993]+=1
                return 0
            except Exception as err:
                print(err,calls)
                return 1
        y=run(dispatch,x,p)
        if not sim.state[990]:
            assert calls==[int(sum((x[:,3]==1)&(x[:,0]>.5)))-50,200],calls
        delta=np.abs(y[:,64:78]-y[:,78:92])
        sim.state[1000:1014]=delta.max(axis=0)
        sim.state[1014:1028]=(delta>1e-7).sum(axis=0)
        sim.state[999]=calls[1]
        return y
    sim.run=session
def one(k):
    key,g=b.work(k)
    v=g['stock'];v['actor']='sitstand_onnx'
    v['rise_calls']=int(b.bench.seat.sim.state[999])
    v["limit_peak"]=b.bench.seat.sim.state[1000:1014].tolist()
    v["limit_ticks"]=b.bench.seat.sim.state[1014:1028].tolist()
    return key,v
def launch_nn(label,keys,parent,workers=10):
    folder=HERE/label
    folder.mkdir(exist_ok=False)
    audit=sm.audit('sitstand')
    assert audit['sha256']=='1c94934c6421ec72ed48079cea74966868a7a59f7d732e0207d0f7bdaeed3c50'
    info=dict(model=audit,keys=keys,walk_parent=parent,filter=[.5,.7],scale=1,
              parent=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
    (folder/'plan.json').write_bytes(json.dumps(info).encode())
    digest=hashlib.sha256()
    with ProcessPoolExecutor(workers,initializer=init,initargs=(parent,)) as pool,gzip.open(folder/'stats.gz','xb') as f:
        for i,row in enumerate(pool.map(one,keys),1):
            data=json.dumps(row,separators=(',',':')).encode()+b'\n'
            digest.update(data);f.write(data)
            if i%256==0:print(label,i,flush=True)
    assert i==len(keys)
    (folder/'done.json').write_bytes(json.dumps(dict(sha=digest.hexdigest(),episodes=i)).encode())
if __name__=='__main__':
    p,rows=read('qhold')
    launch_nn('nn12',p['keys'],p['walk_parent'])
