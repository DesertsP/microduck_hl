"""Development-only simulation prefix reuse. Verify vs restart, never used for acceptance."""
from .experiments import *
import mujoco as mj
def reusable():
    code=engine()
    key='API int rollout('
    fields=dict(goal=14,queue=224,obs=61,prior=34,old=24,state=4096)
    static='static int forked,position;\nAPI void fork_at(int t){forked=t;}\n'
    put='position=idx;'
    get='idx=position;'
    for field,size in fields.items():
        static+=f'static double copy_{field}[{size}];\n'
        put+=f'memcpy(copy_{field},{field},sizeof(copy_{field}));\n'
        get+=f'memcpy({field},copy_{field},sizeof(copy_{field}));\n'
    code=code.replace(key,static+key)
    key='for(t=0;t<length;t++){'
    assert code.count(key)==1
    return code.replace(key,'if(forked<0){'+get+'}\n for(t=forked<0?-forked:0;t<length;t++){ if(t==forked&&t>0){'+put+'return t;}\n')
class Fork:
    def __init__(self,source):
        lab=Lab(full=False,walk=False,source=source)
        self.lab=lab
        lab.dll.configure_r.argtypes=[ct.c_void_p]
        lab.dll.configure_r.restype=None
        self.sim=b=native.Sim(lab.rt.physics,native.compile_text('fork',reusable(),True),native.shared_library())
        chair(b)
        b.lib.observe.argtypes=[ct.c_void_p];b.lib.observe.restype=None
        b.lib.set_lab.argtypes=[ct.c_void_p]*4;b.lib.set_lab.restype=None
        b.lib.fork_at.argtypes=[ct.c_int];b.lib.fork_at.restype=None
        b.v.mj_copyData.argtypes=[ct.c_void_p]*3;b.v.mj_copyData.restype=ct.c_void_p
        self.saved=mj.MjData(b.m)
        self.y=np.empty((350,96));self.z=np.empty((350,4,16))
        self.log=np.empty((350,4));self.state=np.zeros(4096)
        self.drop=np.zeros(350);self.mount=np.zeros(14)
    def run(self,n,actor='test'):
        b=self.sim
        return b.lib.rollout(b.m._address,b.d._address,b.v.mj_step,b.v.mj_contactForce,self.lab.policies[actor],
                ct.byref(b.c),self.lab.rt.params.ctypes.data,self.state.ctypes.data,self.x.ctypes.data,self.y.ctypes.data,n,0)
    def set(self,k):
        args=np.zeros(64);args[:len(k)]=k
        self.lab.dll.configure_r(args.ctypes.data)
    def prefix(self,case,t,k=None):
        seed,task,kind,*_=case
        b=self.sim
        contact.restore(b);b.reset(seed,seed%4,'export')
        self.surf=surface(seed,task,kind)
        self.x,self.seg,self.off=commands(case)
        self.y.fill(0);self.z.fill(0);self.log.fill(0);self.state.fill(0)
        b.lib.set_lab(*(a.ctypes.data for a in (self.surf,self.drop,self.mount,self.log)))
        b.lib.observe(self.z.ctypes.data)
        self.t=t;b.lib.fork_at(t)
        if k is not None:self.set(k)
        assert 0<t<349 and self.run(t+1,'base' if k is None else 'test')==t
        assert b.v.mj_copyData(self.saved._address,b.m._address,b.d._address)
        b.lib.fork_at(-t)
    def suffix(self,k=None,n=350):
        b=self.sim;t=self.t
        if k is not None:self.set(k)
        assert b.v.mj_copyData(b.d._address,b.m._address,self.saved._address)
        self.y[t:n].fill(0);self.z[t:n].fill(0);self.log[t:n].fill(0)
        assert self.run(n,'base' if k is None else 'test')==n
        return self.y[:n],self.z[:n],self.log[:n],self.state,self.x,self.seg,self.off
def parity(source,cases,configs):
    sim=Fork(source)
    fresh=Lab(full=True,walk=False,source=source)
    begin=time.time()
    for i,c in enumerate(cases):
        t=c[3]+(i%32)
        for k in configs:
            sim.prefix(c,t,k)
            data=fresh.simulate(c,'base' if k is None else 'test')
            for repeat in range(2):
                seq=sim.suffix(k)
                for j in range(4):
                    if not np.array_equal(data[j],seq[j]):raise AssertionError((i,j,repeat,np.where(data[j]!=seq[j])[0][0]))
    print('fork identical',len(cases),len(configs),time.time()-begin)
if __name__=='__main__':
    parity(controller('reg1'),grid(8151000,12,[.25,.49,.69]),[None,[.21,.05,.10,42,.39,1,0,.78]])

