"""Offline only. Pair and diagnose the sealed transfer-v2 failures."""
from . import teacher as th, bench as b
from .teacher import *
from .north import nn,effect
from collections import Counter
P=ct.c_void_p
CACHE=ROOT/'runs/seat_teacher'
def setup_teacher():
    base=(HERE/'settle.c').read_text().replace('static int assist(', 'static int baseline(')
    # Assist runs only after the original safety checks. All policies retain
    # bounded_motion and inside. Previous raw is private and never sent directly.
    code=base+"""
static int (*teacher)(const double*,double*);
API void bind_net(int(*cb)(const double*,double*)){teacher=cb;}
static int assist(const double*p,double*s,int t,const double*o,double*u){
    int j=t-100;
    if(!gains[5] || gains[0]==.05)return baseline(p,s,t,o,u);
    if(j<(int)gains[0]){
        double from=gains[0];gains[0]=.05;
        int rc=baseline(p,s,t,o,u);
        gains[0]=from;return rc;
    }
    double x[61],raw[14];
    memcpy(x,o,sizeof(x));
    if(s[950])memcpy(x+34,s+920,14*sizeof(double));
    if(teacher(x,raw))return lockout(s,18);
    for(int i=0;i<14;i++){
        double a=i>=5&&i<=8?.5:.7,last=s[950]?s[934+i]:o[34+i];
        s[920+i]=raw[i];
        u[i]=s[934+i]=a*raw[i]+(1.-a)*last;
    }
    s[950]+=1;s[984]+=1;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
"""
    cfg={'stock':[0]*6,'parent':[.05,-.07,-.19,0,9,2]}
    for j in (0,20,35,50):cfg[str(j)]=[j,-.07,-.19,0,9,2]
    b.init(code,cfg,'unified')
    global cb,model
    model=sm.model('sitstand')
    @ct.CFUNCTYPE(ct.c_int,ct.POINTER(ct.c_double),ct.POINTER(ct.c_double))
    def cb(x,u):
        try:
            obs=np.ctypeslib.as_array(x,shape=(61,)).astype('f')
            np.ctypeslib.as_array(u,shape=(14,))[:]=model(obs)
            return 0
        except Exception:return 1
    b.bench.bridge.bind_net.argtypes=[P]
    b.bench.bridge.bind_net(cb)
def collect(item):
    key,old,net=item
    outputs=[]
    original=b.bench.run
    def wrap(*a,**kw):
        v,y=original(*a,**kw)
        outputs.append(y)
        return v,y
    with patch.object(b.bench,'run',wrap):
        _,g=b.work(key)
    assert g['parent']['trajectory']==old['trajectory']
    rise=old['rise_start']
    y=outputs[1]
    for m,j in enumerate([0,20,35,50]):
        end=rise+j+int(key[3] in ('drop','combo') and j>22)
        assert np.array_equal(y[:end],outputs[m+2][:end])
    sign='back' if old['fall_pitch']<0 else 'front'
    return key,sign,{name:[int(a['fall']),int(effect(a)),int(a['refused'])] for name,a in {**g,'ONNX':net}.items()}
def pairs():
    _,n=nn('nnsecond')
    _,q=read('second')
    for (k,a),(l,g) in zip(n,q):
        assert k==l
        if g['candidate']['fall'] and not a['fall']:yield k,g['candidate'],a
if __name__=='__main__':
    data=list(pairs())
    with ProcessPoolExecutor(7,initializer=setup_teacher) as pool:
        rows=list(pool.map(collect,data))
    for sign in ('front','back'):
        print(sign,{m:np.sum([g[m] for k,s,g in rows if s==sign],axis=0).tolist() for m in rows[0][2]})
    (HERE/'diagnostic.json').open('x').write(json.dumps(rows))
