"""Post-hoc only, never train on the confirmation cases."""
from . import rescue as r,bench as b
from .rescue import *
from .score3 import verify
import inspect
def base():
    code=(HERE/'confirm5/assist.c').read_text()
    assert hashlib.sha256(code.encode()).hexdigest()==json.loads((HERE/'confirm5.json').read_bytes())['sha']
    i=code.index('static int assist(')
    a=code[i:].replace('static int assist(', 'static int v5(')
    for j,val in enumerate([.7,1.,16.,6.,1.5,10.]):a=a.replace(f'gains[{j}]',str(val))
    return code[:i]+a
def setup():
    global cb,model
    code=base()+inspect.getsource(r.setup_teacher).split('code=base+"""')[1].split('"""')[0]
    code=code[:code.index('    if(!gains[5] || gains[0]')]+'''
    if(!gains[5])return APPLIED;
    if(gains[5]<0||j<gains[0])return v5(p,s,t,o,u);
    '''+code[code.index('double x[61]'):]
    cfg={'stock':[0]*6,'parent':[0]*5+[-1]}
    for j in (0,10,20,30,45,65):cfg[str(j)]=[j,0,0,0,0,1]
    b.init(code,cfg,'unified')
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
def collect6(item):
    key,old,net=item
    outputs=[]
    original=b.bench.run
    def wrap(*a,**kw):
        v,y=original(*a,**kw)
        outputs.append(y)
        return v,y
    with patch.object(b.bench,'run',wrap):_,g=b.work(key)
    assert g['parent']['trajectory']==old['trajectory']
    for m,j in enumerate([0,10,20,30,45,65]):
        end=old['rise_start']+j+int(key[3] in ('drop','combo') and j>22)
        assert np.array_equal(outputs[1][:end],outputs[m+2][:end])
    return key,'back' if old['fall_pitch']<0 else 'front',{name:[int(a['fall']),int(effect(a)),int(a['refused'])] for name,a in {**g,'ONNX':net}.items()}
if __name__=='__main__':
    data=[(k,g['candidate'],g['ONNX']) for k,g in verify('confirm5') if g['candidate']['fall'] and not g['ONNX']['fall']]
    with ProcessPoolExecutor(16,initializer=setup) as pool:rows=list(pool.map(collect6,data))
    for sign in ('front','back'):
        print(sign,{m:np.sum([g[m] for k,s,g in rows if s==sign],axis=0).tolist() for m in rows[0][2]})
    (HERE/'diagnostic6.json').open('x').write(json.dumps(rows))
