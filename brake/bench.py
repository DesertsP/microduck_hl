"""A/B candidates with explicit DLL dispatch, shared prehistory and fixed baselines."""
from .cases import *
from q13 import challenge as C
DIR=Path(__file__).resolve().parent
PARENT=J.E.payload
NAMES=['q12','joint','onnx','teacher_joint','student']
def code(params=None,body=None):
    src=PARENT()
    action='API int duck_action('
    step='API int candidate('
    assert src.count(action)==src.count(step)==1
    src=src.replace(action,'static int brake_parent_action(')
    src=src.replace(step,'API int candidate(const double*,double*,const double*,double*);\nstatic int brake_parent_walk(')
    if params is None:
        var='static const double*br; API void set_br(const double*p){br=p;}'
    else:
        var='static const double br[]={'+','.join(map(str,params))+'};'
    return src+'\n'+var+'\n'+(body or (DIR/'transfer.c').read_text())
BIND="""
typedef int (*Transfer)(const double*,double*);
static Transfer send;
API void set_brake(Transfer fn){send=fn;}
"""
def setup(profile='original',frozen=None,body=None):
    global lib,orig,priorrun,rawmem
    base=A.bridge
    def bridge(*args):
        text=base(*args)
        pivot='memset(walk_state,0,4096*sizeof(double));'
        assert text.count(pivot)==1
        return text.replace(pivot,pivot+'if(arm==2 && send)send(s,walk_state);')
    with patch.object(A,'bridge',bridge),patch.object(J,'EXT',J.EXT+BIND):
        J.setup(profile,None)
    # Keep the historical student in its own original library.
    orig=A.obj.dll.candidate
    lib=ct.CDLL(str(S.native.compile_text('q13br',code(frozen,body))))
    for name in ['load_payload','set_brake']:
        f=getattr(A.obj.bridge,name);f.argtypes=[ct.c_void_p];f.restype=None
    if frozen is None:
        lib.set_br.argtypes=[ct.c_void_p];lib.set_br.restype=None
    priorrun=A.run
    rawmem={}
    D.run_plain=execute
    A.run=execute

def execute(key,name):
    custom=name not in NAMES
    if custom:
        if name!='locked':
            pars=rawmem[name]
            lib.set_br(pars.ctypes.data)
        A.obj.bridge.load_payload(lib.duck_action)
        A.obj.bridge.set_brake(lib.brake_transfer)
        A.obj.dll.candidate=lib.candidate
    else:
        A.obj.bridge.load_payload(J.tested.duck_action)
        A.obj.bridge.set_brake(None)
        A.obj.dll.candidate=orig
    try:
        result=priorrun(key,'student' if custom else name)
        if custom:
            result['sent']=int(A.obj.walk[1860])
            result['seat_end']=int(A.obj.seat.sim.state[1860])
        return result
    finally:
        A.obj.dll.candidate=orig
def params(items):
    rawmem.update({n:np.ascontiguousarray(v,dtype=float) for n,v in items.items()})

def smoke():
    setup()
    ref=[0.]*20
    early=ref[:];early[:5]=[80,.04,-1.,1.,-.025]
    late=ref[:];late[8:14]=[10,.04,-1.,1.,0.,.025]
    params(dict(noop=ref,early=early,late=late))
    seq=[]
    def watch(fn):
        def record(*args):
            y=fn(*args)
            seq.append(y)
            return y
        return record
    A.raw=watch(A.raw);A.session=watch(A.session)
    rows=[]
    for k in list(design(14100000,1))[:3]:
        seq.clear()
        names=NAMES+['noop','early','late']
        _,g=D.one((k,names))
        assert g['student']['hash']==g['noop']['hash']
        z=seq[names.index('noop')]
        assert g['noop']['sent']==1,g['noop']
        splits=[]
        for y in seq[-2:]:
            first=np.flatnonzero(np.any(z!=y,axis=1))[0]
            splits.append(int(first)-(len(z)-300))
        assert splits==[80,200],splits
        print(k,splits,flush=True)
        rows.append([k,g,splits])
    d=OUT/'wire01';d.mkdir(exist_ok=False)
    (d/'audit.json').write_text(json.dumps(dict(model=MODEL,hz=50,scale=1,filter=[.5,.7],digest=sha(code()),rows=rows)))
if __name__=='__main__':smoke()
