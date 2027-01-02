"""Offline pure C export. No real/ files, transport, service or installer."""
from .arena import *
from . import lab as L
from impulse.contracts import contracts
FOLDER=HERE/'balance'/'lock'
def as_c(ext,k,weights=None):
    base=source()
    assert base.count('API int duck_action(')==1 and ext.count('static int student(')==1
    assert np.isfinite(k).all()
    arr='static const double params[]={'+','.join(map(str,k))+'};\n'
    if weights is not None:
        data=np.ascontiguousarray(weights,float).ravel()
        assert np.isfinite(data).all()
        arr+='static const double weights[]={\n'+''.join(','.join(map(str,data[i:i+6]))+',\n' for i in range(0,len(data),6))+'};\n'
    controller=base.replace('API int duck_action(','static int joint_action(')
    student=ext.replace('duck_action(','joint_action(').replace('static int student(','API int duck_action(')
    code=controller+'\n'+arr+student
    assert code.count('API int duck_action(')==1 and 'onnx' not in student.lower()
    assert 'choose(' not in student and 'seed' not in student and 'obs[51]' not in student
    return code
def payload():
    lock=json.loads((FOLDER/'lock.json').read_bytes())
    ext=(FOLDER/'student.c').read_text()
    assert sha(ext)==lock['ext'] and lock['parent']==sha(source())
    w=np.load(FOLDER/'weights.npy') if lock['weights'] else None
    code=as_c(ext,lock['params'],w)
    assert sha(code)==lock['source']
    return code
def bind():
    lib=ct.CDLL(str(S.native.compile_text('balance3h',payload())))
    lib.duck_action.argtypes=[ct.c_void_p]*4+[ct.c_int]*2
    lib.candidate.argtypes=[ct.c_void_p]*4
    L.models['student']=lib
def verify(code):
    c=contracts(code+'\nAPI void tune(const double*k){}\n')
    r=S.Lab(False,False,False,lab_source())
    dll=ct.CDLL(str(S.native.compile_text('balance3h',code)))
    p=r.rt.params
    assert dll.duck_check(ct.c_void_p(p.ctypes.data),p.size)==1
    for lib in [r.dll,dll]:
        lib.duck_action.argtypes=[ct.c_void_p]*4+[ct.c_int]*2
        lib.candidate.argtypes=[ct.c_void_p]*4
    rng=np.random.default_rng(93291)
    obs=np.zeros((350,61));obs[:,5]=-1
    obs[:,:5]=rng.normal(0,.02,(350,5))
    obs[60:190,48]=.16;obs[190:230,48]=-.13
    def test(lib,slot,flags,limit):
        s=np.zeros(4096);u=np.zeros(14);digest=hashlib.sha256()
        for i,x in enumerate(obs[:limit].copy()):
            x[34:48]=u
            args=[a.ctypes.data for a in (p,s,x,u)]
            rc=lib.duck_action(*args,flags,slot) if slot else lib.candidate(*args)
            digest.update(s.tobytes()+u.tobytes())
            if rc:break
        return rc,i+1,digest.hexdigest()
    for flag in [0,31,95,222,221,219,215,207]:
        before=test(r.dll,1,flag,1)
        assert before[0] and before==test(dll,1,flag,1)
    checks={}
    for slot in [0,*range(2,10)]:
        z=test(r.dll,slot,223,350)
        assert z==test(dll,slot,223,350)
        checks[slot]=z
    return dict(task=c,identical=checks,invalid_flags=8)
def freeze(tag,name,count):
    src=TMP/tag
    plan=json.load(open(src/'plan.json'))
    k,h=plan['params'][name]
    ext=(src/'student.c').read_text()
    assert plan['ext']==sha(ext)
    w=None
    if h:
        path=next(f for f in TMP.rglob('*.npy') if f.stat().st_size<10_000_000 and fingerprint(f)==h)
        w=np.load(path)
    code=as_c(ext,k,w)
    audit=verify(code)
    info=dict(params=k,weights=h,source=sha(code),ext=sha(ext),parent=sha(source()),tag=tag,name=name,n=count,
        start=12900000,git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        constants=fingerprint(S.native.PKG/'constants.bin'),model=MODEL,execution=fingerprint(S.MODEL),
        audit=audit,utc=time.strftime('%Y-%m-%dT%H:%M:%SZ',time.gmtime()))
    FOLDER.mkdir(exist_ok=False)
    (FOLDER/'student.c').write_bytes(ext.encode())
    if h:(FOLDER/'weights.npy').write_bytes(path.read_bytes())
    (FOLDER/'lock.json').write_bytes(json.dumps(info,indent=1).encode())
    (FOLDER/'manifest.json').write_bytes(json.dumps({x.name:[fingerprint(x),x.stat().st_size,True] for x in FOLDER.iterdir()}).encode())
    assert payload()==code
    print(info['source'],audit['task'])
if __name__=='__main__':
    if len(sys.argv)==4:freeze(sys.argv[1],sys.argv[2],int(sys.argv[3]))
    else:
        with (TMP/'frozen.c').open('xb') as f:f.write(payload().encode())
