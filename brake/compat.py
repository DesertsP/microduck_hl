"""Offline linkage diagnostic only. Neither frozen translation unit is edited.
The post-sit walk callback runs in its own state buffer. This deliberately
excludes advance.task_r and never constitutes a new integrated release."""
from .holdout import *
REV='3574da7bf28ddaf318097882cbd03a1729d4e886'
def inspect():
    def get(name):return subprocess.check_output(['git','show',REV+':advance/frozen/'+name])
    meta=json.loads(get('lock.json'))['metadata']
    raw=get('controller.c')
    lock,_=resolve(DIR/'freeze')
    assert hashlib.sha256(raw).hexdigest()==meta['controller']
    assert meta['constants']==lock['constants'] and meta['execution']==lock['velstand']
    assert meta['gains']==json.loads((ROOT/'impulse/frozen/lock.json').read_bytes())['gains']
    return raw.decode(),meta['controller']
def setup():
    global adv
    setup_locked(DIR/'freeze','original')
    src,_=inspect()
    adv=ct.CDLL(str(S.native.compile_text('advtest',src)))
    adv.candidate.argtypes=[ct.c_void_p]*4
    assert adv.duck_check(ct.c_void_p(A.obj.rt.params.ctypes.data),A.obj.rt.params.size)==1 if hasattr(A.obj,'rt') else True
def test(k):
    assert not k[2]
    seq=[]
    def capture(fn):
        def log(*args):
            y=fn(*args)
            seq.append(hashlib.sha256(y[:-100].tobytes()).hexdigest())
            return y
        return log
    names=NAMES+['locked']
    with patch.object(A,'raw',capture(A.raw)),patch.object(A,'session',capture(A.session)):
        _,g=D.one((k,names))
        with patch.object(A.obj,'default',adv.candidate),patch.object(H,'orig',adv.candidate),patch.object(H.lib,'candidate',adv.candidate):
            for n,src in [('teacher_joint','onnx'),('student','student'),('locked','locked')]:
                r=H.execute(k[:7],src)
                assert seq[-1]==seq[names.index(n)],(k,n)
                g[n+'_advance']=r
    assert len(seq)==9
    return summary(k,g)
def launch(n,size,tag):
    # The local sysid helper prepends another worktree. Resolve this package first
    # for Windows spawn even when main now contains an earlier brake snapshot.
    sys.path.insert(0,str(DIR.parent))
    grid=list(C.disturbances(15200000,size))+[k for k in design(15203000,size)if not k[2]]
    d=OUT/tag;d.mkdir(exist_ok=False)
    meta=stamp(tag,grid,DIR/'freeze','original')
    meta.update(driver=fingerprint(__file__),revision=REV,advance=inspect()[1],names=NAMES+['locked','teacher_joint_advance','student_advance','locked_advance'])
    (d/'plan.json').write_text(json.dumps(meta))
    begin=time.time()
    with ProcessPoolExecutor(n,initializer=setup)as pool,gzip.open(d/'stats.gz','xt',compresslevel=2)as f:
        for i,(k,g) in enumerate(pool.map(test,grid,chunksize=2),1):
            assert list(g)==meta['names']
            f.write(json.dumps([k,g],allow_nan=False,separators=(',',':'))+'\n')
            if i%100==0:print(tag,i,len(grid),round(time.time()-begin),flush=True)
    assert i==len(grid)
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'),seconds=time.time()-begin)))
if __name__=='__main__':
    if sys.argv[1]=='smoke':
        setup()
        for k in list(C.disturbances(14190000,1))[::4]:
            print(test(k)[0])
    else:launch(int(sys.argv[1]),int(sys.argv[2]),sys.argv[3])
