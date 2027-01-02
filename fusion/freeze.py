"""Freeze once. Emit two independent pure C translation units; no ONNX runtime."""
from .selection import *
import shutil,subprocess
from sim import native
locked=root/'frozen'
archive=root/'evidence'
files=['joint.bin','wide.bin','exact.bin','branch.bin','direct.bin']
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def payload(k,blob,inc):
    w=np.frombuffer(blob,dtype='<f4')
    n=(len(w)-51)//779
    assert len(w)==51+n*779 and np.isfinite(w).all()
    array=',\n'.join(','.join('%.9ef'%z for z in w[i:i+12])for i in range(0,len(w),12))
    body=source()
    ix=body.index('static const double* F;')
    end=body.index('static int detect(',ix)
    frozen=body[:ix]+'static const double F[]={'+','.join(map(str,extend(k)))+'};\nstatic const int width='+str(n)+';\nstatic const float regions[]={\n'+array+'};\n'+body[end:]
    seatparams=params.copy()
    for i in [4,5,6,7,36,37,38]:seatparams[i]*=1.+k[29]
    k=extend(k)
    if k[41] or k[42]:seatparams[12]=0.;seatparams[25]=1.
    body=seat_body()
    body=inc+body[body.index('#define F (br+52)'):]
    return frozen,b.H.code(seatparams+k,body)
def materialize(folder):
    info=json.loads((folder/'lock.json').read_text())
    for name,h in info['resources'].items():
        assert digest(folder/name)==h,name
    a,c=payload(info['k'],(folder/'feedback.bin').read_bytes(),(folder/'seat.inc').read_text())
    assert [j.sha(t.encode())for t in [a,c]]==info['sources']
    return a,c
def identity(k,walk,sit):
    start_score()
    a=ct.CDLL(str(native.compile_text('fusion_walk',walk+j.WRAP)))
    a.tune.argtypes=[ct.c_void_p];a.tune.restype=None
    a.tune(j.lab.gains.ctypes.data)
    a.candidate.argtypes=[ct.c_void_p]*4
    lib=ct.CDLL(str(native.compile_text('fusion_seat',sit)))
    save=j.lab.policies['test']
    jobs=cohort(111990000,22)
    count=0
    for job in jobs[:22]:
        r=long(job,k)
        j.lab.policies['test']=a.long_soft
        try:z=long(job,k)
        finally:j.lab.policies['test']=save
        assert (r['hash'],r['controls'])==(z['hash'],z['controls']),(job,'walk')
        count+=int(r['fall']>=0)
    for job in jobs[22:]:
        r=chair(job,k)
        with patch.object(b.H,'lib',lib),patch.object(lib,'candidate',a.candidate):
            z=chair(job,k,'locked')
        assert r['hash']==z['hash'],(job,'chair')
    print('C parity',len(jobs),count,flush=True)
def freeze(k,folder):
    folder.mkdir(exist_ok=False)
    for a,c in [(files[int(k[27])],'feedback.bin'),('seat.inc','seat.inc')]:
        shutil.copyfile(out/a,folder/c)
    walk,sit=payload(k,(folder/'feedback.bin').read_bytes(),(folder/'seat.inc').read_text())
    identity(k,walk,sit)
    sources=[j.sha(t.encode()) for t in (walk,sit)]
    release=out/'release'
    release.mkdir(exist_ok=True)
    for filename,src in [('walk.c',walk),('sit.c',sit)]:
        (release/filename).write_bytes(src.encode())
    manifest=dict(k=k,sources=sources,resources={p.name:digest(p)for p in folder.iterdir() if p.is_file()},
        scripts={p.name:digest(p)for p in root.iterdir() if p.suffix in ('.py','.c') or p.name=='ACCEPTANCE.md'},
        base='a167565',teacher=j.HASH,sit_teacher=b.A.MODEL,engine=j.sha(j.extended().encode()),
        recorded=dt.datetime.now().astimezone().isoformat())
    (folder/'lock.json').write_text(json.dumps(manifest,indent=2))
    assert materialize(folder)==(walk,sit)
def verify():
    lock=json.loads((locked/'lock.json').read_text())
    for p,h in lock['scripts'].items():assert digest(root/p)==h,p
    assert digest(out/files[int(lock['k'][27])])==lock['resources']['feedback.bin']
    assert digest(out/'seat.inc')==lock['resources']['seat.inc']
    assert j.sha(j.extended().encode())==lock['engine']
    return lock['k']
def freeze_selected():
    folder=out/'review'
    decision=json.loads((folder/'decision.json').read_text())
    assert aggregate(folder)==decision
    freeze(decision['k'],locked)
    shutil.copyfile(folder/'decision.json',root/'selection.json')
    shutil.copyfile(folder/'arms.json',root/'arms.json')
if __name__=='__main__':
    if sys.argv[1]=='pilot':freeze(anchor(),out/'pilot')
    elif sys.argv[1]=='seal':freeze_selected()
    elif sys.argv[1]=='emit':
        for name,body in zip(['walk.c','sit.c'],materialize(locked)):
            with (out/name).open('xb') as f:f.write(body.encode())

