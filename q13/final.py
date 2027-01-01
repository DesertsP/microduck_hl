"""Single locked payload, separate translation unit. No controller parameters in bridge."""
from . import arena as A,panel as D,delivery as E,challenge as C
from .arena import *
from . import motion as M
EXT="""
typedef int (*Payload)(const double*,double*,const double*,double*,int,int);
static Payload tested_action;
API void load_payload(Payload action){tested_action=action;}
static int student(const double*p,double*s,const double*o,double*u,int flags,int slot){
    return tested_action(p,s,o,u,flags,slot);
}
"""
def setup(profile,code):
    global tested
    D.configure(profile,EXT,{'student':([0.],None)})
    tested=ct.CDLL(str(S.native.compile_text('balance3h',code if code else E.payload())))
    A.obj.bridge.load_payload.argtypes=[ct.c_void_p]
    A.obj.bridge.load_payload.restype=None
    A.obj.bridge.load_payload(tested.duck_action)
    # Same post-sit candidate in both DLLs. Execution identity checked in walktest.
def measured(job):
    k,names=job
    D.P.push=(150+k[1]+k[7],k[8]) if len(k)>7 else None
    _,g=M.measure(k[:7],names,audit=True)
    assert g['q12']['prefix']==g['onnx']['prefix']
    assert g['joint']['prefix']==g['student']['prefix']==g['teacher_joint']['prefix']
    return k,g
def smoke():
    setup('original',source())
    for k in list(design(12158000,1))+list(C.disturbances(12158000,1)):
        a,g=D.one((k,BASES+['teacher_joint','student']))
        assert g['joint']==g['student']
        _,z=measured((k,BASES+['teacher_joint','student']))
        assert all(g[n][v]==z[n][v] for n in g for v in g[n])
    print('24 parent replays exact',flush=True)
def plan(n):
    return [('original',design(12900000,n)),('fir',design(12920000,n//2)),
            ('push',C.disturbances(12940000,n))]
def launch(group,keys,workers):
    lock=json.loads((E.FOLDER/'lock.json').read_bytes())
    assert sha(E.payload())==lock['source'] and lock['model']==MODEL
    tag='final01'+group
    profile='fir' if group=='fir' else 'original'
    keys=list(keys)
    names=BASES+['teacher_joint','student']
    d=TMP/tag;d.mkdir(exist_ok=False)
    engine=D.fir_engine() if profile=='fir' else D.lab.source()
    info=dict(names=names,keys=keys,model=MODEL,scale=1,filter=[.5,.7],hz=50,profile=profile,engine=sha(engine),
       git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),driver=fingerprint(__file__),
       controller=sha(source()),payload=lock['source'],ext=sha(EXT),lock=fingerprint(E.FOLDER/'lock.json'))
    (d/'plan.json').write_text(json.dumps(info))
    start=time.time()
    with ProcessPoolExecutor(workers,initializer=setup,initargs=(profile,None)) as pool,gzip.open(d/'stats.gz','xt',compresslevel=3) as f:
        for i,row in enumerate(pool.map(measured,((k,names) for k in keys),chunksize=3),1):
            assert list(keys[i-1])==list(row[0])
            f.write(json.dumps(row,allow_nan=False)+'\n')
            if not i%500:print(tag,i,len(keys),round(time.time()-start),flush=True)
    assert i==len(keys)
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'),seconds=time.time()-start)))
    D.show(tag)
if __name__=='__main__':
    if sys.argv[1]=='smoke':smoke()
    else:
        n=json.loads((E.FOLDER/'lock.json').read_bytes())['n']
        for group,keys in plan(n):
            if len(sys.argv)<3 or group in sys.argv[2:]:launch(group,keys,int(sys.argv[1]))
