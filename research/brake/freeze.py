"""Hash one final selection after reproducing its dev/selection rows."""
from .holdout import *
def verify_callbacks(lib,k):
    send=lib.brake_transfer
    send.argtypes=[ct.c_void_p]*2;send.restype=ct.c_int
    x=np.zeros(4096);y=np.zeros(4096)
    assert not send(x.ctypes.data,y.ctypes.data) and not np.any(y)
    x[1860]=300;x[902]=1
    ok=send(x.ctypes.data,y.ctypes.data)
    enabled=int(k[12]>=0)
    assert ok==enabled
    assert set(np.flatnonzero(y))<=set([1860,1861,1862])
    assert not send(x.ctypes.data,y.ctypes.data)
    assert not send(x.ctypes.data,x.ctypes.data)
    lib.candidate.argtypes=[ct.c_void_p]*4
    l=S.Lab(False,False,False,lab_source())
    ref=l.dll.candidate;ref.argtypes=[ct.c_void_p]*4
    for axis in [48,49,50]:
        obs=np.zeros(61);obs[5]=-1;obs[axis]=.12
        obs[3]=.08;obs[1]=.3
        before=np.zeros(4096);after=y.copy()
        z=np.zeros(14);w=z.copy()
        args=(l.rt.params.ctypes.data,)
        rc=lib.candidate(*args,after.ctypes.data,obs.ctypes.data,z.ctypes.data)
        exp=ref(*args,before.ctypes.data,obs.ctypes.data,w.ctypes.data)
        assert rc==exp==0 and np.array_equal(z,w) and not after[1860]
    return dict(transfer=enabled,nonzero_axes=3)
def freeze(tag,name,n):
    d=OUT/tag;plan=json.loads((d/'plan.json').read_bytes())
    body=(d/'transfer.c').read_text()
    assert sha(H.code(body=body))==plan['source']
    k=plan['options'][name]
    src=H.code(k,body)
    assert 'set_br(' not in src and 'onnx' not in body.lower()
    audit=J.E.verify(src)
    H.setup(plan['profile'],k,body)
    audit['callback']=verify_callbacks(H.lib,k)
    rows=read(tag,OUT)
    probes=list(range(0,len(rows),max(1,len(rows)//44)))
    for i in probes:
        key,ref=rows[i]
        _,g=D.one((key,NAMES+['locked']))
        for actor,v in g.items():
            x=ref[name if actor=='locked' else actor]
            for f in ['hash','prefix','fall','done','hard','refused']:assert x[f]==v[f],(i,actor,f)
    info=dict(name=name,tag=tag,n=n,profile=plan['profile'],params=k,model=MODEL,filter=[.5,.7],scale=1,hz=50,
       base=sha(PARENT()),source=sha(src),body=sha(body),audit=audit,probes=probes,expected=fingerprint(d/'stats.gz'),
       constants=fingerprint(S.native.PKG/'constants.bin'),velstand=fingerprint(S.MODEL),
       git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),utc=time.strftime('%Y-%m-%dT%H:%M:%SZ',time.gmtime()))
    lock=DIR/'freeze';lock.mkdir(exist_ok=False)
    (lock/'extension.c').write_bytes(body.encode())
    (lock/'lock.json').write_bytes(json.dumps(info,indent=1).encode())
    with (OUT/'frozen.c').open('xb') as f:f.write(src.encode())
    # JSON object keys (notably integer skill slots) are serialized as strings.
    assert resolve(lock)[0]==json.loads(json.dumps(info))
def check_existing():
    d=DIR/'freeze'
    info,body=resolve(d)
    k=info['params']
    src=H.code(k,body)
    assert (OUT/'frozen.c').read_bytes()==src.encode()
    audit=J.E.verify(src)
    H.setup(info['profile'],k,body)
    audit['callback']=verify_callbacks(H.lib,k)
    assert json.loads(json.dumps(audit))==info['audit']
    print(info['source'],len(info['probes']),audit['callback'])
if __name__=='__main__':freeze(sys.argv[1],sys.argv[2],int(sys.argv[3]))
