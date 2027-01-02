"""Measured-input replay and ABI/safety smoke checks, no service calls."""
from . import lab as L
from .lab import r,np,ct,select,HERE,json,hashlib,SYS
def main():
    L.load()
    result={}
    for n in ('q12','v5','q13','onnx'):
        select(n)
        h,u,a=r.prime(91)
        e=np.abs(a-r.x['u'][r.T-166:r.T+91])
        indices=np.where(e.max(axis=1)>1e-7)[0]
        result[n]=dict(first=int(indices[0])-166 if len(indices) else None,
            peak_deg=float(np.degrees(e.max())),v6_trigger=bool(h[926]))
        if n=='q12':
            assert e.max()==0
            y,u,rc=r.replay_case(r.pars['new'],60,False)
            with np.load(r.DIR/'rise.npz') as ref:assert np.array_equal(y,ref['new_0_60'])
        if n=='v5':v5=a
        if n=='q13':assert np.array_equal(a,v5)
    def test(actor,slot,flags,count):
        dll=L.models[actor]
        h=np.zeros(4096);u=np.zeros(14);digest=hashlib.sha256()
        for j in range(count):
            i=r.T-166+j
            o=np.r_[r.real[i,17:],r.real[i,14:17],r.real[i,:14]-r.home,r.x['w'][i],u,np.zeros(13)].astype('f').astype('d')
            if slot==0:o[48]=-.04
            args=(r.p.ctypes.data,h.ctypes.data,o.ctypes.data,u.ctypes.data,flags)
            rc=dll.duck_action(*args,slot) if slot else dll.duck_step(*args)
            digest.update(u.tobytes()+h.tobytes())
            if rc:break
        return rc,j+1,digest.hexdigest()
    counts={}
    for slot in (0,*range(2,10)):
        args=(slot,223 if slot else 31,150)
        ref=test('q12',*args)
        assert ref==test('q13',*args)
        counts[slot]=ref[1]
    for flag in (0,31,95,222):
        a=test('q12',1,flag,1)
        assert a[0] and a==test('q13',1,flag,1)
    result['parity_calls']=counts
    result['field']=L.sha(L.field())
    result['q13_source']=L.sha(L.build())
    result['private_scripts']={n:hashlib.sha256((SYS/n).read_bytes()).hexdigest() for n in ['q12_rise.py','q12_gap.py','gap01.py','replay.py','plant.c']}
    print(result)
    with (HERE/'audit.json').open('x') as f:json.dump(result,f,indent=2)
if __name__=='__main__':main()
