"""Direct ABI fault injections; never asserts the safety of motor hardware."""
from .suite import *
def contracts(src):
    lab=Lab(False,False,False,src)
    step=lab.dll.task_r
    step.argtypes=[ct.c_void_p]*4+[ct.c_int]*4
    def call(s,o,flags=127,bits=525,task=5,seq=1):
        u=np.full(14,777.,float)
        e=step(lab.rt.params.ctypes.data,s.ctypes.data,o.ctypes.data,u.ctypes.data,flags,bits,task,seq)
        if e:assert np.all(u==777.)
        else:assert np.all(np.isfinite(u)) and np.max(abs(u))<3.5
        return e
    def obs():
        a=np.zeros(61);a[5]=-1.;return a
    def state():return np.zeros(4096)
    result=Counter()
    for bit in range(5):
        s=state()
        assert call(s,obs(),127-(1<<bit))==2
        assert call(s,obs(),seq=2)==2
        result['health']+=1
    for j in range(61):
        for x in [np.nan,np.inf,-np.inf]:
            s=state();o=obs();o[j]=x
            assert call(s,o)==2
            assert call(s,obs(),seq=2)==2
            result['nonfinite']+=1
    for mask in [31,63,95]:
        s=state();a=obs()
        assert call(s,a,mask)==0
        a[5]=0.;a[3]=-1.
        for t in range(2,75):
            assert call(s,a,mask,seq=t)==1 and s[0]==1
        for t in range(75,86):assert call(s,a,seq=t)==1
        assert call(s,a,seq=86)==0 and s[0]==2
        assert call(s,a,mask,seq=87)==2
        assert call(s,a,seq=88)==2
        result['permission']+=1
    s=state();a=obs();a[48]=.2
    assert call(s,a)==0
    assert call(s,a,bits=525+256,seq=2)==2 and call(s,a,seq=3)==2
    result['takeover']=1
    # Metamorphic guard test: use synthetic post-recovery state only for
    # negative API paths. Physical get-up and positive transitions run separately.
    for bits,task,seq in [(525-8,5,10),(525-4,5,10),(525,9,10),(525,5,1),(525+128,5,10),(525+64,5,10)]:
        s=state();s[0]=6.;s[6]=50.;s[2]=1.;s[900]=-1.
        s[3600:3609]=[2,5,1,0,1,7,1,25,200]
        call(s,a,bits=bits,task=task,seq=seq)
        assert s[3600]!=3
        result['veto']+=1
    # A second loss of balance can never start another attempt.
    s=state();s[3600:3609]=[3,5,1,0,1,9,1,25,200];a=obs();a[5]=0.;a[3]=-1.;a[48]=.2
    assert call(s,a,seq=2)==2 and s[9]==33
    assert call(s,a,seq=3)==2
    result['once']=1
    return dict(result)
from collections import Counter
if __name__=='__main__':
    from .verify import release
    print(contracts(release()))

