"""Emit immutable C. The development loader and all labels are excluded."""
from .route import *

from impulse import contracts as check,recovery
def embed(src,cfg):
    name,k=cfg
    n,blob=readfit(name)
    a=src.index('static const float *region_b;')
    b=src.index('static void feedback_b(',a)
    decl='static const int count_b='+str(n)+';\n'
    decl+='static const double knob_b[64]={'+','.join(map(str,k))+'};\n'
    # Nine significant decimal digits suffice to round-trip binary32.
    decl+='static const float region_b[]={\n'
    decl+=''.join(','.join(format(float(v),'.9e')+'f' for v in blob[i:i+12])+',\n' for i in range(0,len(blob),12))
    return src[:a]+decl+'};\n'+src[b:]
def supervised(src):
    src=src.replace('VALID_R=512','VALID_R=512, OPEN_R=1024').replace('bits>1023','bits>2047')
    key='    if(r[0]==READY_R){'
    assert src.count(key)==1
    src=src.replace(key,(DIR/'service.c').read_text(encoding='utf-8-sig')+'\n    if(!test && r[0]==READY_R){')
    return src
def build(cfg):
    src=supervised(embed(source(),cfg))
    assert 'API void set_b(' not in src
    assert 'API int task_r(' in src and src.startswith(parent())
    return src
def checks(src):
    # Simulated publisher explicitly declares an unobstructed test arena.
    probe=src.replace('API int task_r(', 'API int guarded_r(')+'\nAPI int task_r(const double*p,double*s,const double*o,double*u,int f,int b,int t,int n){\n    return guarded_r(p,s,o,u,f,b|OPEN_R,t,n);\n}\n'
    out=check.contracts(probe)
    lab=Lab(False,False,False,src)
    step=lab.dll.task_r
    step.argtypes=[ct.c_void_p]*4+[ct.c_int]*4
    def invoke(bits,j,s,v):
        o=np.zeros(61);o[5]=-1.;o[48]=v
        u=np.full(14,777.)
        rc=step(lab.rt.params.ctypes.data,s.ctypes.data,o.ctypes.data,u.ctypes.data,127,bits,5,j)
        assert not rc or (u==777.).all()
        return rc
    for flag in (64,128):
        s=np.zeros(4096)
        for j in range(1,50):
            assert invoke(1549+(flag if j==8 else 0),j,s,.2)==0
            assert s[3613]==(.2 if j<8 else 0.)
    s=np.zeros(4096)
    assert invoke(525,1,s,.2)==2 and s[9]==38
    out['unknown']=1;out['latched']=2
    return out
def activate():
    recovery.mock=arena_mock
    recovery.OUT=STORE
original_mock=recovery.mock
def arena_mock(src):
    return original_mock(src).replace('return manage_r(p,s,o,u,flags,bits,token,seq,test);',
                                      'return manage_r(p,s,o,u,flags,test?(bits|OPEN_R):bits,token,seq,test);')
if __name__=='__main__':
    cfg=joint()
    src=build(cfg)
    print(sha(src.encode()),len(src),checks(src),flush=True)
    activate()
    w=recovery.Sequence(src)
    c,k,f,_=recovery.tasks(91051000,1)[0]
    print(recovery.entry(c,k,f,'test',w)[0])

