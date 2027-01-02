"""Native ABI diagnostic only. Synthetic packet fixtures, no physical actions."""
from .compat import *
from . import compat as G
def run():
    setup()
    lab=S.Lab(False,False,False,lab_source())
    p=lab.rt.params
    slot=ct.c_void_p
    out={}
    for name,lib in [('earlier',H.lib),('advance',G.adv)]:
        assert lib.duck_check(slot(p.ctypes.data),p.size)==1
        step=lib.task_r
        step.argtypes=[slot]*4+[ct.c_int]*4
        values={}
        for bits in [525,1549]:
            s=np.zeros(4096)
            o=np.zeros(61);o[5]=-1.;o[48]=.2
            u=np.full(14,777.)
            rc=step(p.ctypes.data,s.ctypes.data,o.ctypes.data,u.ctypes.data,127,bits,5,1)
            unchanged=bool(np.all(u==777.))
            assert not rc or unchanged
            values[str(bits)]=dict(rc=rc,reason=int(s[9]),untouched=unchanged)
        out[name]=values
    print(out)
    assert out['earlier']['525']['rc']==out['advance']['1549']['rc']==0
    assert out['earlier']['1549']['rc'] and out['advance']['525']['rc']
    meta=dict(interfaces=out,source=resolve(DIR/'freeze')[0]['source'],advance=inspect()[1],git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),driver=fingerprint(__file__))
    with (DIR/'PROTOCOL.json').open('x')as f:json.dump(meta,f,indent=1)
if __name__=='__main__':run()
