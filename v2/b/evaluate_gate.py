"""Development-only prognosis coverage, error and lead-time summaries."""
from .prepare import load,OUT
from .policy import HERE
from .forecast import program
from sim.native import compile_text
import numpy as np
import ctypes as ct
import sys,time
def inspect(O):
    code=program()+'\nstatic double kb[12];\n'+'\n'.join((HERE/p).read_text(encoding='utf8') for p in ('prognosis.h','inertia.h'))
    d=ct.CDLL(str(compile_text('prestabilize',code)))
    d.inspect_b.argtypes=(ct.c_void_p,ct.c_int,ct.c_int,ct.c_void_p)
    d.inspect_b.restype=None
    risk=np.full(O.shape[:2],-99.)
    for i in range(0,len(O),120):
        o=np.ascontiguousarray(O[i:i+120],dtype=np.float64)
        d.inspect_b(o.ctypes.data,o.shape[1],len(o),risk[i:].ctypes.data)
    return risk
def review(name):
    start=time.time()
    rows,o,f=load(name)
    labels=np.array([r['kind'] for r in rows])
    fall=np.array([r['fall'] for r in rows])
    good=np.array([r['success'] for r in rows])
    t0=np.array([r['first10'] if r['first10']!=None else 410 for r in rows])
    risk=inspect(o)
    np.save(OUT/name/'inertia.npy',risk)
    mat=labels=='mat';wood=labels=='wood'
    for phase,m in [('backward',(o[:,:,48]>.05)&(o[:,:,3]<-.040)),('forward',(o[:,:,48]>.05)&(o[:,:,3]>.040)),
                    ('brake-front',(o[:,:,48]<.05)&(o[:,:,3]>.025)),('brake-back',(o[:,:,48]<.05)&(o[:,:,3]<-.040))]:
        print(name,phase,'thr active all_fall mat_fall mat_early lead median mat_good wood_good')
        for t in [.1,.15,.2,.25,.3,.4,.5,.65,.8]:
            gate=m&(risk>t)
            hit=gate.any(1)
            early=hit&(gate.argmax(1)<t0-5)
            if not hit.any():continue
            vals=(t0-gate.argmax(1))[hit&fall&mat]
            print(t,hit.sum(),(hit&fall).sum(),(hit&fall&mat).sum(),(early&fall&mat).sum(),np.median(vals) if vals.size else None,(hit&good&mat).sum(),(hit&wood&good).sum())
    print('elapsed',time.time()-start,flush=True)
if __name__=='__main__':
    for s in sys.argv[1:]:review(s)
