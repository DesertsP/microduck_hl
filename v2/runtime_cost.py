"""Host wall time of calls on pre-recorded development inputs, including ctypes.
After an intervention the inputs still come from q09. Do not use this for
physics, feedback, ABI conformance, or predictions of board execution time.
"""
from . import trial as t
from .check import require
from pathlib import Path
import ctypes as ct
import time,json,argparse,numpy as np,platform

def measure(bundle,out):
    files=[p for p in (bundle/'freeze.json',bundle/'proposal.json') if p.is_file()]
    require(len(files)==1,"one source manifest")
    f=json.loads(files[0].read_bytes())
    cfg=json.loads((bundle/'knobs.json').read_bytes())
    require(len(cfg)==1 and f["actor"] in cfg,"one actor")
    f.setdefault("knobs",cfg[f["actor"]])
    require(f["knobs"]==cfg[f["actor"]],"knobs")
    src=(bundle/'source.c').read_bytes()
    require(f['source']==t.sha(src) and src.startswith(t.BASE.encode()),"modified source")
    bank=t.OUT/'bank_novel'
    d,g,e=validated(bank)
    cases=[row['code'] for row in g.values()]
    require(all(9641000<=r['seed']<9641512 for r in cases),'development only')
    ordinary=[r for r in cases if r['kind']=="wood" and r['success']]
    soft=[r for r in cases if r['kind']=="mat" and r['fall']]
    rng=np.random.default_rng(192831)
    items=[ordinary[idx] for idx in rng.choice(len(ordinary),128,replace=False)]+soft
    rng.shuffle(items)
    x=np.memmap(bank/'obs.bin',dtype='<f4',mode='r').reshape(-1,75)
    sim=t.bench.Bench(adaptive=False)
    t.install(sim,src.decode())
    lib=sim.ctrl
    p=ct.c_void_p(sim.rt.params.ctypes.data)
    gains=np.array(f['knobs'],dtype='d')
    lib.tune(gains.ctypes.data)
    args=[ct.c_void_p]*4
    report={}
    def stats(dt):
        if not dt:return {'n':0}
        us=np.array(dt)*.001
        vals=np.percentile(us,[50,95,99,99.9,100]).tolist()
        return dict(n=len(dt),over20ms=int((us>20000.).sum()),**dict(zip(('p50','p95','p99','p999','max'),vals)))
    for which in ('control','adaptive'):
        func=getattr(lib,which)
        func.argtypes=args
        func.restype=ct.c_int
        inactive,active=[],[]
        refused=0
        for j,r in enumerate([*items[:3],*items]):
            a=r['offset']
            z=x[a:a+r['calls']]
            require(t.sha(z.tobytes())==r['obs_sha'],'observations')
            obs=z[:,:61].astype('d',order='C')
            h=np.zeros(4096)
            outbuf=np.empty(14)
            state,outptr=ct.c_void_p(h.ctypes.data),ct.c_void_p(outbuf.ctypes.data)
            for row in obs:
                tick=ct.c_void_p(row.ctypes.data)
                start=time.perf_counter_ns()
                rc=func(p,state,tick,outptr)
                dt=time.perf_counter_ns()-start
                if j>=3:(active if h[3800]>0 else inactive).append(dt)
                if rc:
                    refused+=int(j>=3)
                    break
        report[which]=dict(all=stats(inactive+active),active=stats(active),inactive=stats(inactive),refused_off_trajectory=refused)
    result=dict(actor=f['actor'],source=f['source'],development=e['sha256'],unit='microseconds',manifest=files[0].name,
                python=platform.python_version(),platform=platform.machine(),timer='perf_counter_ns',
                started_on_wood=128,mat_baseline_falls=len(soft),n=len(items),records=report)
    t.put(out,result)
    print(json.dumps(result))

def validated(path):
    from .check import read
    return read(path)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('bundle',type=Path)
    p.add_argument('out',type=Path)
    a=p.parse_args()
    measure(a.bundle,a.out)
