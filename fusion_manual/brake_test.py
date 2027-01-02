"""Paired zero-stick recovery and ordinary stop checks. No hardware I/O."""
import ctypes as ct
import gzip
import json
from concurrent.futures import ProcessPoolExecutor
from . import run as r
from .brake_build import source
from .zig_compare import init as original, out
import numpy as np

actors=['execution','frozen','m02','m03']


def init():
    global dll
    original()
    dll=ct.CDLL(str(out/'brake.dll'))
    for n in ['setup','tune','duck_check']:
        getattr(dll,n).argtypes=getattr(r.mod,n).argtypes
    assert dll.duck_check(r.lab.rt.params.ctypes.data,r.lab.rt.params.size)==1
    dll.tune(r.lab.gains.ctypes.data)
    r.lab.policies.update(dict.fromkeys(actors,dll.trial))


def run(job):
    group,i=job
    seed=dict(dev=2741000,hold=3865000,stress=4200000,stop=4270000)[group]+i
    floor=['mat','wood'][i//4%2]
    stop=group=='stop'
    e,v=r.stream('stop' if stop else 'rise',50,seed)
    if not stop:
        e[:,6:9]=v[:]=0
        e[120:,9]=127
    direction=[0,4,1,7][i//8%4]
    impulse=.92
    if group=='stress':
        direction=i//4%8
        impulse=[.80,1.05][i//32%2]
    case=(seed,'stand',floor,50,direction,'hit',0 if stop else impulse)
    results={}
    for actor,idx in zip(actors,[0,2,3,4]):
        log=np.zeros((len(e),10))
        dll.setup(idx,e.ctypes.data,log.ctypes.data,r.lab.rt.policies['execution'],
                  r.nnseat,r.seat.duck_action,r.seat.brake_transfer,dll.task_r)
        y,z,_,_,x,*_=r.lab.simulate(case,actor,length=len(e))
        h=r.sha(e.tobytes()+x.tobytes()+v.tobytes())
        if results:assert h==identity
        identity=h
        tilt,yaw=r.w.angles(y)
        a,b,c,d=y[:,3:7].T
        gx=2*(a*c-b*d)
        flags=y[:,15].astype(int)
        fall=(z[:,:,9]<.07).any(1)|(z[:,:,10]<2**-.5).any(1)|((flags&2)!=0)
        def first(mask):return int(np.argmax(mask)) if mask.any() else -1
        f=first(fall)
        t=first((tilt<20)&(np.arange(len(e))>f)&(y[:,2]>.07)) if f>=0 else -1
        if t>=0 and not stop:
            t=first((tilt<20)&(np.arange(len(e))>=max(121,f+1))&(y[:,2]>.07))
        xy=y[:,0]+1j*y[:,1]
        rec=first(log[:,8]>0)
        stopped=bool(max(tilt[-40:])<18 and not fall[-40:].any() and
                     max(abs(xy[-41:]-xy[-41]))<.025 and max(abs(yaw[-41:]-yaw[-41]))<.15)
        row=dict(fall=f,t=t,rec=rec,repeat=bool(t>=0 and fall[t:].any()),
                 after=bool(rec>=0 and fall[rec:].any()),stopped=stopped,
                 fault=first(log[:,3]==2),wait=int(sum(log[:,3]==1)),
                 hard=first((flags&12)!=0),clip=int(sum(flags&1)),
                 travel_mm=round(float(max(abs(xy[t:t+100]-xy[t])))*1000,2) if t>=0 else None,
                 back_deg=round(float(np.rad2deg(np.arcsin(np.clip(-min(gx[t:t+70]),0,1)))),2) if t>=0 else None,
                 trajectory=r.sha(y.tobytes()),control=r.sha(log.tobytes()))
        row['success']=bool(stopped and row['hard']<0 and row['fault']<0 and
                            (idx==0 or f<0 or rec>=0))
        if stop:row['success']=r.score('stop',y,z,log,v)['pass_case']
        results[actor]=row
    return dict(group=group,case=case,inputs=identity,rows=results)


if __name__=='__main__':
    init()
    assert (out/'brake.c').read_bytes()==source()
    spec=r.identity()
    assert spec==json.loads((r.D/'manifest.json').read_bytes())
    for name in ['brake.c','brake_build.py','brake_test.py','service.py']:
        spec['files'][name]=r.sha((r.D/name).read_bytes())
    spec.update(adapter=r.sha(source()),dll=r.sha((out/'brake.dll').read_bytes()),
                tested=actors,handoff='m02/m03 clear state and pad tick after RECOVERED; frozen task_r; execution continuous',
                m02_profile='export',m03_profile='export')
    jobs=[(g,i) for g,n in [('dev',256),('hold',512),('stress',128),('stop',64)] for i in range(n)]
    with ProcessPoolExecutor(8,initializer=init) as pool:
        rows=list(pool.map(run,jobs,chunksize=3))
    data=json.dumps(dict(spec=spec,rows=rows),separators=(',',':')).encode()
    (r.D/'brake_results.json.gz').write_bytes(gzip.compress(data,mtime=0))
    print(len(rows),r.sha(data))
